# Detect nozzle to bed contact with an LDC1612 extrusion force sensor
#
# The coil sits on the extruder and measures the gap to the printhead. The
# reading does not depend on the bed distance, it only changes while the
# nozzle is pushed. This module therefore does not register as "probe" (a
# regular [probe] can stay active for G28). It reuses the "tap" analysis of
# probe_eddy_current and adds the contact direction and force limits.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, math, time, logging
from . import ldc1612, trigger_analog, probe, probe_eddy_current

DATA_DIR = "/tmp/nozzle_tap"
SETTLE_TIME = 0.050
AVERAGE_TIME = 0.100
# Height above the halt position used to locate the contact during the lift
LIFT_WINDOW = 0.6
MIN_LIFT_WINDOW = 0.4

# 4th order 25Hz butterworth lowpass at 250 samples per second. Identical to
# scipy.signal.butter(4, 25., fs=250., output='sos') and sosfilt_zi(), stored
# as constants so that the host does not need the scipy package.
FILTER_SPS = 250
FILTER_SECTIONS = [
    (0.004824343357716229, 0.009648686715432458, 0.004824343357716229,
     1.0, -1.0485995763626117, 0.2961403575616696),
    (1.0, 2.0, 1.0, 1.0, -1.3209134308194264, 0.6327387928852766)]
FILTER_STATE = [(0.07313199715874634, -0.01826167519702827),
                (0.9220436594835378, -0.5547824523688142)]

class TapLowpass:
    def get_filter_sections(self):
        return FILTER_SECTIONS
    def get_initial_state(self):
        return FILTER_STATE

# Host version of the mcu filter (lowpass and sample to sample difference)
def filter_derivative(values):
    if not values:
        return []
    start = values[0]
    states = [[0., 0.] for s in FILTER_SECTIONS]
    prev = 0.
    out = []
    for value in values:
        value -= start
        for (b0, b1, b2, a0, a1, a2), st in zip(FILTER_SECTIONS, states):
            res = b0 * value + st[0]
            st[0] = b1 * value - a1 * res + st[1]
            st[1] = b2 * value - a2 * res
            value = res
        out.append(value - prev)
        prev = value
    return out

# Largest drop below the running peak (what the mcu compares to the threshold)
def calc_peak_drop(values, direction):
    peak = -1e30
    drop = 0.
    for deriv in filter_derivative([v * direction for v in values]):
        peak = max(peak, deriv)
        drop = max(drop, peak - deriv)
    return drop

def calc_mean(values):
    return sum(values) / len(values)

def calc_stddev(values):
    mean = calc_mean(values)
    return math.sqrt(sum([(v - mean)**2 for v in values]) / len(values))

class NozzleTap(probe_eddy_current.EddyTap):
    def __init__(self, config):
        self.printer = config.get_printer()
        self.sensor = ldc1612.LDC1612(config)
        if self.sensor.get_samples_per_second() != FILTER_SPS:
            raise config.error("nozzle_tap requires a data rate of %d"
                               % (FILTER_SPS,))
        trig_analog = trigger_analog.MCU_trigger_analog(self.sensor)
        probe.LookupZSteppers(config, trig_analog.get_dispatch().add_stepper)
        probe_eddy_current.EddyTap.__init__(self, config, self.sensor,
                                            None, trig_analog)
        if not self._tap_threshold:
            self._setup_tap()
        # Sign of the frequency change when the nozzle is pushed up
        self.direction = config.getchoice(
            'contact_direction', {'rising': 1., 'falling': -1.}, 'rising')
        # Limits
        self.start_z = config.getfloat('start_z', 2.)
        self.min_z = config.getfloat('min_z', -0.5, below=self.start_z)
        self.max_shift = config.getfloat('max_shift', 5000., above=0.)
        self.trigger_shift = config.getfloat('trigger_shift', 0., minval=0.,
                                             maxval=self.max_shift)
        self.probe_speed = config.getfloat('speed', 3., above=0.)
        self.lift_speed = config.getfloat('lift_speed', 5., above=0.)
        # NOZZLE_HOME_Z settings
        self.home_position = config.getfloatlist('home_position', None,
                                                 count=2)
        self.travel_z = config.getfloat('travel_z', 5., above=0.)
        self.travel_speed = config.getfloat('travel_speed', 100., above=0.)
        self.contact_min = config.getfloat('contact_min', -0.5)
        self.contact_max = config.getfloat('contact_max', 0.1,
                                           above=self.contact_min)
        self.expansion = config.getfloat('expansion', 0., minval=0.)
        self.print_temp = config.getfloat('print_temp', 210., minval=0.)
        # Plastic on a cold nozzle is hard and falsifies the contact height
        self.tap_temp = config.getfloat('tap_temp', 180., minval=0.)
        # Status
        self.last_offset = None
        self.last_z = 0.
        self.file_num = 0
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('NOZZLE_TAP_QUERY', self.cmd_QUERY,
                               desc=self.cmd_QUERY_help)
        gcode.register_command('NOZZLE_TAP_PRESS', self.cmd_PRESS,
                               desc=self.cmd_PRESS_help)
        gcode.register_command('NOZZLE_HOME_Z', self.cmd_HOME_Z,
                               desc=self.cmd_HOME_Z_help)
        gcode.register_command('NOZZLE_TAP', self.cmd_TAP,
                               desc=self.cmd_TAP_help)
    def get_status(self, eventtime):
        return {'last_z': self.last_z, 'last_offset': self.last_offset}
    # Override of EddyTap - use the constant filter instead of scipy
    def _setup_tap(self):
        self._filter_design = trigger_analog.DerivativeFilter(TapLowpass())
        cmd_queue = self._trigger_analog.get_dispatch().get_command_queue()
        sos_filter = trigger_analog.MCU_SosFilter(self.sensor.get_mcu(),
                                                  cmd_queue, 5)
        self._trigger_analog.setup_sos_filter(sos_filter)
    # Helpers
    def _check_ready(self):
        toolhead = self.printer.lookup_object('toolhead')
        curtime = self.printer.get_reactor().monotonic()
        homed = toolhead.get_status(curtime)['homed_axes']
        if 'x' not in homed or 'y' not in homed or 'z' not in homed:
            raise self.printer.command_error("Must home before nozzle tap")
        return toolhead
    def _get_nozzle_temp(self):
        curtime = self.printer.get_reactor().monotonic()
        status = self.printer.lookup_object('extruder').get_status(curtime)
        return status['temperature'], status['target']
    def _check_hot(self):
        temp, target = self._get_nozzle_temp()
        if temp < self.tap_temp - 10. or target < self.tap_temp - 10.:
            raise self.printer.command_error(
                "Heat the nozzle to %.0f C before tapping (now %.0f C)"
                % (self.tap_temp, temp))
    def _collect(self, gather, start_time, end_time):
        gather.add_probe_request(lambda measures: measures,
                                 start_time, end_time)
        measures = gather.pull_probed()[0]
        if len(measures) < 2 and not self.sensor.get_mcu().is_fileoutput():
            raise self.printer.command_error(
                "Unable to obtain nozzle_tap sensor readings")
        return measures
    def _measure_here(self, toolhead, gather, duration=AVERAGE_TIME):
        start_time = toolhead.get_last_move_time() + SETTLE_TIME
        toolhead.dwell(SETTLE_TIME + duration)
        measures = self._collect(gather, start_time, start_time + duration)
        return [m[1] for m in measures]
    def _save_data(self, name, header, rows):
        self.file_num += 1
        fname = os.path.join(DATA_DIR, "%s_%s_%03d.csv" % (
            name, time.strftime("%Y%m%d_%H%M%S"), self.file_num))
        try:
            if not os.path.isdir(DATA_DIR):
                os.makedirs(DATA_DIR)
            with open(fname, "w") as f:
                f.write(header + "\n")
                for row in rows:
                    f.write(",".join(["%.6f" % (v,) for v in row]) + "\n")
        except (IOError, OSError):
            logging.exception("nozzle_tap: unable to write %s", fname)
            return "(not saved)"
        return fname
    # Sensor check without any motion
    cmd_QUERY_help = "Report frequency and noise of the nozzle force sensor"
    def cmd_QUERY(self, gcmd):
        duration = gcmd.get_float('DURATION', 2., minval=0.2, maxval=60.)
        toolhead = self.printer.lookup_object('toolhead')
        gather = probe_eddy_current.EddyGatherSamples(self.printer,
                                                      self.sensor)
        try:
            freqs = self._measure_here(toolhead, gather, duration)
        finally:
            gather.finish()
        gcmd.respond_info(
            "nozzle_tap: samples=%d frequency=%.1f Hz stddev=%.1f Hz"
            " drift=%.1f Hz\n"
            "filtered noise (threshold must be well above): %.2f Hz/sample"
            % (len(freqs), calc_mean(freqs), calc_stddev(freqs),
               calc_mean(freqs[-25:]) - calc_mean(freqs[:25]),
               max(calc_peak_drop(freqs, 1.), calc_peak_drop(freqs, -1.))))
    # Slow stepwise press that does not depend on any trigger settings
    cmd_PRESS_help = "Lower the nozzle in small steps and record the force"
    def cmd_PRESS(self, gcmd):
        toolhead = self._check_ready()
        self._check_hot()
        start_z = gcmd.get_float('START_Z', self.start_z)
        min_z = gcmd.get_float('MIN_Z', self.min_z, below=start_z)
        step = gcmd.get_float('STEP', 0.02, above=0., maxval=0.1)
        stop_shift = gcmd.get_float('STOP_SHIFT', 1000., above=0.,
                                    maxval=self.max_shift)
        toolhead.manual_move([None, None, start_z], self.lift_speed)
        gather = probe_eddy_current.EddyGatherSamples(self.printer,
                                                      self.sensor)
        rows = []
        try:
            z = start_z
            while 1:
                freqs = self._measure_here(toolhead, gather)
                rows.append((z, calc_mean(freqs), calc_stddev(freqs)))
                if abs(rows[-1][1] - rows[0][1]) > stop_shift:
                    break
                z -= step
                if z < min_z - 0.000001:
                    break
                toolhead.manual_move([None, None, z], 1.)
        finally:
            gather.finish()
            toolhead.manual_move([None, None, start_z], self.lift_speed)
        fname = self._save_data("press", "z,frequency,stddev", rows)
        base = rows[0][1]
        msg = ["z=%.3f shift=%.1f Hz" % (r[0], r[1] - base) for r in rows[-12:]]
        shift = rows[-1][1] - base
        if abs(shift) <= stop_shift:
            msg.append("No contact found down to z=%.3f" % (rows[-1][0],))
        elif len(rows) > 3:
            slope = (rows[-1][1] - rows[-3][1]) / (rows[-3][0] - rows[-1][0])
            deriv = abs(slope) * self.probe_speed / FILTER_SPS
            msg.append(
                "Contact: frequency is %s, %.0f Hz/mm\n"
                "Expected signal at %.1f mm/s: %.1f Hz/sample"
                " (try TAP_THRESHOLD=%.1f)"
                % ("rising" if shift > 0. else "falling", slope,
                   self.probe_speed, deriv, deriv * 0.3))
        gcmd.respond_info("\n".join(msg + ["Data: %s" % (fname,)]))
    # Fast tap with the trigger evaluated on the mcu
    def _prep_tap(self, threshold, base_freq):
        convert = self.sensor.convert_frequency
        sos_filter = self._trigger_analog.get_sos_filter()
        sos_filter.set_filter_design(self._filter_design)
        # The mcu triggers on a falling derivative - invert a rising signal
        sos_filter.set_offset_scale(0, -self.direction, auto_offset=True)
        # Independent stop if the force gets too high in either direction
        self._trigger_analog.set_raw_range(convert(base_freq - self.max_shift),
                                           convert(base_freq + self.max_shift))
        self._trigger_analog.set_trigger('diff_peak_gt', convert(threshold))
    # Trigger on a frequency shift from the reading just before the descent
    def _prep_shift(self, trigger_shift, base_freq):
        convert = self.sensor.convert_frequency
        sos_filter = self._trigger_analog.get_sos_filter()
        sos_filter.set_filter_design(None)
        sos_filter.set_offset_scale(0, self.direction)
        self._trigger_analog.set_raw_range(convert(base_freq - self.max_shift),
                                           convert(base_freq + self.max_shift))
        value = convert(base_freq + self.direction * trigger_shift)
        self._trigger_analog.set_trigger('gt', self.direction * value)
    def _analyze_tap(self, measures, descend_time, halt_z):
        zpos = [self._lookup_toolhead_pos(m[0])[2] for m in measures]
        self._save_data("tap", "time,frequency,z",
                        [(m[0] - descend_time, m[1], z)
                         for m, z in zip(measures, zpos)])
        # Select the lift by position. Its start time is not known exactly
        # as the toolhead may add buffer time before the lift move.
        first = len(zpos) - 1
        while first > 0 and zpos[first] > halt_z + 0.001:
            first -= 1
        last = first
        while last < len(zpos) - 1 and zpos[last] < halt_z + LIFT_WINDOW:
            last += 1
        if not zpos or zpos[last] < halt_z + MIN_LIFT_WINDOW:
            raise self.printer.command_error(
                "nozzle_tap: lift after contact was not fully recorded")
        pullback = measures[max(0, first - 2):last + 1]
        return self._analyze_pullback(pullback, pullback[0][0],
                                      pullback[-1][0])
    def _run_tap(self, toolhead, gather, threshold, trigger_shift,
                 start_z, min_z, speed):
        toolhead.manual_move([None, None, start_z], self.lift_speed)
        base_freq = calc_mean(self._measure_here(toolhead, gather) or [0.])
        if trigger_shift:
            self._prep_shift(trigger_shift, base_freq)
        else:
            self._prep_tap(threshold, base_freq)
        pos = toolhead.get_position()
        pos[2] = min_z
        descend_time = toolhead.get_last_move_time()
        phoming = self.printer.lookup_object('homing')
        try:
            trig_pos = phoming.probing_move(self._trigger_analog, pos, speed)
        except self.printer.command_error as e:
            if not self.printer.is_shutdown():
                toolhead.manual_move([None, None, start_z], self.lift_speed)
            raise
        halt_z = toolhead.get_position()[2]
        toolhead.manual_move([None, None, start_z], self.lift_speed)
        end_time = toolhead.get_last_move_time()
        gather.add_probe_request(self._analyze_tap, descend_time, end_time,
                                 descend_time, halt_z)
        res = gather.pull_probed()[0]
        return res.bed_z, trig_pos[2], halt_z
    cmd_TAP_help = "Measure the bed contact height with the nozzle"
    def cmd_TAP(self, gcmd):
        toolhead = self._check_ready()
        self._check_hot()
        threshold = gcmd.get_float('TAP_THRESHOLD', 0., minval=0.)
        trigger_shift = gcmd.get_float('TRIGGER_SHIFT', 0., minval=0.,
                                       maxval=self.max_shift)
        if not threshold and not trigger_shift:
            threshold = self._tap_threshold
            trigger_shift = self.trigger_shift
        if not threshold and not trigger_shift:
            raise gcmd.error("Set trigger_shift or tap_threshold (see"
                             " NOZZLE_TAP_PRESS for suitable values)")
        start_z = gcmd.get_float('START_Z', self.start_z)
        min_z = gcmd.get_float('MIN_Z', self.min_z, below=start_z)
        speed = gcmd.get_float('SPEED', self.probe_speed, above=0., maxval=10.)
        samples = gcmd.get_int('SAMPLES', 1, minval=1, maxval=50)
        gather = probe_eddy_current.EddyGatherSamples(self.printer,
                                                      self.sensor)
        results = []
        try:
            for i in range(samples):
                contact_z, trig_z, halt_z = self._run_tap(
                    toolhead, gather, threshold, trigger_shift,
                    start_z, min_z, speed)
                results.append(contact_z)
                gcmd.respond_info("tap: contact z=%.4f trigger z=%.4f"
                                  " halt z=%.4f" % (contact_z, trig_z, halt_z))
        finally:
            gather.finish()
        self.last_z = calc_mean(results)
        gcmd.respond_info(
            "nozzle_tap: mean z=%.4f range=%.4f stddev=%.4f samples=%d"
            % (self.last_z, max(results) - min(results),
               calc_stddev(results), samples))
    # Second step of Z homing: correct the zero found by the switch probe
    def _tap_until_stable(self, gcmd, toolhead, taps, max_taps, tolerance):
        self._check_hot()
        nozzle_temp = self._get_nozzle_temp()[0]
        gather = probe_eddy_current.EddyGatherSamples(self.printer,
                                                      self.sensor)
        results = []
        try:
            while 1:
                results.append(self._run_tap(
                    toolhead, gather, 0., self.trigger_shift,
                    self.contact_max + 2., self.contact_min - 0.1,
                    self.probe_speed)[0])
                last = results[-taps:]
                if len(last) == taps and max(last) - min(last) <= tolerance:
                    break
                if len(results) >= max_taps:
                    raise gcmd.error(
                        "NOZZLE_HOME_Z: taps do not agree within %.3f mm (%s)."
                        " Clean the nozzle and the bed. Z zero not changed."
                        % (tolerance, ", ".join(["%.3f" % r for r in results])))
        finally:
            gather.finish()
            if not self.printer.is_shutdown():
                toolhead.manual_move([None, None, self.travel_z],
                                     self.lift_speed)
        return (calc_mean(last), len(results), max(last) - min(last),
                nozzle_temp)
    cmd_HOME_Z_help = "Set Z zero to the bed contact of the nozzle"
    def cmd_HOME_Z(self, gcmd):
        toolhead = self._check_ready()
        if self.home_position is None or not self.trigger_shift:
            raise gcmd.error("NOZZLE_HOME_Z: home_position and trigger_shift"
                             " must be set in [nozzle_tap]")
        taps = gcmd.get_int('TAPS', 3, minval=2)
        max_taps = gcmd.get_int('MAX_TAPS', 6, minval=taps)
        tolerance = gcmd.get_float('TOLERANCE', 0.02, above=0.)
        print_temp = gcmd.get_float('PRINT_TEMP', self.print_temp, minval=0.)
        apply_zero = gcmd.get_int('APPLY', 1)
        if toolhead.get_position()[2] < self.travel_z:
            toolhead.manual_move([None, None, self.travel_z], self.lift_speed)
        toolhead.manual_move(list(self.home_position), self.travel_speed)
        # Always tap with a hot nozzle, so that leftover plastic is soft
        gcode = self.printer.lookup_object('gcode')
        old_target = self._get_nozzle_temp()[1]
        try:
            gcode.run_script_from_command("M109 S%.1f" % (self.tap_temp,))
            contact, tap_count, tap_range, nozzle_temp = self._tap_until_stable(
                gcmd, toolhead, taps, max_taps, tolerance)
        finally:
            if not self.printer.is_shutdown():
                gcode.run_script_from_command("M104 S%.1f" % (old_target,))
        # The nozzle grows with its temperature. Raise the zero by what is
        # still missing up to the printing temperature.
        growth = self.expansion * (print_temp - nozzle_temp)
        if contact < self.contact_min or contact > self.contact_max:
            raise gcmd.error(
                "NOZZLE_HOME_Z: contact at z=%.4f is outside %.3f..%.3f, check"
                " for plastic on the nozzle. Z zero not changed."
                % (contact, self.contact_min, self.contact_max))
        offset = contact + growth
        self.last_offset = offset
        if apply_zero:
            pos = toolhead.get_position()
            pos[2] -= offset
            toolhead.set_position(pos)
        gcmd.respond_info(
            "NOZZLE_HOME_Z: contact z=%.4f (range %.4f, %d taps) at %.0f C,"
            " growth to %.0f C %.4f -> Z zero %s by %.4f"
            % (contact, tap_range, tap_count, nozzle_temp,
               print_temp, growth,
               "moved" if apply_zero else "would move (not applied)", offset))

def load_config(config):
    return NozzleTap(config)
