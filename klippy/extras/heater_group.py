# Heaters that heat one part together, such as the heating zones along
# the barrel of a pellet extruder
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging, threading
from . import control, pid_calibrate

SETTLE_DELTA = 1.0
# A zone not yet under PID control (watermark) settles within this band
SETTLE_DELTA_WATERMARK = 5.0
REPORT_INTERVAL = 30.
FLOW_UPDATE_TIME = .5

# Relative gain thresholds for the interaction report
RGA_LITTLE = (0.8, 1.25)
RGA_MODERATE = (0.67, 1.5)


######################################################################
# Small matrix helpers (2 or 3 zones)
######################################################################

def mat_inverse(m):
    n = len(m)
    a = [list(row) + [float(i == j) for j in range(n)]
         for i, row in enumerate(m)]
    for col in range(n):
        pivot = max(range(col, n), key=lambda r: abs(a[r][col]))
        if abs(a[pivot][col]) < 1e-12:
            return None
        a[col], a[pivot] = a[pivot], a[col]
        pv = a[col][col]
        a[col] = [v / pv for v in a[col]]
        for r in range(n):
            if r != col and a[r][col]:
                f = a[r][col]
                a[r] = [v - f * w for v, w in zip(a[r], a[col])]
    return [row[n:] for row in a]

# Relative gain array diagonal: 1.0 means a zone's control loop is not
# affected by the others; far from 1.0 means strong interaction
def rga_diagonal(gain):
    inv = mat_inverse(gain)
    if inv is None:
        return None
    return [gain[i][i] * inv[i][i] for i in range(len(gain))]


######################################################################
# Calibration
######################################################################

# The heater as seen by pid_calibrate.ControlAutoTune: the relay
# thresholds stay private, so the heater's target does not change
class RelayHeater:
    def __init__(self, heater, target):
        self.heater = heater
        self.target = target
    def get_max_power(self):
        return self.heater.get_max_power()
    def get_pwm_delay(self):
        return self.heater.get_pwm_delay()
    def set_pwm(self, read_time, value):
        self.heater.set_pwm(read_time, value)
    def alter_target(self, target_temp):
        self.target = target_temp

# Installed as each member heater's control while calibrating
class ZoneControl:
    def __init__(self, calibration, index):
        self.calibration = calibration
        self.index = index
    def temperature_update(self, read_time, temp, target_temp):
        self.calibration.zone_update(self.index, read_time, temp, target_temp)
    def check_busy(self, eventtime, smoothed_temp, target_temp):
        return False

class GroupCalibration:
    def __init__(self, heaters, old_controls, settle_time):
        self.heaters = heaters
        self.count = len(heaters)
        self.settle_time = settle_time
        # Control of each zone while it is not relay tested: its own PID,
        # or its configured control until it has been tuned
        self.holds = []
        for heater, old in zip(heaters, old_controls):
            if hasattr(old, 'pid'):
                Kp, Ki, Kd = old.pid.get_gains()
                self.holds.append(self._make_pid(heater, Kp, Ki, Kd))
            else:
                self.holds.append(None)
        self.old_controls = old_controls
        self.gains = [None] * self.count
        self.relay = None
        self.relay_index = None
        # Settling and duty averages
        self.in_band_since = [None] * self.count
        self.last_time = [0.] * self.count
        self.last_temp = [0.] * self.count
        self.averaging = False
        self.avg_sum = [0.] * self.count
        self.avg_count = [0] * self.count
        self.avg_left_band = False
        self.samples = []
        # Heater callbacks may arrive from other threads
        self.lock = threading.Lock()
    def _make_pid(self, heater, Kp, Ki, Kd):
        return control.PID.from_gains(Kp, Ki, Kd, heater.get_max_power(),
                                      heater.get_smooth_time())
    # Per zone control
    def zone_update(self, index, read_time, temp, target_temp):
        with self.lock:
            self._zone_update(index, read_time, temp, target_temp)
    def _zone_update(self, index, read_time, temp, target_temp):
        heater = self.heaters[index]
        if index == self.relay_index:
            proxy = self.relay[0]
            self.relay[1].temperature_update(read_time, temp, proxy.target)
        elif self.holds[index] is not None:
            pwm = self.holds[index].update(read_time, temp, target_temp,
                                           heater.get_max_power())
            heater.set_pwm(read_time, pwm)
        else:
            self.old_controls[index].temperature_update(read_time, temp,
                                                        target_temp)
        pwm = heater.last_pwm_value
        self.samples.append((index, read_time, temp, pwm))
        self.last_time[index] = read_time
        self.last_temp[index] = temp
        # Track how long the zone has been near its target
        band = SETTLE_DELTA
        if self.holds[index] is None:
            band = SETTLE_DELTA_WATERMARK
        if abs(temp - target_temp) <= band and target_temp:
            if self.in_band_since[index] is None:
                self.in_band_since[index] = read_time
        else:
            self.in_band_since[index] = None
            if self.averaging and abs(temp - target_temp) > 2. * band:
                self.avg_left_band = True
        if self.averaging:
            self.avg_sum[index] += pwm
            self.avg_count[index] += 1
    # Settling
    def is_settled(self):
        with self.lock:
            if self.relay_index is not None:
                return False
            for since, last in zip(self.in_band_since, self.last_time):
                if since is None or last - since < self.settle_time:
                    return False
            return True
    # Duty averages over a window of samples
    def start_average(self):
        with self.lock:
            self.avg_sum = [0.] * self.count
            self.avg_count = [0] * self.count
            self.avg_left_band = False
            self.averaging = True
    def stop_average(self):
        with self.lock:
            self.averaging = False
            if self.avg_left_band or not all(self.avg_count):
                return None
            return [s / c for s, c in zip(self.avg_sum, self.avg_count)]
    # Relay test of one zone (the others keep their temperature)
    def start_relay(self, index, target):
        proxy = RelayHeater(self.heaters[index], target)
        with self.lock:
            self.relay = (proxy, pid_calibrate.ControlAutoTune(proxy, target))
            self.relay_index = index
            self.in_band_since[index] = None
    def is_relay_done(self):
        with self.lock:
            return not self.relay[1].check_busy(0., 0., 0.)
    def finish_relay(self):
        with self.lock:
            index = self.relay_index
            Kp, Ki, Kd = self.relay[1].calc_final_pid()
            self.gains[index] = (Kp, Ki, Kd)
            self.holds[index] = self._make_pid(self.heaters[index],
                                               Kp, Ki, Kd)
            self.relay_index = None
            self.relay = None
        return Kp, Ki, Kd
    def abort_relay(self):
        with self.lock:
            self.relay_index = None
            self.relay = None
    def write_file(self, filename):
        names = [h.get_name().split()[-1] for h in self.heaters]
        f = open(filename, "w")
        f.write("# zone time temp pwm\n")
        for index, read_time, temp, pwm in self.samples:
            f.write("%s %.3f %.3f %.4f\n" % (names[index], read_time,
                                              temp, pwm))
        f.close()


######################################################################
# Heater group
######################################################################

class HeaterGroup:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.full_name = config.get_name()
        self.name = self.full_name.split()[-1]
        self.heater_names = config.getlist('heaters')
        self.extruder_name = config.get('extruder', 'extruder')
        count = len(self.heater_names)
        self.flow_feedforward = config.getfloatlist(
            'flow_feedforward', None, count=count)
        self.flow_window = config.getfloat('flow_window', 2., above=0.,
                                           maxval=10.)
        self.heaters = []
        self.extruder = None
        self.mcu = None
        self.flow_rate = 0.
        self.flow_timer = None
        self.calibrating = False
        self.printer.load_object(config, 'heaters')
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_mux_command("HEATER_GROUP_CALIBRATE", "GROUP",
                                   self.name, self.cmd_HEATER_GROUP_CALIBRATE,
                                   desc=self.cmd_HEATER_GROUP_CALIBRATE_help)
    def _handle_connect(self):
        pheaters = self.printer.lookup_object('heaters')
        for name in self.heater_names:
            try:
                self.heaters.append(pheaters.lookup_heater(name))
            except self.printer.config_error as e:
                raise self.printer.config_error(
                    "heater_group %s: %s" % (self.name, str(e)))
        self.extruder = self.printer.lookup_object(self.extruder_name, None)
        self.mcu = self.printer.lookup_object('mcu')
        if self.flow_feedforward is not None:
            if self.extruder is None:
                raise self.printer.config_error(
                    "heater_group %s: unknown extruder '%s'"
                    % (self.name, self.extruder_name))
            for heater, coef in zip(self.heaters, self.flow_feedforward):
                if coef and not hasattr(heater.control, 'pid'):
                    raise self.printer.config_error(
                        "heater_group %s: flow_feedforward needs PID control"
                        " for %s" % (self.name, heater.get_name()))
            self._install_feedforward()
            reactor = self.printer.get_reactor()
            self.flow_timer = reactor.register_timer(self._flow_update,
                                                     reactor.NOW)
    # Flow feedforward
    def _install_feedforward(self):
        for heater, coef in zip(self.heaters, self.flow_feedforward):
            if coef:
                heater.set_feedforward(
                    (lambda read_time, c=coef: c * self.flow_rate))
    def _remove_feedforward(self):
        for heater in self.heaters:
            heater.set_feedforward(None)
    def _calc_flow(self, print_time):
        # Average extrusion rate (in mm/s of the extruder axis) over the
        # last flow_window seconds; retractions count as no flow
        window = self.flow_window
        if print_time <= window:
            return 0.
        end_pos = self.extruder.find_past_position(print_time)
        start_pos = self.extruder.find_past_position(print_time - window)
        return max(0., (end_pos - start_pos) / window)
    def _flow_update(self, eventtime):
        print_time = self.mcu.estimated_print_time(eventtime)
        self.flow_rate = self._calc_flow(print_time)
        return eventtime + FLOW_UPDATE_TIME
    def get_status(self, eventtime):
        feedforward = [0.] * len(self.heater_names)
        if self.flow_feedforward is not None and not self.calibrating:
            feedforward = [round(c * self.flow_rate, 4)
                           for c in self.flow_feedforward]
        return {'heaters': self.heater_names,
                'flow_rate': round(self.flow_rate, 3),
                'flow_feedforward': feedforward}
    # Calibration helpers
    def _wait(self, gcmd, done, max_time, what, tick=None):
        reactor = self.printer.get_reactor()
        gcode = self.printer.lookup_object('gcode')
        toolhead = self.printer.lookup_object('toolhead')
        eventtime = reactor.monotonic()
        end_time = eventtime + max_time
        next_report = eventtime + REPORT_INTERVAL
        while not done():
            if self.printer.is_shutdown():
                raise gcmd.error("heater_group %s: printer shutdown"
                                 % (self.name,))
            gcode.check_abort()
            if eventtime > end_time:
                raise gcmd.error("heater_group %s: timed out waiting for %s"
                                 % (self.name, what))
            if tick is not None:
                tick(eventtime)
            toolhead.get_last_move_time()
            if eventtime >= next_report:
                next_report = eventtime + REPORT_INTERVAL
                gcmd.respond_info("%s: %s" % (what, self._temps_text()))
            eventtime = reactor.pause(eventtime + .5)
    def _temps_text(self):
        eventtime = self.printer.get_reactor().monotonic()
        out = []
        for heater in self.heaters:
            temp, target = heater.get_temp(eventtime)
            out.append("%s %.1f/%.1f" % (heater.get_name().split()[-1],
                                         temp, target))
        return " ".join(out)
    def _measure(self, gcmd, cal, average_time, max_wait, what, tick=None):
        # Wait until every zone holds its target, then average the
        # heater power over average_time (again if a zone drifts away)
        reactor = self.printer.get_reactor()
        deadline = reactor.monotonic() + max_wait
        while 1:
            left = deadline - reactor.monotonic()
            self._wait(gcmd, cal.is_settled, left, what, tick)
            cal.start_average()
            avg_end = reactor.monotonic() + average_time
            self._wait(gcmd, (lambda: reactor.monotonic() >= avg_end
                              or cal.avg_left_band),
                       deadline - reactor.monotonic(), what, tick)
            duties = cal.stop_average()
            if duties is not None:
                return duties
    cmd_HEATER_GROUP_CALIBRATE_help = (
        "Tune the PID of each heater of a group with the others at"
        " temperature, and measure their coupling")
    def cmd_HEATER_GROUP_CALIBRATE(self, gcmd):
        count = len(self.heaters)
        names = [h.get_name().split()[-1] for h in self.heaters]
        targets = [float(t) for t in gcmd.get('TARGET').split(',')]
        if len(targets) == 1:
            targets = targets * count
        if len(targets) != count:
            raise gcmd.error("TARGET must give one temperature, or one per"
                             " heater (%s)" % (", ".join(names),))
        passes = gcmd.get_int('PASSES', 2, minval=0, maxval=4)
        step = gcmd.get_float('STEP', 10., minval=0.)
        flow = gcmd.get_float('FLOW', 0., minval=0.)
        flow_time = gcmd.get_float('FLOW_TIME', 120., above=0.)
        settle_time = gcmd.get_float('SETTLE_TIME', 60., above=0.)
        average_time = gcmd.get_float('AVERAGE_TIME', 120., above=0.)
        max_wait = gcmd.get_float('MAX_WAIT', 1800., above=0.)
        write_file = gcmd.get_int('WRITE_FILE', 0)
        for heater, target in zip(self.heaters, targets):
            if not heater.min_temp < target <= heater.max_temp - step:
                raise gcmd.error(
                    "TARGET %.1f (plus STEP) is out of range for %s"
                    % (target, heater.get_name()))
        if flow:
            toolhead = self.printer.lookup_object('toolhead')
            extruder = toolhead.get_extruder()
            if extruder is not self.extruder:
                raise gcmd.error("FLOW requires the active extruder to be"
                                 " '%s'" % (self.extruder_name,))
        pheaters = self.printer.lookup_object('heaters')
        self.printer.lookup_object('toolhead').get_last_move_time()
        # Take over the heaters
        self.calibrating = True
        self._remove_feedforward()
        old_controls = [heater.control for heater in self.heaters]
        cal = GroupCalibration(self.heaters, old_controls, settle_time)
        try:
            for i, heater in enumerate(self.heaters):
                heater.set_control(ZoneControl(cal, i))
            for heater, target in zip(self.heaters, targets):
                pheaters.set_temperature(heater, target)
            results = self._run_calibration(
                gcmd, cal, targets, passes, step, flow, flow_time,
                average_time, max_wait)
        finally:
            cal.abort_relay()
            for heater, old in zip(self.heaters, old_controls):
                heater.set_control(old)
            if write_file:
                cal.write_file('/tmp/heater_group_test.txt')
            self.calibrating = False
            if self.flow_feedforward is not None:
                self._install_feedforward()
        self._report(gcmd, cal, old_controls, results)
    def _run_calibration(self, gcmd, cal, targets, passes, step, flow,
                         flow_time, average_time, max_wait):
        names = [h.get_name().split()[-1] for h in self.heaters]
        count = len(self.heaters)
        results = {}
        gcmd.respond_info("heater_group %s: heating to %s and waiting for"
                          " the temperatures to settle"
                          % (self.name, ", ".join(["%.1f" % t
                                                   for t in targets])))
        self._wait(gcmd, cal.is_settled, max_wait, "settling")
        # PID tuning, each zone with the others at temperature
        for p in range(passes):
            for i in range(count):
                gcmd.respond_info("heater_group %s: tuning %s (pass %d of"
                                  " %d)" % (self.name, names[i], p + 1,
                                            passes))
                cal.start_relay(i, targets[i])
                self._wait(gcmd, cal.is_relay_done, max_wait,
                           "tuning %s" % (names[i],))
                gains = cal.finish_relay()
                logging.info("heater_group %s: %s pass %d: Kp=%.3f Ki=%.3f"
                             " Kd=%.3f", self.name, names[i], p + 1, *gains)
                self._wait(gcmd, cal.is_settled, max_wait, "settling")
        results['gains'] = list(cal.gains)
        # Coupling: raise one target at a time and see how the power of
        # every zone changes once all hold their targets again
        if step:
            gcmd.respond_info("heater_group %s: measuring the coupling of"
                              " the zones (%.1f degree steps)"
                              % (self.name, step))
            inv_gain = [[0.] * count for i in range(count)]
            base = self._measure(gcmd, cal, average_time, max_wait,
                                 "measuring")
            results['base_power'] = base
            for j in range(count):
                heater = self.heaters[j]
                heater.set_temp(targets[j] + step)
                stepped = self._measure(gcmd, cal, average_time, max_wait,
                                        "measuring %s +%.0f"
                                        % (names[j], step))
                heater.set_temp(targets[j])
                after = self._measure(gcmd, cal, average_time, max_wait,
                                      "measuring")
                for i in range(count):
                    ref = .5 * (base[i] + after[i])
                    inv_gain[i][j] = (stepped[i] - ref) / step
                base = after
                if not all(0. < v < self.heaters[i].get_max_power()
                           for i, v in enumerate(stepped)):
                    results['saturated'] = True
            results['inv_gain'] = inv_gain
            results['gain'] = mat_inverse(inv_gain)
        # Flow: the extra power each zone needs while extruding
        if flow:
            results['flow'] = self._measure_flow(gcmd, cal, flow, flow_time,
                                                 average_time, max_wait)
        return results
    def _measure_flow(self, gcmd, cal, flow, flow_time, average_time,
                      max_wait):
        toolhead = self.printer.lookup_object('toolhead')
        reactor = self.printer.get_reactor()
        mcu = self.printer.lookup_object('mcu')
        gcode_move = self.printer.lookup_object('gcode_move')
        gcmd.respond_info("heater_group %s: extruding at %.2f mm/s to"
                          " measure the power the material takes"
                          % (self.name, flow))
        base = self._measure(gcmd, cal, average_time, max_wait, "measuring")
        chunk = flow * 1.
        end_time = [None]
        def queue_extrusion(eventtime):
            # Keep about two seconds of extrusion queued
            est = mcu.estimated_print_time(eventtime)
            while toolhead.get_last_move_time() < est + 2.:
                pos = toolhead.get_position()
                pos[3] += chunk
                toolhead.manual_move(pos, flow)
        try:
            start = reactor.monotonic()
            end_time[0] = start + flow_time
            # Let the zones recover from the start of the flow, then
            # average over the rest of FLOW_TIME
            self._wait(gcmd, lambda: reactor.monotonic() >= start
                       + .5 * flow_time, max_wait, "extruding",
                       queue_extrusion)
            cal.start_average()
            avg_start = mcu.estimated_print_time(reactor.monotonic())
            self._wait(gcmd, lambda: reactor.monotonic() >= end_time[0],
                       max_wait, "extruding", queue_extrusion)
            duties = cal.stop_average()
            avg_end = mcu.estimated_print_time(reactor.monotonic())
            # The extruder limits may have slowed the moves
            moved = (self.extruder.find_past_position(avg_end)
                     - self.extruder.find_past_position(avg_start))
            actual_flow = moved / (avg_end - avg_start)
        finally:
            toolhead.wait_moves()
            gcode_move.reset_last_position()
        if duties is None:
            raise gcmd.error("heater_group %s: the temperatures did not hold"
                             " while extruding; use a longer FLOW_TIME"
                             % (self.name,))
        if actual_flow < .5 * flow:
            raise gcmd.error("heater_group %s: extruded at only %.2f mm/s;"
                             " check max_extrude_only_velocity"
                             % (self.name, actual_flow))
        return [(d - b) / actual_flow for d, b in zip(duties, base)]
    def _report(self, gcmd, cal, old_controls, results):
        names = [h.get_name().split()[-1] for h in self.heaters]
        configfile = self.printer.lookup_object('configfile')
        lines = ["heater_group %s:" % (self.name,)]
        gains = results.get('gains', [])
        if any(gains):
            lines.append("PID parameters (each tuned with the other heaters"
                         " at temperature):")
            for heater, old, name, g in zip(self.heaters, old_controls,
                                            names, gains):
                if g is None:
                    continue
                Kp, Ki, Kd = g
                lines.append("  %s: pid_Kp=%.3f pid_Ki=%.3f pid_Kd=%.3f"
                             % (name, Kp, Ki, Kd))
                cfgname = heater.get_name()
                configfile.set(cfgname, 'control', 'pid')
                configfile.set(cfgname, 'pid_Kp', "%.3f" % (Kp,))
                configfile.set(cfgname, 'pid_Ki', "%.3f" % (Ki,))
                configfile.set(cfgname, 'pid_Kd', "%.3f" % (Kd,))
                if hasattr(old, 'pid'):
                    # Use the new values right away
                    old.pid.set_gains(Kp, Ki, Kd, heater.get_max_power())
        gain = results.get('gain')
        logging.info("heater_group %s: results %s", self.name, results)
        if 'inv_gain' in results:
            if gain is None:
                lines.append("Coupling: the measurement gave no usable"
                             " result (try a larger STEP)")
            else:
                lines.append("Coupling (temperature change in degrees from"
                             " 10% more power in the column's heater):")
                width = max(len(n) for n in names) + 2
                lines.append(" " * width + "".join(
                    ["%*s" % (width, n) for n in names]))
                for i, name in enumerate(names):
                    lines.append("%-*s" % (width, name) + "".join(
                        ["%*.1f" % (width, .1 * gain[i][j])
                         for j in range(len(names))]))
                rga = rga_diagonal(gain)
                lines.append("Interaction (relative gain, 1.0 = none): "
                             + ", ".join(["%s %.2f" % (n, r)
                                          for n, r in zip(names, rga)]))
                lines.append(self._interaction_advice(rga))
            if results.get('saturated'):
                lines.append("Warning: a heater was at 0% or full power"
                             " during the coupling measurement, so it may"
                             " be inaccurate")
        flow = results.get('flow')
        if flow is not None:
            lines.append("Flow feedforward (power per mm/s of extrusion): "
                         + ", ".join(["%s %.2f%%" % (n, 100. * f)
                                      for n, f in zip(names, flow)]))
            configfile.set(self.full_name, 'flow_feedforward',
                           ", ".join(["%.5f" % (max(0., f),) for f in flow]))
        lines.append("The heaters are now off. The SAVE_CONFIG command will"
                     " update the printer config file with these parameters"
                     " and restart the printer.")
        gcmd.respond_info("\n".join(lines))
    def _interaction_advice(self, rga):
        if all(RGA_LITTLE[0] <= r <= RGA_LITTLE[1] for r in rga):
            return ("The zones barely interact: independent PID control"
                    " suits them.")
        if all(RGA_MODERATE[0] <= r <= RGA_MODERATE[1] for r in rga):
            return ("The zones interact moderately: PID control tuned with"
                    " the other zones at temperature (as done here) suits"
                    " them.")
        return ("The zones interact strongly: PID control may oscillate"
                " or settle slowly, and decoupling the zones would help.")

def load_config_prefix(config):
    return HeaterGroup(config)
