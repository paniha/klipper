# Shared temperature control algorithms (bang-bang and PID)
#
# Copyright (C) 2016-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

# The algorithms here calculate a "heating demand" in the range
# 0.0 to max_output.  Callers map that demand onto their own output
# (a heater's PWM, or an inverted fan speed for cooling).

AMBIENT_TEMP = 25.
PID_PARAM_BASE = 255.


######################################################################
# Bang-bang (watermark) control
######################################################################

class Hysteresis:
    def __init__(self, config):
        self.max_delta = config.getfloat('max_delta', 2.0, above=0.)
        self.heating = False
    # Returns True if heat is requested
    def update(self, temp, target_temp):
        if self.heating and temp >= target_temp+self.max_delta:
            self.heating = False
        elif not self.heating and temp <= target_temp-self.max_delta:
            self.heating = True
        return self.heating
    def check_busy(self, smoothed_temp, target_temp):
        return smoothed_temp < target_temp-self.max_delta


######################################################################
# Proportional Integral Derivative (PID) control
######################################################################

PID_SETTLE_DELTA = 1.
PID_SETTLE_SLOPE = .1

class PID:
    def __init__(self, config, max_output, min_deriv_time):
        self._setup(config.getfloat('pid_Kp'), config.getfloat('pid_Ki'),
                    config.getfloat('pid_Kd'), max_output, min_deriv_time)
    # A PID from gains (in the units of the pid_Kp/Ki/Kd options)
    @classmethod
    def from_gains(cls, Kp, Ki, Kd, max_output, min_deriv_time):
        pid = cls.__new__(cls)
        pid._setup(Kp, Ki, Kd, max_output, min_deriv_time)
        return pid
    def _setup(self, Kp, Ki, Kd, max_output, min_deriv_time):
        self.Kp = Kp / PID_PARAM_BASE
        self.Ki = Ki / PID_PARAM_BASE
        self.Kd = Kd / PID_PARAM_BASE
        self.min_deriv_time = min_deriv_time
        self.temp_integ_max = 0.
        if self.Ki:
            self.temp_integ_max = max_output / self.Ki
        self.prev_temp = AMBIENT_TEMP
        self.prev_temp_time = 0.
        self.prev_temp_deriv = 0.
        self.prev_temp_integ = 0.
    # Returns the heating demand, bounded to 0.0 to max_output.  An
    # optional feedforward (a known demand, such as the heat taken by
    # extruded material) is added to the output; the integral term may
    # then go below zero, to correct a feedforward that is too high.
    def update(self, read_time, temp, target_temp, max_output,
               feedforward=0.):
        time_diff = read_time - self.prev_temp_time
        # Calculate change of temperature
        temp_diff = temp - self.prev_temp
        if time_diff >= self.min_deriv_time:
            temp_deriv = temp_diff / time_diff
        else:
            temp_deriv = (self.prev_temp_deriv * (self.min_deriv_time-time_diff)
                          + temp_diff) / self.min_deriv_time
        # Calculate accumulated temperature "error"
        temp_err = target_temp - temp
        temp_integ = self.prev_temp_integ + temp_err * time_diff
        integ_min = 0.
        if feedforward and self.Ki:
            integ_min = -feedforward / self.Ki
        temp_integ = max(integ_min, min(self.temp_integ_max, temp_integ))
        # Calculate output
        co = (self.Kp*temp_err + self.Ki*temp_integ - self.Kd*temp_deriv
              + feedforward)
        bounded_co = max(0., min(max_output, co))
        # Store state for next measurement
        self.prev_temp = temp
        self.prev_temp_time = read_time
        self.prev_temp_deriv = temp_deriv
        if co == bounded_co:
            self.prev_temp_integ = temp_integ
        return bounded_co
    def check_busy(self, smoothed_temp, target_temp):
        temp_diff = target_temp - smoothed_temp
        return (abs(temp_diff) > PID_SETTLE_DELTA
                or abs(self.prev_temp_deriv) > PID_SETTLE_SLOPE)
    def set_gains(self, Kp, Ki, Kd, max_output):
        # New gains (in the units of the pid_Kp/Ki/Kd options), keeping
        # the integral's contribution to the output
        out_integ = self.Ki * self.prev_temp_integ
        self.Kp = Kp / PID_PARAM_BASE
        self.Ki = Ki / PID_PARAM_BASE
        self.Kd = Kd / PID_PARAM_BASE
        self.temp_integ_max = 0.
        self.prev_temp_integ = 0.
        if self.Ki:
            self.temp_integ_max = max_output / self.Ki
            self.prev_temp_integ = out_integ / self.Ki
    def get_gains(self):
        return (self.Kp * PID_PARAM_BASE, self.Ki * PID_PARAM_BASE,
                self.Kd * PID_PARAM_BASE)
