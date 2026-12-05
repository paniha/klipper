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
        self.Kp = config.getfloat('pid_Kp') / PID_PARAM_BASE
        self.Ki = config.getfloat('pid_Ki') / PID_PARAM_BASE
        self.Kd = config.getfloat('pid_Kd') / PID_PARAM_BASE
        self.min_deriv_time = min_deriv_time
        self.temp_integ_max = 0.
        if self.Ki:
            self.temp_integ_max = max_output / self.Ki
        self.prev_temp = AMBIENT_TEMP
        self.prev_temp_time = 0.
        self.prev_temp_deriv = 0.
        self.prev_temp_integ = 0.
    # Returns the heating demand, bounded to 0.0 to max_output
    def update(self, read_time, temp, target_temp, max_output):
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
        temp_integ = max(0., min(self.temp_integ_max, temp_integ))
        # Calculate output
        co = self.Kp*temp_err + self.Ki*temp_integ - self.Kd*temp_deriv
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
