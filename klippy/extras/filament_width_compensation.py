# Flow compensation from filament width measurements
#
# Copyright (C) 2019  Mustafa YILDIZ <mydiz@hotmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

# Filament diameter readings are queued with the extruder position at
# which the measured filament reaches the nozzle ('measurement_delay' mm
# later).  When that position is reached, flow is compensated for the
# measured diameter.  Compensation goes to gcode_move's separate flow
# compensation factor, so the user's M221 setting is left untouched.
class FilamentWidthCompensation:
    def __init__(self, printer, nominal_diameter, max_difference,
                 measurement_delay, measurement_interval):
        self.printer = printer
        self.nominal_diameter = nominal_diameter
        self.max_diameter = nominal_diameter + max_difference
        self.min_diameter = nominal_diameter - max_difference
        self.measurement_delay = measurement_delay
        self.measurement_interval = measurement_interval
        # Queue of [extruder position, diameter]
        self.readings = []
        self.first_position = 0.
    # Queue a reading if the extruder has moved far enough since the last
    # one; returns True if the reading was queued after an earlier one
    def add_reading(self, last_epos, diameter):
        position = last_epos + self.measurement_delay
        if not self.readings:
            self.readings.append([self.measurement_delay + last_epos,
                                  diameter])
            self.first_position = self.measurement_delay + last_epos
            return False
        next_reading_position = (self.readings[-1][0]
                                 + self.measurement_interval)
        if next_reading_position <= position:
            self.readings.append([position, diameter])
            return True
        return False
    def has_readings(self):
        return bool(self.readings)
    def get_pending_position(self):
        return self.readings[0][0]
    # Remove and return the next diameter if its position was reached
    def pop_due(self, last_epos):
        if self.readings and self.readings[0][0] <= last_epos:
            return self.readings.pop(0)[1]
        return None
    def clear(self):
        self.readings = []
    # Compensate flow for a diameter (no compensation when out of range)
    def apply_diameter(self, diameter):
        factor = 1.
        if self.min_diameter <= diameter <= self.max_diameter:
            percentage = round(self.nominal_diameter**2 / diameter**2 * 100)
            factor = percentage / 100.
        self._set_flow_compensation(factor)
    def reset_flow(self):
        self._set_flow_compensation(1.)
    def _set_flow_compensation(self, factor):
        gcode_move = self.printer.lookup_object('gcode_move')
        gcode_move.set_flow_compensation(factor)
