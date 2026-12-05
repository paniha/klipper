# Fans whose speed is set by rules evaluated once a second
#
# Copyright (C) 2016-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import fan

PIN_MIN_TIME = 0.100
RULE_INTERVAL = 1.

# Rule: run while any listed heater has a target or is above a temperature
class HeaterHotRule:
    def __init__(self, config, printer, speed, default_heaters=("extruder",),
                 heater_option="heater", temp_option="heater_temp"):
        self.printer = printer
        self.heater_names = config.getlist(heater_option, default_heaters)
        self.heater_temp = config.getfloat(temp_option, 50.0)
        self.speed = speed
        self.heaters = []
    def handle_ready(self):
        pheaters = self.printer.lookup_object('heaters')
        self.heaters = [pheaters.lookup_heater(n) for n in self.heater_names]
    def get_speed(self, eventtime):
        for heater in self.heaters:
            current_temp, target_temp = heater.get_temp(eventtime)
            if target_temp or current_temp > self.heater_temp:
                return self.speed
        return 0.

# Rule: run while steppers are enabled or a heater has a target, then
# at an idle speed for a number of seconds
class MotorsActiveRule:
    def __init__(self, config, printer, speed, idle_speed, idle_timeout,
                 stepper_option="stepper", heater_option="heater",
                 default_heaters=("extruder",), all_steppers_default=True):
        self.printer = printer
        self.stepper_names = config.getlist(stepper_option, None)
        if self.stepper_names is None and not all_steppers_default:
            self.stepper_names = []
        self.heater_names = config.getlist(heater_option, default_heaters)
        self.stepper_enable = printer.load_object(config, 'stepper_enable')
        self.speed = speed
        self.idle_speed = idle_speed
        self.idle_timeout = idle_timeout
        self.last_on = idle_timeout
        self.heaters = []
    def handle_connect(self):
        pheaters = self.printer.lookup_object('heaters')
        self.heaters = [pheaters.lookup_heater(n) for n in self.heater_names]
        all_steppers = self.stepper_enable.get_steppers()
        if self.stepper_names is None:
            self.stepper_names = all_steppers
            return
        if not all(x in all_steppers for x in self.stepper_names):
            raise self.printer.config_error(
                "One or more of these steppers are unknown: "
                 "%s (valid steppers are: %s)"
                % (self.stepper_names, ", ".join(all_steppers)))
    def get_speed(self, eventtime):
        active = False
        for name in self.stepper_names:
            active |= self.stepper_enable.lookup_enable(name).is_motor_enabled()
        for heater in self.heaters:
            _, target_temp = heater.get_temp(eventtime)
            if target_temp:
                active = True
        if active:
            self.last_on = 0
            return self.speed
        if self.last_on < self.idle_timeout:
            self.last_on += 1
            return self.idle_speed
        return 0.

# A fan driven by the highest speed any of its rules requests
class RuleFan:
    def __init__(self, config, rules, default_shutdown_speed=0.):
        self.printer = config.get_printer()
        self.printer.load_object(config, 'heaters')
        self.fan = fan.Fan(config,
                           default_shutdown_speed=default_shutdown_speed)
        self.rules = rules
        self.last_speed = 0.
        for rule in rules:
            if hasattr(rule, 'handle_connect'):
                self.printer.register_event_handler("klippy:connect",
                                                    rule.handle_connect)
            if hasattr(rule, 'handle_ready'):
                self.printer.register_event_handler("klippy:ready",
                                                    rule.handle_ready)
        lookup_rule_timer(config).add_fan(self)
    def get_status(self, eventtime):
        return self.fan.get_status(eventtime)
    def evaluate(self, eventtime):
        speed = max([rule.get_speed(eventtime) for rule in self.rules] + [0.])
        if speed != self.last_speed:
            self.last_speed = speed
            self.fan.set_speed(speed)

# One timer evaluates the rules of every rule-driven fan
class RuleTimer:
    def __init__(self, printer):
        self.printer = printer
        self.fans = []
        printer.register_event_handler("klippy:ready", self._handle_ready)
    def add_fan(self, rule_fan):
        self.fans.append(rule_fan)
    def _handle_ready(self):
        reactor = self.printer.get_reactor()
        reactor.register_timer(self._evaluate, reactor.monotonic()+PIN_MIN_TIME)
    def _evaluate(self, eventtime):
        for rule_fan in self.fans:
            rule_fan.evaluate(eventtime)
        return eventtime + RULE_INTERVAL

def lookup_rule_timer(config):
    printer = config.get_printer()
    rule_timer = printer.lookup_object("fan_rule_timer", None)
    if rule_timer is None:
        rule_timer = RuleTimer(printer)
        printer.add_object("fan_rule_timer", rule_timer)
    return rule_timer
