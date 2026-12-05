# Support a fan for cooling the MCU whenever a stepper or heater is on
#
# Copyright (C) 2019  Nils Friedchen <nils.friedchen@googlemail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import fan_rules

# [controller_fan] is a rule-driven fan with a "motors active" rule
def load_config_prefix(config):
    printer = config.get_printer()
    fan_speed = config.getfloat('fan_speed', default=1., minval=0., maxval=1.)
    idle_speed = config.getfloat('idle_speed', default=fan_speed,
                                 minval=0., maxval=1.)
    idle_timeout = config.getint("idle_timeout", default=30, minval=0)
    rule = fan_rules.MotorsActiveRule(config, printer, fan_speed,
                                      idle_speed, idle_timeout)
    return fan_rules.RuleFan(config, [rule])
