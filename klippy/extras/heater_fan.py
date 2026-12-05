# Support fans that are enabled when a heater is on
#
# Copyright (C) 2016-2020  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import fan_rules

# [heater_fan] is a rule-driven fan with a single "heater hot" rule
def load_config_prefix(config):
    printer = config.get_printer()
    printer.load_object(config, 'heaters')
    fan_speed = config.getfloat("fan_speed", 1., minval=0., maxval=1.)
    rule = fan_rules.HeaterHotRule(config, printer, fan_speed)
    return fan_rules.RuleFan(config, [rule], default_shutdown_speed=1.)
