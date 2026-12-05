# A fan combining heater and motor rules (see fan_rules.py)
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import fan_rules

# [rule_fan] combines any of these rules in one fan, running at the
# highest speed any of them requests:
#   hot_heaters, hot_temp, hot_speed: on while a listed heater has a
#     target or is above hot_temp
#   active_steppers, active_heaters, active_speed, idle_speed,
#   idle_timeout: on while a listed stepper is enabled or a listed
#     heater has a target, then at idle_speed for idle_timeout seconds
def load_config_prefix(config):
    printer = config.get_printer()
    printer.load_object(config, 'heaters')
    rules = []
    if config.get('hot_heaters', None) is not None:
        speed = config.getfloat('hot_speed', 1., minval=0., maxval=1.)
        rules.append(fan_rules.HeaterHotRule(
            config, printer, speed,
            heater_option='hot_heaters', temp_option='hot_temp'))
    if (config.get('active_steppers', None) is not None
        or config.get('active_heaters', None) is not None):
        speed = config.getfloat('active_speed', 1., minval=0., maxval=1.)
        idle_speed = config.getfloat('idle_speed', speed,
                                     minval=0., maxval=1.)
        idle_timeout = config.getint('idle_timeout', 30, minval=0)
        rules.append(fan_rules.MotorsActiveRule(
            config, printer, speed, idle_speed, idle_timeout,
            stepper_option='active_steppers', heater_option='active_heaters',
            default_heaters=(), all_steppers_default=False))
    if not rules:
        raise config.error("rule_fan '%s': no rules configured (set"
                           " hot_heaters and/or active_steppers)"
                           % (config.get_name().split()[-1],))
    # Like heater_fan, run at full speed on shutdown if a heater may be hot
    has_hot_rule = isinstance(rules[0], fan_rules.HeaterHotRule)
    return fan_rules.RuleFan(config, rules,
                             default_shutdown_speed=1. if has_hot_rule else 0.)
