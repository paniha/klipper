# Code for supporting multiple steppers in single filament extruder.
#
# Copyright (C) 2019 Simo Apell <simo.apell@live.fi>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import manual_stepper

# [extruder_stepper] is a manual stepper that starts synced to the
# extruder named in its 'extruder' option
def load_config_prefix(config):
    return manual_stepper.ManualStepper(config,
                                        default_extruder=config.get('extruder'))
