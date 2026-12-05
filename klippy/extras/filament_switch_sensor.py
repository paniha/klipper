# Generic Filament Sensor Module
#
# Copyright (C) 2019  Eric Callahan <arksine.code@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import configfile
from . import digital_input

# The runout policy now lives in digital_input
__getattr__ = configfile.deprecated_names.module_getattr(__name__, {
    'RunoutHelper': ('digital_input.RunoutPolicy',
                     digital_input.RunoutPolicy)})

# [filament_switch_sensor] is a digital input with a runout policy
class SwitchSensor:
    def __init__(self, config):
        self.input = digital_input.DigitalInput(config, 'switch_pin')
        self.runout_helper = digital_input.RunoutPolicy(config)
        self.input.add_callback(self.runout_helper.note_filament_present)
        self.get_status = self.runout_helper.get_status

def load_config_prefix(config):
    return SwitchSensor(config)
