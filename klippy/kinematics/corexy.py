# Code for handling the kinematics of corexy robots
#
# Copyright (C) 2017-2021  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import cartesian_presets

# A preset of the generic cartesian kinematics
def load_kinematics(toolhead, config):
    return cartesian_presets.load_preset(toolhead, config, 'corexy')
