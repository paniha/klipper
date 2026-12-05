# Code for handling the kinematics of hybrid-corexz robots
#
# Copyright (C) 2021  Fabrice Gallet <tircown@gmail.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import cartesian_presets

# A preset of the generic cartesian kinematics
def load_kinematics(toolhead, config):
    return cartesian_presets.load_preset(toolhead, config, 'hybrid_corexz')
