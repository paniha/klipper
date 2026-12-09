# Compatibility module for plugins that import or subclass the cartesian
# kinematics. The cartesian kinematics is now a preset of the generic
# cartesian kinematics (see cartesian_presets.py), and this module will
# be removed.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import configfile
from . import cartesian_presets

configfile.deprecated_names.note('kinematics.cartesian',
                                 'kinematics.cartesian_presets')

class CartKinematics(cartesian_presets.PresetCartesianKinematics):
    def __init__(self, toolhead, config):
        cartesian_presets.PresetCartesianKinematics.__init__(
            self, toolhead, config, 'cartesian')

def load_kinematics(toolhead, config):
    return CartKinematics(toolhead, config)
