# Package definition for the kinematics directory
#
# Copyright (C) 2018  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import importlib

# Load the kinematics named by the [printer] "kinematics" option.  The
# cartesian family (cartesian, corexy, corexz, hybrid_corexy and
# hybrid_corexz) are presets of generic_cartesian. Their old modules
# remain only for plugins that import them, and are not used here.
def load_kinematics(toolhead, config, kin_name):
    from . import cartesian_presets
    if kin_name in cartesian_presets.PRESETS:
        return cartesian_presets.load_preset(toolhead, config, kin_name)
    mod = importlib.import_module('kinematics.' + kin_name)
    return mod.load_kinematics(toolhead, config)
