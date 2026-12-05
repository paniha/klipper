# Cartesian-family kinematics (cartesian, corexy, corexz, hybrid_corexy,
# hybrid_corexz) as presets of the generic cartesian kinematics
#
# Copyright (C) 2016-2025  Kevin O'Connor <kevin@koconnor.net>
# Copyright (C) 2024-2025  Dmitry Butyugin <dmbutyugin@google.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import stepper
from . import generic_cartesian as gc
from . import kinematic_stepper as ks

# Stepper coefficients (x, y, z) for the rails of each kinematics: the
# rails defined by [stepper_x], [stepper_y], [stepper_z] and an
# optional [dual_carriage]
PRESETS = {
    'cartesian': {
        'rails': [(1., 0., 0.), (0., 1., 0.), (0., 0., 1.)],
        'cross_endstops': [],
        'single_x_stepper': False,
        'dual_carriage_axes': ['x', 'y'],
    },
    'corexy': {
        'rails': [(1., 1., 0.), (1., -1., 0.), (0., 0., 1.)],
        # (rail whose steppers are added, rail whose endstop gets them)
        'cross_endstops': [(1, 0), (0, 1)],
        'single_x_stepper': False,
        'dual_carriage_axes': None,
    },
    'corexz': {
        'rails': [(1., 0., 1.), (0., 1., 0.), (1., 0., -1.)],
        'cross_endstops': [(0, 2), (2, 0)],
        'single_x_stepper': False,
        'dual_carriage_axes': None,
    },
    'hybrid_corexy': {
        'rails': [(1., -1., 0.), (0., 1., 0.), (0., 0., 1.)],
        'cross_endstops': [(0, 1)],
        'single_x_stepper': True,
        'dual_carriage_axes': ['x'],
        'dual_carriage_coeffs': (1., 1., 0.),
        'dual_carriage_endstop_rail': 1,
    },
    'hybrid_corexz': {
        'rails': [(1., 0., -1.), (0., 1., 0.), (0., 0., 1.)],
        'cross_endstops': [(0, 2)],
        'single_x_stepper': True,
        'dual_carriage_axes': ['x'],
        'dual_carriage_coeffs': (1., 0., 1.),
        'dual_carriage_endstop_rail': 2,
    },
}

# A carriage built from an existing rail (the rail already holds its
# steppers, so add_stepper() is not used)
class RailCarriage:
    def __init__(self, axis, rail):
        self.axis = axis
        self.axis_name = "xyz"[axis]
        self.rail = rail
        self.dual_carriage = None
    def get_name(self):
        return self.axis_name
    def get_axis(self):
        return self.axis
    def get_rail(self):
        return self.rail
    def is_active(self):
        if self.dual_carriage is None:
            return True
        return self.dual_carriage.get_dc_module().is_active(self.rail)
    def set_dual_carriage(self, carriage):
        self.dual_carriage = carriage
    def get_dual_carriage(self):
        return self.dual_carriage

class RailDualCarriage:
    def __init__(self, printer, axis, rail, safe_dist, primary_carriage):
        self.printer = printer
        self.axis = axis
        self.axis_name = "xyz"[axis]
        self.rail = rail
        self.safe_dist = safe_dist
        self.primary_carriage = primary_carriage
        primary_carriage.set_dual_carriage(self)
    def get_name(self):
        return self.rail.get_name(short=True)
    def get_axis(self):
        return self.axis
    def get_rail(self):
        return self.rail
    def get_safe_dist(self):
        return self.safe_dist
    def get_dc_module(self):
        return self.printer.lookup_object('dual_carriage')
    def is_active(self):
        return self.get_dc_module().is_active(self.rail)
    def get_dual_carriage(self):
        return self.primary_carriage
    def get_primary_carriage(self):
        return self.primary_carriage

class PresetCartesianKinematics(gc.GenericCartesianKinematics):
    def __init__(self, toolhead, config, kin_name):
        self.kin_name = kin_name
        self.preset = PRESETS[kin_name]
        gc.GenericCartesianKinematics.__init__(self, toolhead, config)
        ranges = [r.get_range() for r in self.rails[:3]]
        self.axes_min = toolhead.Coord([r[0] for r in ranges])
        self.axes_max = toolhead.Coord([r[1] for r in ranges])
    def _load_kinematics(self, config):
        printer = config.get_printer()
        preset = self.preset
        # Setup axis rails
        self.rails = []
        for axis_name in 'xyz':
            section = config.getsection('stepper_' + axis_name)
            if axis_name == 'x' and preset['single_x_stepper']:
                self.rails.append(stepper.LookupRail(section))
            else:
                self.rails.append(stepper.LookupMultiRail(section))
        for src, dst in preset['cross_endstops']:
            steppers = self.rails[src].get_steppers()
            if preset['single_x_stepper']:
                steppers = steppers[:1]
            for s in steppers:
                self.rails[dst].get_endstops()[0][0].add_stepper(s)
        carriages = [RailCarriage(axis, rail)
                     for axis, rail in enumerate(self.rails)]
        rail_coeffs = list(preset['rails'])
        self.dc_carriages = []
        self.dual_carriage_axis = None
        if (preset['dual_carriage_axes'] is not None
            and config.has_section('dual_carriage')):
            dc_config = config.getsection('dual_carriage')
            axes = preset['dual_carriage_axes']
            if len(axes) > 1:
                dc_axis = dc_config.getchoice('axis', axes)
            else:
                dc_axis = dc_config.getchoice('axis', axes, default=axes[0])
            axis = "xyz".index(dc_axis)
            self.dual_carriage_axis = axis
            if preset['single_x_stepper']:
                dc_rail = stepper.LookupRail(dc_config)
                endstop_rail = self.rails[preset['dual_carriage_endstop_rail']]
                endstop_rail.get_endstops()[0][0].add_stepper(
                    dc_rail.get_steppers()[0])
                rail_coeffs.append(preset['dual_carriage_coeffs'])
            else:
                dc_rail = stepper.LookupMultiRail(dc_config)
                rail_coeffs.append(tuple(float(i == axis) for i in range(3)))
            self.rails.append(dc_rail)
            safe_dist = dc_config.getfloat('safe_distance', None, minval=0.)
            dc = RailDualCarriage(printer, axis, dc_rail, safe_dist,
                                  carriages[axis])
            self.dc_carriages.append(dc)
            carriages.append(dc)
        # Wrap every stepper with its generic kinematics coefficients
        self.kin_steppers = []
        for rail, coeffs in zip(self.rails, rail_coeffs):
            refs = [c for c in carriages if coeffs[c.get_axis()]
                    and c in carriages[:3]]
            for s in rail.get_steppers():
                self.kin_steppers.append(ks.KinematicStepper.from_stepper(
                    printer, s, coeffs, refs))
        self.primary_carriages = carriages[:3]
        self.carriages = {c.get_name(): c for c in carriages}
        self.all_carriages = dict(self.carriages)
    # Position from the first stepper of each rail (the active rail of a
    # dual carriage axis), as the fixed kinematics always calculated it
    def calc_position(self, stepper_positions):
        rails = self.rails[:3]
        if self.dc_module is not None:
            axis = self.dual_carriage_axis
            primary = self.dc_module.get_primary_rail(axis)
            if self.preset['single_x_stepper']:
                pos = [stepper_positions[r.get_name()] for r in self.rails]
                ycoeff = self.preset['rails'][0]
                other = 1 if ycoeff[1] else 2
                if primary is self.rails[3]:
                    res = [pos[3] - pos[other], pos[1], pos[2]]
                else:
                    res = [pos[0] + pos[other], pos[1], pos[2]]
                return res
            rails = list(rails)
            rails[axis] = primary or self.rails[axis]
        pos = [stepper_positions[r.get_name()] for r in rails]
        return self._calc_position_from_rails(pos)
    def _calc_position_from_rails(self, pos):
        kin = self.kin_name
        if kin == 'cartesian':
            return pos
        if kin == 'corexy':
            return [0.5 * (pos[0] + pos[1]), 0.5 * (pos[0] - pos[1]), pos[2]]
        if kin == 'corexz':
            return [0.5 * (pos[0] + pos[2]), pos[1], 0.5 * (pos[0] - pos[2])]
        if kin == 'hybrid_corexy':
            return [pos[0] + pos[1], pos[1], pos[2]]
        return [pos[0] + pos[2], pos[1], pos[2]]
    def set_position(self, newpos, homing_axes):
        for rail in self.rails:
            rail.set_position(newpos)
        for axis_name in homing_axes:
            axis = "xyz".index(axis_name)
            rail = None
            if self.dc_module is not None and axis == self.dual_carriage_axis:
                rail = self.dc_module.get_primary_rail(axis)
            if rail is None:
                rail = self.rails[axis]
            self.limits[axis] = rail.get_range()
    def get_status(self, eventtime):
        axes = [a for a, (l, h) in zip("xyz", self.limits) if l <= h]
        return {
            'homed_axes': "".join(axes),
            'axis_minimum': self.axes_min,
            'axis_maximum': self.axes_max,
        }

def load_preset(toolhead, config, kin_name):
    return PresetCartesianKinematics(toolhead, config, kin_name)
