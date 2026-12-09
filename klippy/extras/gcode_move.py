# G-Code G1 movement commands (and associated coordinate manipulation)
#
# Copyright (C) 2016-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import configfile

# Order of the built-in move transforms (see add_move_transform)
LEGACY_TRANSFORM_PRIORITY = 0
TRANSFORM_PRIORITIES = {
    'tuning_tower': 10,
    'exclude_object': 20,
    'skew_correction': 30,
    'z_thermal_adjust': 40,
    'bed_level': 50,      # bed_mesh or bed_tilt
}

# Returned by the deprecated set_move_transform(). Plugins store it and
# forward moves to it, sometimes under a name other than
# 'next_transform'. It always forwards to the stage that currently
# follows the plugin's transform, so stages added later at run time
# (such as exclude_object and tuning_tower) are not skipped.
class LegacyNextStage:
    def __init__(self, gcode_move, transform, seq):
        self.gcode_move = gcode_move
        self.transform = transform
        self.seq = seq
    def move(self, newpos, speed):
        return self.gcode_move._get_next_stage(self.transform).move(
            newpos, speed)
    def get_position(self):
        return self.gcode_move._get_next_stage(self.transform).get_position()
    def __getattr__(self, name):
        if name.startswith('_') or name in ('gcode_move', 'transform', 'seq'):
            raise AttributeError(name)
        return getattr(self.gcode_move._get_next_stage(self.transform), name)

class GCodeMove:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self.is_printer_ready = False
        # Register g-code commands
        gcode = printer.lookup_object('gcode')
        handlers = [
            'G1', 'G20', 'G21',
            'M82', 'M83', 'G90', 'G91', 'G92', 'M220', 'M221',
            'SET_GCODE_OFFSET', 'SAVE_GCODE_STATE', 'RESTORE_GCODE_STATE',
        ]
        for cmd in handlers:
            func = getattr(self, 'cmd_' + cmd)
            desc = getattr(self, 'cmd_' + cmd + '_help', None)
            gcode.register_command(cmd, func, False, desc)
        gcode.register_command('G0', self.cmd_G1)
        gcode.register_command('M114', self.cmd_M114, True)
        gcode.register_command('GET_POSITION', self.cmd_GET_POSITION, True,
                               desc=self.cmd_GET_POSITION_help)
        self.Coord = gcode.Coord
        # G-Code coordinate manipulation
        self.absolute_coord = self.allow_absolute_extrude = True
        self.base_position = [0.0, 0.0, 0.0, 0.0]
        self.last_position = [0.0, 0.0, 0.0, 0.0]
        self.homing_position = [0.0, 0.0, 0.0, 0.0]
        self.axis_map = {'X':0, 'Y': 1, 'Z': 2, 'E': 3}
        self.speed = 25.
        self.speed_factor = 1. / 60.
        # extrude_factor = user_extrude_factor (M221) * flow_compensation
        # (set by filament width sensors)
        self.extrude_factor = 1.
        self.user_extrude_factor = 1.
        self.flow_compensation = 1.
        # G-Code state
        self.saved_states = {}
        self.move_transform = self.move_with_transform = None
        self.position_with_transform = (lambda: [0., 0., 0., 0.])
        self.transform_stages = {}
        self.transform_seq = 0
        self.stage_links = []
        # Register callbacks
        printer.register_event_handler("klippy:ready", self._handle_ready)
        printer.register_event_handler("klippy:shutdown", self._handle_shutdown)
        printer.register_event_handler("klippy:analyze_shutdown",
                                       self._handle_analyze_shutdown)
        printer.register_event_handler("toolhead:set_position",
                                       self.reset_last_position)
        printer.register_event_handler("toolhead:manual_move",
                                       self.reset_last_position)
        printer.register_event_handler("toolhead:update_extra_axes",
                                       self._update_extra_axes)
        printer.register_event_handler("gcode:command_error",
                                       self.reset_last_position)
        printer.register_event_handler("extruder:activate_extruder",
                                       self._handle_activate_extruder)
        printer.register_event_handler("homing:home_axes",
                                       self._handle_homing_home_axes)
    def _handle_ready(self):
        self.is_printer_ready = True
        self._link_transforms()
        self.reset_last_position()
    def _handle_shutdown(self):
        self.is_printer_ready = False
    def _handle_analyze_shutdown(self, msg, details):
        logging.info("gcode state: absolute_coord=%s absolute_extrude=%s"
                     " base_position=%s last_position=%s homing_position=%s"
                     " speed_factor=%s extrude_factor=%s speed=%s",
                     self.absolute_coord, self.allow_absolute_extrude,
                     self.base_position, self.last_position,
                     self.homing_position, self.speed_factor,
                     self.extrude_factor, self.speed)
    def _handle_activate_extruder(self):
        self.reset_last_position()
        self.user_extrude_factor = 1.
        self.extrude_factor = self.flow_compensation
        self.base_position[3] = self.last_position[3]
    def _handle_homing_home_axes(self, homing_state):
        self.reset_last_position()
        for axis in homing_state.get_axes():
            self.base_position[axis] = self.homing_position[axis]
    # Move transforms are named stages between G-Code moves and the
    # toolhead.  Each stage implements move() and get_position() and
    # forwards to its 'next_transform' attribute, which is set here.
    # Stages are ordered by priority: lowest (closest to the G-Code)
    # first, highest (closest to the toolhead) last.
    def add_move_transform(self, name, transform, priority=None):
        if priority is None:
            priority = TRANSFORM_PRIORITIES[name]
        if name in self.transform_stages:
            raise self.printer.config_error(
                "G-Code move transform '%s' already specified" % (name,))
        self.transform_seq += 1
        self.transform_stages[name] = (priority, self.transform_seq,
                                       transform)
        self._link_transforms()
    def remove_move_transform(self, name):
        if self.transform_stages.pop(name, None) is not None:
            self._link_transforms()
    def _link_transforms(self):
        stages = sorted(self.transform_stages.values(), key=lambda s: s[:2])
        head = self.printer.lookup_object('toolhead', None)
        links = []
        for priority, seq, transform in reversed(stages):
            transform.next_transform = head
            links.append((transform, head))
            head = transform
        self.stage_links = links
        self.move_transform = stages[0][2] if stages else None
        if head is not None:
            self.move_with_transform = head.move
            self.position_with_transform = head.get_position
    def _get_next_stage(self, transform):
        for t, next_stage in self.stage_links:
            if t is transform:
                return next_stage
        return self.printer.lookup_object('toolhead')
    # Deprecated interface: install 'transform' as the outermost stage,
    # or, given the value a previous call returned, remove the stages
    # installed since that call.  Returns a stand-in for the next stage
    # (see LegacyNextStage).
    def set_move_transform(self, transform, force=False):
        configfile.deprecated_names.note(
            "gcode_move.set_move_transform()",
            "gcode_move.add_move_transform(name, transform)")
        if self.transform_stages and not force:
            raise self.printer.config_error(
                "G-Code move transform already specified")
        old_transform = self.move_transform
        if old_transform is None:
            old_transform = self.printer.lookup_object('toolhead', None)
        stages = sorted(self.transform_stages.items(), key=lambda s: s[1][:2])
        if isinstance(transform, LegacyNextStage):
            # Remove the stage that received this value, and any legacy
            # stages installed after it
            for name, (p, seq, t) in stages:
                if name.startswith("legacy-") and -seq >= transform.seq:
                    del self.transform_stages[name]
            self._link_transforms()
            return old_transform
        known = [t for n, (p, q, t) in stages]
        toolhead = self.printer.lookup_object('toolhead', None)
        if transform in known or (transform is toolhead and toolhead):
            for name, (p, q, t) in stages:
                if t is transform:
                    break
                if name.startswith("legacy-"):
                    del self.transform_stages[name]
            self._link_transforms()
            return old_transform
        # Newest legacy stage goes outermost (sorted by negated sequence)
        self.transform_seq += 1
        self.transform_stages["legacy-%d" % (self.transform_seq,)] = (
            LEGACY_TRANSFORM_PRIORITY, -self.transform_seq, transform)
        self._link_transforms()
        return LegacyNextStage(self, transform, self.transform_seq)
    def _get_gcode_position(self):
        p = [lp - bp for lp, bp in zip(self.last_position, self.base_position)]
        p[3] /= self.extrude_factor
        return p
    def _get_gcode_speed(self):
        return self.speed / self.speed_factor
    def _get_gcode_speed_override(self):
        return self.speed_factor * 60.
    def get_status(self, eventtime=None):
        move_position = self._get_gcode_position()
        return {
            'speed_factor': self._get_gcode_speed_override(),
            'speed': self._get_gcode_speed(),
            'extrude_factor': self.user_extrude_factor,
            'flow_compensation': self.flow_compensation,
            'absolute_coordinates': self.absolute_coord,
            'absolute_extrude': self.allow_absolute_extrude,
            'homing_origin': self.Coord(self.homing_position),
            'position': self.Coord(self.last_position),
            'gcode_position': self.Coord(move_position),
            'axis_map': self.axis_map,
        }
    def reset_last_position(self):
        if self.is_printer_ready:
            self.last_position = self.position_with_transform()
    def _update_extra_axes(self):
        toolhead = self.printer.lookup_object('toolhead')
        axis_map = {'X':0, 'Y': 1, 'Z': 2, 'E': 3}
        extra_axes = toolhead.get_extra_axes()
        for index, ea in enumerate(extra_axes):
            if ea is None:
                continue
            gcode_id = ea.get_axis_gcode_id()
            if (gcode_id is None or len(gcode_id) != 1 or not gcode_id.isupper()
                or gcode_id in axis_map or gcode_id in "FN"):
                continue
            axis_map[gcode_id] = index
        self.axis_map = axis_map
        self.base_position[4:] = [0.] * (len(extra_axes) - 4)
        self.reset_last_position()
    # G-Code movement commands
    def cmd_G1(self, gcmd):
        # Move
        params = gcmd.get_command_parameters()
        try:
            for axis, pos in self.axis_map.items():
                if axis in params:
                    v = float(params[axis])
                    absolute_coord = self.absolute_coord
                    if axis == 'E':
                        v *= self.extrude_factor
                        if not self.allow_absolute_extrude:
                            absolute_coord = False
                    if not absolute_coord:
                        # value relative to position of last move
                        self.last_position[pos] += v
                    else:
                        # value relative to base coordinate position
                        self.last_position[pos] = v + self.base_position[pos]
            if 'F' in params:
                gcode_speed = float(params['F'])
                if gcode_speed <= 0.:
                    raise gcmd.error("Invalid speed in '%s'"
                                     % (gcmd.get_commandline(),))
                self.speed = gcode_speed * self.speed_factor
        except ValueError as e:
            raise gcmd.error("Unable to parse move '%s'"
                             % (gcmd.get_commandline(),))
        self.move_with_transform(self.last_position, self.speed)
    # G-Code coordinate manipulation
    def cmd_G20(self, gcmd):
        # Set units to inches
        raise gcmd.error('Machine does not support G20 (inches) command')
    def cmd_G21(self, gcmd):
        # Set units to millimeters
        pass
    def cmd_M82(self, gcmd):
        # Don't force relative distances for extrusion
        self.allow_absolute_extrude = True
    def cmd_M83(self, gcmd):
        # Force relative distances for extrusion
        self.allow_absolute_extrude = False
    def cmd_G90(self, gcmd):
        # Use absolute coordinates
        self.absolute_coord = True
    def cmd_G91(self, gcmd):
        # Use relative coordinates
        self.absolute_coord = False
    def cmd_G92(self, gcmd):
        # Set position
        offsets = [ gcmd.get_float(a, None) for a in 'XYZE' ]
        for i, offset in enumerate(offsets):
            if offset is not None:
                if i == 3:
                    offset *= self.extrude_factor
                self.base_position[i] = self.last_position[i] - offset
        if offsets == [None, None, None, None]:
            self.base_position[:4] = self.last_position[:4]
    def cmd_M114(self, gcmd):
        # Get Current Position
        p = self._get_gcode_position()
        gcmd.respond_raw("X:%.3f Y:%.3f Z:%.3f E:%.3f" % tuple(p[:4]))
    def cmd_M220(self, gcmd):
        # Set speed factor override percentage
        value = gcmd.get_float('S', 100., above=0.) / (60. * 100.)
        self.speed = self._get_gcode_speed() * value
        self.speed_factor = value
    def _set_extrude_factor(self, new_extrude_factor):
        last_e_pos = self.last_position[3]
        e_value = (last_e_pos - self.base_position[3]) / self.extrude_factor
        self.base_position[3] = last_e_pos - e_value * new_extrude_factor
        self.extrude_factor = new_extrude_factor
    def set_flow_compensation(self, factor):
        if factor == self.flow_compensation:
            return
        self.flow_compensation = factor
        self._set_extrude_factor(self.user_extrude_factor * factor)
    def cmd_M221(self, gcmd):
        # Set extrude factor override percentage
        self.user_extrude_factor = gcmd.get_float('S', 100., above=0.) / 100.
        self._set_extrude_factor(self.user_extrude_factor
                                 * self.flow_compensation)
    cmd_SET_GCODE_OFFSET_help = "Set a virtual offset to g-code positions"
    def cmd_SET_GCODE_OFFSET(self, gcmd):
        move_delta = [0., 0., 0., 0.]
        for pos, axis in enumerate('XYZE'):
            offset = gcmd.get_float(axis, None)
            if offset is None:
                offset = gcmd.get_float(axis + '_ADJUST', None)
                if offset is None:
                    continue
                offset += self.homing_position[pos]
            delta = offset - self.homing_position[pos]
            move_delta[pos] = delta
            self.base_position[pos] += delta
            self.homing_position[pos] = offset
        # Move the toolhead the given offset if requested
        if gcmd.get_int('MOVE', 0):
            speed = gcmd.get_float('MOVE_SPEED', self.speed, above=0.)
            for pos, delta in enumerate(move_delta):
                self.last_position[pos] += delta
            self.move_with_transform(self.last_position, speed)
    cmd_SAVE_GCODE_STATE_help = "Save G-Code coordinate state"
    def cmd_SAVE_GCODE_STATE(self, gcmd):
        state_name = gcmd.get('NAME', 'default')
        self.saved_states[state_name] = {
            'absolute_coord': self.absolute_coord,
            'allow_absolute_extrude': self.allow_absolute_extrude,
            'base_position': list(self.base_position),
            'last_position': list(self.last_position),
            'homing_position': list(self.homing_position),
            'speed': self.speed, 'speed_factor': self.speed_factor,
            'extrude_factor': self.extrude_factor,
            'user_extrude_factor': self.user_extrude_factor,
        }
    cmd_RESTORE_GCODE_STATE_help = "Restore a previously saved G-Code state"
    def cmd_RESTORE_GCODE_STATE(self, gcmd):
        state_name = gcmd.get('NAME', 'default')
        state = self.saved_states.get(state_name)
        if state is None:
            raise gcmd.error("Unknown g-code state: %s" % (state_name,))
        # Restore state
        self.absolute_coord = state['absolute_coord']
        self.allow_absolute_extrude = state['allow_absolute_extrude']
        self.base_position[:4] = state['base_position'][:4]
        self.homing_position = list(state['homing_position'])
        self.speed = state['speed']
        self.speed_factor = state['speed_factor']
        self.extrude_factor = state['extrude_factor']
        self.user_extrude_factor = state['user_extrude_factor']
        # Restore the relative E position
        e_diff = self.last_position[3] - state['last_position'][3]
        self.base_position[3] += e_diff
        # Re-apply the current flow compensation if it changed since the save
        new_extrude_factor = self.user_extrude_factor * self.flow_compensation
        if new_extrude_factor != self.extrude_factor:
            self._set_extrude_factor(new_extrude_factor)
        # Move the toolhead back if requested
        if gcmd.get_int('MOVE', 0):
            speed = gcmd.get_float('MOVE_SPEED', self.speed, above=0.)
            self.last_position[:3] = state['last_position'][:3]
            self.move_with_transform(self.last_position, speed)
    cmd_GET_POSITION_help = (
        "Return information on the current location of the toolhead")
    def cmd_GET_POSITION(self, gcmd):
        toolhead = self.printer.lookup_object('toolhead', None)
        if toolhead is None:
            raise gcmd.error("Printer not ready")
        kin = toolhead.get_kinematics()
        steppers = kin.get_steppers()
        mcu_pos = " ".join(["%s:%d" % (s.get_name(), s.get_mcu_position())
                            for s in steppers])
        cinfo = [(s.get_name(), s.get_commanded_position()) for s in steppers]
        stepper_pos = " ".join(["%s:%.6f" % (a, v) for a, v in cinfo])
        kinfo = zip("XYZ", kin.calc_position(dict(cinfo)))
        kin_pos = " ".join(["%s:%.6f" % (a, v) for a, v in kinfo])
        toolhead_pos = " ".join(["%s:%.6f" % (a, v) for a, v in zip(
            "XYZE", toolhead.get_position()[:4])])
        gcode_pos = " ".join(["%s:%.6f"  % (a, v)
                              for a, v in zip("XYZE", self.last_position)])
        base_pos = " ".join(["%s:%.6f"  % (a, v)
                             for a, v in zip("XYZE", self.base_position)])
        homing_pos = " ".join(["%s:%.6f"  % (a, v)
                               for a, v in zip("XYZ", self.homing_position)])
        gcmd.respond_info("mcu: %s\n"
                          "stepper: %s\n"
                          "kinematic: %s\n"
                          "toolhead: %s\n"
                          "gcode: %s\n"
                          "gcode base: %s\n"
                          "gcode homing: %s"
                          % (mcu_pos, stepper_pos, kin_pos, toolhead_pos,
                             gcode_pos, base_pos, homing_pos))

def load_config(config):
    return GCodeMove(config)
