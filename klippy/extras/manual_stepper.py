# Support for a manual controlled stepper
#
# Copyright (C) 2019-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import stepper
from kinematics import extruder
from . import aux_motion, homing

# Parse STOP_ON_ENDSTOP=[try_][inverted_](home|probe); returns
# (is_probe, triggered, check_triggered)
def parse_stop_on_endstop(printer, gcmd, cmd, value, allow_probe=True):
    old_map = {'-2': 'try_inverted_home', '-1': 'inverted_home',
               '1': 'home', '2': 'try_home'}.get(value)
    if old_map is not None:
        pconfig = printer.lookup_object('configfile')
        pconfig.deprecate_gcode(cmd, "STOP_ON_ENDSTOP", value)
        value = old_map
    is_try = value.startswith('try_')
    value = value[is_try*4:]
    is_inverted = value.startswith('inverted_')
    value = value[is_inverted*9:]
    if value != "home" and (value != "probe" or not allow_probe):
        raise gcmd.error("Unknown STOP_ON_ENDSTOP request")
    return value == "probe", not is_inverted, not is_try

# A stepper outside the main kinematics.  Its motion source is its own
# move queue (MANUAL_STEPPER), an extra G-Code axis (GCODE_AXIS), or an
# extruder it is synced to (SYNC_EXTRUDER_MOTION).  [extruder_stepper]
# is a manual stepper that starts synced to an extruder, and the stepper
# of an [extruder] is one that starts synced to its own extruder
# ('own_extruder').
class ManualStepper(aux_motion.AuxAxisMotion):
    def __init__(self, config, default_extruder=None, own_extruder=False):
        self.printer = config.get_printer()
        self.name = config.get_name()
        stepper_name = self.name.split()[-1]
        if config.get('endstop_pin', None) is not None:
            self.can_home = True
            rail = stepper.LookupRail(
                config, need_position_minmax=False, default_position_endstop=0.)
            steppers = rail.get_steppers()
        else:
            self.can_home = False
            rail = stepper.PrinterStepper(config)
            steppers = [rail]
        self.velocity = config.getfloat('velocity', 5., above=0.)
        self.accel = config.getfloat('accel', 0., minval=0.)
        self.pos_min = config.getfloat('position_min', None)
        self.pos_max = config.getfloat('position_max', None)
        # Setup iterative solver
        self.printer.load_object(config, 'motion_queuing')
        aux_motion.AuxAxisMotion.__init__(self, self.printer, rail, steppers)
        self.homing_accel = self.accel
        self.trapq_append = self.queue.trapq_append
        self.rail.setup_itersolve('cartesian_stepper_alloc', 1., 0., 0.)
        self.rail.set_trapq(self.trapq)
        self.manual_sk = self.steppers[0].get_stepper_kinematics()
        # Extruder synchronization (pressure advance, rotation distance)
        self.extruder_stepper = None
        if len(self.steppers) == 1:
            self.extruder_stepper = extruder.ExtruderStepper(
                config, mcu_stepper=self.steppers[0], aux_stepper=self,
                own_extruder=own_extruder)
        if default_extruder is None and not own_extruder:
            default_extruder = config.get('extruder', None)
        self.start_extruder = default_extruder
        self.sync_start = (0., 0.)
        # Homing to an extruder endstop (see extruder_endstop.py)
        self.homing_speed = config.getfloat('homing_speed', self.velocity,
                                            above=0.)
        self.own_endstop = None
        if self.can_home and self.extruder_stepper is not None:
            mcu_endstop, endstop_name = rail.get_endstops()[0]
            if hasattr(mcu_endstop, 'prepare_stepper'):
                endstops = self.printer.load_object(config,
                                                    'extruder_endstop')
                self.own_endstop = endstops.add_endstop(
                    config, stepper_name, mcu_endstop, endstop_name)
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        # Registered with toolhead as an axtra axis
        self.axis_gcode_id = None
        self.instant_corner_v = 0.
        self.gaxis_limit_velocity = self.gaxis_limit_accel = 0.
        # Register commands
        gcode = self.printer.lookup_object('gcode')
        gcode.register_mux_command('MANUAL_STEPPER', "STEPPER",
                                   stepper_name, self.cmd_MANUAL_STEPPER,
                                   desc=self.cmd_MANUAL_STEPPER_help)
        if self.extruder_stepper is not None:
            gcode.register_mux_command("HOME_EXTRUDER", "EXTRUDER",
                                       stepper_name, self.cmd_HOME_EXTRUDER,
                                       desc=self.cmd_HOME_EXTRUDER_help)
            if own_extruder and stepper_name == 'extruder':
                gcode.register_mux_command(
                    "HOME_EXTRUDER", "EXTRUDER", None,
                    self.cmd_default_HOME_EXTRUDER,
                    desc=self.cmd_HOME_EXTRUDER_help)
    def _handle_connect(self):
        if self.start_extruder:
            self.extruder_stepper.sync_to_extruder(self.start_extruder)
    def get_name(self):
        return self.name
    def get_status(self, eventtime):
        if self.extruder_stepper is None:
            return {}
        return self.extruder_stepper.get_status(eventtime)
    def find_past_position(self, print_time):
        return self.extruder_stepper.find_past_position(print_time)
    def synced_extruder(self):
        if self.extruder_stepper is None:
            return None
        return self.extruder_stepper.motion_queue
    # Callbacks from ExtruderStepper when changing the motion source
    # The manual position keeps tracking the stepper while it follows an
    # extruder: on unsync it is the position at sync plus the distance
    # the extruder moved it.
    def note_extruder_sync(self, extruder_position):
        if self.axis_gcode_id is not None:
            raise self.printer.command_error(
                "Must unregister from gcode axis first")
        if self.extruder_stepper.motion_queue is None:
            self.sync_start = (self.commanded_pos, extruder_position)
        else:
            # Switching extruders: carry the distance moved so far
            moved = (self.steppers[0].get_commanded_position()
                     - self.sync_start[1])
            self.sync_start = (self.sync_start[0] + moved, extruder_position)
    def note_extruder_unsync(self):
        mcu_stepper = self.steppers[0]
        manual_pos, extruder_pos = self.sync_start
        moved = mcu_stepper.get_commanded_position() - extruder_pos
        # Swapping kinematics keeps the stepper's mcu position
        mcu_stepper.set_stepper_kinematics(self.manual_sk)
        self.rail.set_trapq(self.trapq)
        self.do_set_position(manual_pos + moved)
    def do_enable(self, enable):
        stepper_names = [s.get_name() for s in self.steppers]
        stepper_enable = self.printer.lookup_object('stepper_enable')
        stepper_enable.set_motors_enable(stepper_names, enable)
    # Homing
    def _lookup_endstop(self, endstop_name):
        # The named extruder endstop, else the stepper's own endstop (None
        # for an own endstop that only this stepper can use)
        if endstop_name is not None:
            endstops = self.printer.lookup_object('extruder_endstop', None)
            if endstops is None:
                raise self.printer.command_error(
                    "Unknown extruder endstop '%s'" % (endstop_name,))
            return endstops.lookup_endstop(endstop_name)
        if self.own_endstop is None and not self.can_home:
            raise self.printer.command_error(
                "No endstop for this manual stepper")
        return self.own_endstop
    def _homing_move(self, owner, endstops, movepos, speed,
                     probe_pos, triggered, check_trigger):
        self.last_home_triggered = False
        self.last_home_distance = 0.
        hmove = homing.HomingMove(self.printer, endstops, owner)
        hmove.check_probe_skew = owner is self
        try:
            return hmove.homing_move([movepos, 0., 0., 0.], speed,
                                     probe_pos=probe_pos, triggered=triggered,
                                     check_triggered=check_trigger)
        except self.printer.command_error:
            if self.printer.is_shutdown():
                raise self.printer.command_error(
                    "Homing failed due to printer shutdown")
            raise
        finally:
            # Record how far the stepper moved up to the trigger
            self.last_home_triggered = bool(hmove.trigger_times)
            stepper = self.steppers[0]
            for sp in hmove.stepper_positions:
                if sp.stepper is stepper and sp.trig_pos is not None:
                    self.last_home_distance = (
                        (sp.trig_pos - sp.start_pos) * stepper.get_step_dist())
    def do_homing_move(self, movepos, speed, accel,
                       probe_pos, triggered, check_trigger, endstop=None):
        if endstop is None:
            endstop = self._lookup_endstop(None)
        self.homing_accel = accel
        if endstop is None:
            self._homing_move(self, self.rail.get_endstops(), movepos, speed,
                              probe_pos, triggered, check_trigger)
        else:
            endstop.attach(self.steppers)
            try:
                self._homing_move(self, endstop.get_endstops(), movepos,
                                  speed, probe_pos, triggered, check_trigger)
            finally:
                endstop.detach()
        self.sync_print_time()
    def _home_motion_queue(self, pextruder, distance, speed, accel, endstop,
                           triggered, check_trigger):
        # Move the extruder and every stepper synced to it
        motion = extruder.ExtruderQueueMotion(pextruder, self.steppers[0],
                                              accel)
        endstop.attach(motion.get_steppers())
        try:
            toolhead = self.printer.lookup_object('toolhead')
            toolhead.flush_step_generation()
            movepos = pextruder.get_motor_position() + distance
            self._homing_move(motion, endstop.get_endstops(), movepos, speed,
                              True, triggered, check_trigger)
        finally:
            endstop.detach()
    def _check_move_range(self, gcmd, movepos):
        if ((self.pos_min is not None and movepos < self.pos_min)
            or (self.pos_max is not None and movepos > self.pos_max)):
            raise gcmd.error("Move out of range")
    def get_kind(self):
        if self.extruder_stepper is not None:
            return self.extruder_stepper.kind
        return "Stepper"
    cmd_HOME_EXTRUDER_help = (
        "Move an extruder stepper (and what moves with it) until an endstop"
        " triggers")
    def cmd_default_HOME_EXTRUDER(self, gcmd):
        pextruder = self.printer.lookup_object('toolhead').get_extruder()
        es = getattr(pextruder, 'extruder_stepper', None)
        if es is None or es.aux_stepper is None:
            raise gcmd.error("Active extruder does not have a stepper")
        es.aux_stepper.cmd_HOME_EXTRUDER(gcmd)
    def cmd_HOME_EXTRUDER(self, gcmd):
        distance = gcmd.get_float('DISTANCE')
        if not distance:
            raise gcmd.error("DISTANCE must not be zero")
        speed = gcmd.get_float('SPEED', self.homing_speed, above=0.)
        accel = gcmd.get_float('ACCEL', self.accel, minval=0.)
        is_probe, triggered, check_trigger = parse_stop_on_endstop(
            self.printer, gcmd, "HOME_EXTRUDER",
            gcmd.get('STOP_ON_ENDSTOP', 'home'), allow_probe=False)
        sync = gcmd.get_int('SYNC', 1)
        sname = self.name.split()[-1]
        self.wait_background()
        endstop = self._lookup_endstop(gcmd.get('ENDSTOP', None))
        if endstop is None:
            raise gcmd.error("The endstop of '%s' can not be used by"
                             " HOME_EXTRUDER" % (sname,))
        pextruder = self.extruder_stepper.extruder
        if pextruder is not None:
            if not sync:
                raise gcmd.error(
                    "SYNC=0 homing needs an unsynced stepper ('%s' moves"
                    " with extruder '%s')" % (sname, pextruder.get_name()))
            self._home_motion_queue(pextruder, distance, speed, accel,
                                    endstop, triggered, check_trigger)
        else:
            if self.axis_gcode_id is not None:
                raise gcmd.error("Must unregister from gcode axis first")
            movepos = self.commanded_pos + distance
            self._check_move_range(gcmd, movepos)
            if not sync:
                self.start_background_homing(endstop, movepos, speed, accel,
                                             True, triggered, check_trigger)
                gcmd.respond_info("%s '%s' homing to endstop '%s' in the"
                                  " background" % (self.get_kind(), sname,
                                                   endstop.name))
                return
            self.do_homing_move(movepos, speed, accel, True, triggered,
                                check_trigger, endstop)
        state = "triggered"
        if not self.last_home_triggered:
            state = "not triggered"
        gcmd.respond_info("%s '%s' homing: endstop '%s' %s after %.3fmm"
                          % (self.get_kind(), sname, endstop.name, state,
                             self.last_home_distance))
    cmd_MANUAL_STEPPER_help = "Command a manually configured stepper"
    def cmd_MANUAL_STEPPER(self, gcmd):
        synced = self.synced_extruder()
        if synced and set(gcmd.get_command_parameters()) - {'STEPPER',
                                                            'ENABLE'}:
            raise gcmd.error(
                "Stepper is synced to '%s'; run SYNC_EXTRUDER_MOTION "
                "EXTRUDER=%s MOTION_QUEUE= first"
                % (synced, self.name.split()[-1]))
        # Commands for the stepper wait for its background homing move
        self.wait_background()
        if gcmd.get('GCODE_AXIS', None) is not None:
            return self.command_with_gcode_axis(gcmd)
        if self.axis_gcode_id is not None:
            raise gcmd.error("Must unregister from gcode axis first")
        enable = gcmd.get_int('ENABLE', None)
        if enable is not None:
            self.do_enable(enable)
        setpos = gcmd.get_float('SET_POSITION', None)
        if setpos is not None:
            self.do_set_position(setpos)
        speed = gcmd.get_float('SPEED', self.velocity, above=0.)
        accel = gcmd.get_float('ACCEL', self.accel, minval=0.)
        homing_move = gcmd.get('STOP_ON_ENDSTOP', None)
        if homing_move is not None:
            is_probe, triggered, check_trigger = parse_stop_on_endstop(
                self.printer, gcmd, "MANUAL_STEPPER", homing_move)
            movepos = gcmd.get_float('MOVE')
            self._check_move_range(gcmd, movepos)
            endstop = self._lookup_endstop(gcmd.get('ENDSTOP', None))
            if not gcmd.get_int('SYNC', 1):
                if endstop is None:
                    raise gcmd.error("SYNC=0 homing is not possible with"
                                     " this endstop")
                self.start_background_homing(endstop, movepos, speed, accel,
                                             is_probe, triggered,
                                             check_trigger)
                return
            self.do_homing_move(movepos, speed, accel, is_probe, triggered,
                                check_trigger, endstop)
        elif gcmd.get_float('MOVE', None) is not None:
            movepos = gcmd.get_float('MOVE')
            self._check_move_range(gcmd, movepos)
            sync = gcmd.get_int('SYNC', 1)
            self.do_move(movepos, speed, accel, sync)
        elif gcmd.get_int('SYNC', 0):
            self.sync_print_time()
    # Register as a gcode axis
    def command_with_gcode_axis(self, gcmd):
        gcode_move = self.printer.lookup_object("gcode_move")
        toolhead = self.printer.lookup_object('toolhead')
        gcode_axis = gcmd.get('GCODE_AXIS').upper()
        instant_corner_v = gcmd.get_float('INSTANTANEOUS_CORNER_VELOCITY', 1.,
                                          minval=0.)
        limit_velocity = gcmd.get_float('LIMIT_VELOCITY', 999999.9, above=0.)
        limit_accel = gcmd.get_float('LIMIT_ACCEL', 999999.9, above=0.)
        if self.axis_gcode_id is not None:
            if gcode_axis:
                raise gcmd.error("Must unregister axis first")
            # Unregister
            toolhead.remove_extra_axis(self)
            self.axis_gcode_id = None
            return
        if (len(gcode_axis) != 1 or not gcode_axis.isupper()
            or gcode_axis in "XYZEFN"):
            if not gcode_axis:
                # Request to unregister already unregistered axis
                return
            raise gcmd.error("Not a valid GCODE_AXIS")
        for ea in toolhead.get_extra_axes():
            if ea is not None and ea.get_axis_gcode_id() == gcode_axis:
                raise gcmd.error("Axis '%s' already registered" % (gcode_axis,))
        self.axis_gcode_id = gcode_axis
        self.instant_corner_v = instant_corner_v
        self.gaxis_limit_velocity = limit_velocity
        self.gaxis_limit_accel = limit_accel
        toolhead.add_extra_axis(self, self.commanded_pos)
    def process_move(self, print_time, move, ea_index):
        axis_r = move.axes_r[ea_index]
        start_pos = move.start_pos[ea_index]
        accel = move.accel * axis_r
        start_v = move.start_v * axis_r
        cruise_v = move.cruise_v * axis_r
        self.trapq_append(self.trapq, print_time,
                          move.accel_t, move.cruise_t, move.decel_t,
                          start_pos, 0., 0.,
                          1., 0., 0.,
                          start_v, cruise_v, accel)
        self.commanded_pos = move.end_pos[ea_index]
    def check_move(self, move, ea_index):
        # Check move is in bounds
        movepos = move.end_pos[ea_index]
        if ((self.pos_min is not None and movepos < self.pos_min)
            or (self.pos_max is not None and movepos > self.pos_max)):
            raise move.move_error()
        # Check if need to limit maximum velocity and acceleration
        axis_ratio = move.move_d / abs(move.axes_d[ea_index])
        limit_velocity = self.gaxis_limit_velocity * axis_ratio
        limit_accel = self.gaxis_limit_accel * axis_ratio
        if not move.is_kinematic_move and self.accel:
            limit_accel = min(limit_accel, self.accel * axis_ratio)
        move.limit_speed(limit_velocity, limit_accel)
    def calc_junction(self, prev_move, move, ea_index):
        diff_r = move.axes_r[ea_index] - prev_move.axes_r[ea_index]
        if diff_r:
            return (self.instant_corner_v / abs(diff_r))**2
        return move.max_cruise_v2
    def get_axis_gcode_id(self):
        return self.axis_gcode_id
    def get_trapq(self):
        return self.trapq

def load_config_prefix(config):
    return ManualStepper(config)
