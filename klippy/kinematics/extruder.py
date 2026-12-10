# Code for handling printer nozzle extruders
#
# Copyright (C) 2016-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import copy, math, logging
import stepper, chelper
from extras.aux_motion import calc_move_time

######################################################################
# Pressure advance models
######################################################################

# The linear model is the classic pressure advance. The non-linear
# models (from Dmitry Butyugin's Klipper fork) add an offset that rises
# quickly at low extrusion velocities and levels off above
# linearization_velocity:
#   advance(v) = linear_advance * v + nonlinear_offset * V * f(v / V)
# with V = linearization_velocity and f(x) = tanh(x), x / (1 + x) or
# log(1 + x). At low velocities the advance is about
# (linear_advance + nonlinear_offset) * v. They need the smoothed
# extruder model (see PrinterExtruder).
class PALinearModel:
    name = 'linear'
    def __init__(self, config=None):
        self.pressure_advance = 0.
        if config is not None:
            self.pressure_advance = config.getfloat(
                    'pressure_advance', 0., minval=0.)
    def update(self, gcmd):
        self.pressure_advance = gcmd.get_float(
                'ADVANCE', self.pressure_advance, minval=0.)
    def enabled(self):
        return self.pressure_advance > 0.
    def get_pa_params(self):
        return (self.pressure_advance,)
    def get_status(self):
        return {'pressure_advance': self.pressure_advance}
    def get_msg(self):
        return 'pressure_advance: %.6f' % (self.pressure_advance,)
    def get_func(self):
        ffi_main, ffi_lib = chelper.get_ffi()
        return ffi_lib.pressure_advance_linear_model_func

class PANonLinearModel:
    name = None
    def __init__(self, config=None):
        self.linear_advance = self.nonlinear_offset = 0.
        self.linearization_velocity = 0.
        if config is None:
            return
        self.linear_advance = config.getfloat('linear_advance', 0., minval=0.)
        self.nonlinear_offset = config.getfloat('nonlinear_offset', 0.,
                                                minval=0.)
        if self.nonlinear_offset:
            self.linearization_velocity = config.getfloat(
                    'linearization_velocity', above=0.)
        else:
            self.linearization_velocity = config.getfloat(
                    'linearization_velocity', 0., minval=0.)
    def update(self, gcmd):
        linear_advance = gcmd.get_float('ADVANCE', self.linear_advance,
                                        minval=0.)
        nonlinear_offset = gcmd.get_float('OFFSET', self.nonlinear_offset,
                                          minval=0.)
        linearization_velocity = gcmd.get_float(
                'VELOCITY', self.linearization_velocity, minval=0.)
        if nonlinear_offset and linearization_velocity <= 0.:
            raise gcmd.error('VELOCITY must be set to a positive value '
                             'when OFFSET is non-zero')
        self.linear_advance = linear_advance
        self.nonlinear_offset = nonlinear_offset
        self.linearization_velocity = linearization_velocity
    def enabled(self):
        return self.linear_advance > 0. or self.nonlinear_offset > 0.
    def get_pa_params(self):
        # The order must match struct pressure_advance_params in
        # kin_extruder_smooth.c
        return (self.linear_advance,
                self.nonlinear_offset * self.linearization_velocity,
                self.linearization_velocity)
    def get_status(self):
        return {'pressure_advance': self.linear_advance,
                'linear_advance': self.linear_advance,
                'nonlinear_offset': self.nonlinear_offset,
                'linearization_velocity': self.linearization_velocity}
    def get_msg(self):
        return ('linear_advance: %.6f\n'
                'nonlinear_offset: %.6f\n'
                'linearization_velocity: %.6f' % (
                    self.linear_advance, self.nonlinear_offset,
                    self.linearization_velocity))
    def get_func(self):
        ffi_main, ffi_lib = chelper.get_ffi()
        return getattr(ffi_lib, 'pressure_advance_%s_model_func' % (
            self.name,))

class PATanhModel(PANonLinearModel):
    name = 'tanh'

class PAReciprModel(PANonLinearModel):
    name = 'recipr'

class PALogModel(PANonLinearModel):
    name = 'log'

PA_MODELS = {m.name: m for m in [PALinearModel, PATanhModel, PAReciprModel,
                                 PALogModel]}

# A 4-th order smoothing function that goes to 0 together with its
# derivative at the ends of the smoothing interval
PA_SMOOTHER_COEFFS = [15./8., 0., -15., 0., 30.]

######################################################################
# Extruder steppers
######################################################################

# All ExtruderStepper objects (of [extruder], [extruder_stepper] and
# [manual_stepper] sections)
def lookup_extruder_steppers(printer):
    res = []
    for name, obj in printer.lookup_objects():
        es = getattr(obj, 'extruder_stepper', None)
        if isinstance(es, ExtruderStepper) and es not in res:
            res.append(es)
    return res

# Extruder motion for a stepper.  With 'aux_stepper' set (a
# manual_stepper), the stepper is shared: it moves on its own until
# synced to an extruder, and returns to its own motion when unsynced.
# The stepper of an [extruder] is such a stepper too ('own_extruder'),
# synced to its own extruder from the start.
class ExtruderStepper:
    def __init__(self, config, mcu_stepper=None, aux_stepper=None,
                 own_extruder=False):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.own_extruder = own_extruder
        # How messages refer to the stepper
        self.kind = "Stepper"
        if aux_stepper is None or own_extruder:
            self.kind = "Extruder"
        self.pressure_advance = self.pressure_advance_smooth_time = 0.
        self.pa_model = config.getchoice('pressure_advance_model', PA_MODELS,
                                         'linear')(config)
        self.config_smooth_time = config.getfloat(
                'pressure_advance_smooth_time', 0.040, above=0., maxval=.200)
        self.time_offset = config.getfloat(
                'pressure_advance_time_offset', 0., minval=-0.2, maxval=0.2)
        # Smoothing time of the smoothed extruder model
        self.smooth_time = self.config_smooth_time
        self.connected = False
        # The extruder whose motion the stepper follows, if any
        self.extruder = None
        self.sk_smooth = None
        # Setup stepper
        if mcu_stepper is None:
            mcu_stepper = stepper.PrinterStepper(config)
        self.stepper = mcu_stepper
        self.aux_stepper = aux_stepper
        ffi_main, ffi_lib = chelper.get_ffi()
        self.sk_extruder = ffi_main.gc(ffi_lib.extruder_stepper_alloc(),
                                       ffi_lib.extruder_stepper_free)
        if aux_stepper is None:
            self.stepper.set_stepper_kinematics(self.sk_extruder)
        self.motion_queue = None
        # Register commands
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        gcode = self.printer.lookup_object('gcode')
        try:
            self._register_commands(gcode)
        except self.printer.config_error:
            # Extruders, extruder steppers and single-stepper manual
            # steppers all register these commands under their name
            raise config.error(
                "The name '%s' is used by more than one of the [extruder],"
                " [extruder_stepper] and [manual_stepper] sections. These"
                " can all be synced to an extruder, so their names must"
                " differ." % (self.name,))
    def _register_commands(self, gcode):
        if self.name == 'extruder':
            gcode.register_mux_command("SET_PRESSURE_ADVANCE", "EXTRUDER", None,
                                       self.cmd_default_SET_PRESSURE_ADVANCE,
                                       desc=self.cmd_SET_PRESSURE_ADVANCE_help)
        gcode.register_mux_command("SET_PRESSURE_ADVANCE", "EXTRUDER",
                                   self.name, self.cmd_SET_PRESSURE_ADVANCE,
                                   desc=self.cmd_SET_PRESSURE_ADVANCE_help)
        gcode.register_mux_command("SET_EXTRUDER_ROTATION_DISTANCE", "EXTRUDER",
                                   self.name, self.cmd_SET_E_ROTATION_DISTANCE,
                                   desc=self.cmd_SET_E_ROTATION_DISTANCE_help)
        gcode.register_mux_command("SYNC_EXTRUDER_MOTION", "EXTRUDER",
                                   self.name, self.cmd_SYNC_EXTRUDER_MOTION,
                                   desc=self.cmd_SYNC_EXTRUDER_MOTION_help)
        gcode.register_mux_command("SET_STEPPER_ROTATION_DISTANCE", "STEPPER",
                                   self.name, self.cmd_SET_E_ROTATION_DISTANCE,
                                   desc=self.cmd_SET_E_ROTATION_DISTANCE_help)
    def _handle_connect(self):
        self.connected = True
        if self.extruder is not None and self.extruder.smoothed:
            self._apply_smoothed(flush=True)
        elif not self.needs_smoothed_model():
            self._set_pressure_advance(self.pa_model.pressure_advance,
                                       self.config_smooth_time)
    def get_status(self, eventtime):
        sts = {'pressure_advance': self.pressure_advance,
               'smooth_time': self.pressure_advance_smooth_time,
               'motion_queue': self.motion_queue}
        if self.pa_model.name != 'linear' or self.sk_smooth is not None:
            sts.update(self.pa_model.get_status())
            sts['pressure_advance_model'] = self.pa_model.name
            sts['time_offset'] = self.time_offset
        if self.aux_stepper is not None:
            sts.update(self.aux_stepper.get_homing_status())
        return sts
    def needs_smoothed_model(self):
        return self.pa_model.name != 'linear' or bool(self.time_offset)
    def find_past_position(self, print_time):
        mcu_pos = self.stepper.get_past_mcu_position(print_time)
        return self.stepper.mcu_to_commanded_position(mcu_pos)
    # Follow the extruder from the start (for the stepper of an
    # [extruder], at config time)
    def start_synced(self, extruder):
        self.aux_stepper.note_extruder_sync(extruder.get_motor_position())
        self.extruder = extruder
        self.motion_queue = extruder.get_name()
        extruder.note_stepper_sync(self)
        if self.needs_smoothed_model():
            extruder.use_smoothed_model()
    def sync_to_extruder(self, extruder_name):
        if self.aux_stepper is not None:
            # Let a background homing move of the stepper finish first
            self.aux_stepper.wait_background()
        if (not extruder_name and self.extruder is None
                and self.motion_queue is None):
            # Already following no extruder
            return
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.flush_step_generation()
        motion_queuing = self.printer.lookup_object('motion_queuing')
        if not extruder_name:
            if self.extruder is not None:
                self.extruder.note_stepper_unsync(self)
                self.extruder = None
            if self.aux_stepper is not None:
                # Return to the stepper's own motion
                self.aux_stepper.note_extruder_unsync()
            else:
                self.stepper.set_trapq(None)
            self.motion_queue = None
            motion_queuing.check_step_generation_scan_windows()
            return
        extruder = self.printer.lookup_object(extruder_name, None)
        if extruder is None or not isinstance(extruder, PrinterExtruder):
            raise self.printer.command_error("'%s' is not a valid extruder."
                                             % (extruder_name,))
        if self.needs_smoothed_model():
            extruder.use_smoothed_model()
        if self.aux_stepper is not None:
            self.aux_stepper.note_extruder_sync(extruder.get_motor_position())
        if self.extruder is not None and self.extruder is not extruder:
            self.extruder.note_stepper_unsync(self)
        self.extruder = extruder
        self.motion_queue = extruder_name
        extruder.note_stepper_sync(self)
        motion_queuing.check_step_generation_scan_windows()
    # Callback from PrinterExtruder: follow its motion queue (on sync,
    # and when the extruder switches to the smoothed model)
    def follow_extruder(self, extruder):
        if not extruder.smoothed:
            if self.stepper.get_stepper_kinematics() is not self.sk_extruder:
                self.stepper.set_stepper_kinematics(self.sk_extruder)
            self.stepper.set_position([extruder.get_motor_position(), 0., 0.])
            self.stepper.set_trapq(extruder.get_trapq())
            return
        if self.sk_smooth is None:
            ffi_main, ffi_lib = chelper.get_ffi()
            self.sk_smooth = ffi_main.gc(
                    ffi_lib.extruder_smooth_stepper_alloc(),
                    ffi_lib.extruder_smooth_stepper_free)
        if self.stepper.get_stepper_kinematics() is not self.sk_smooth:
            self.stepper.set_stepper_kinematics(self.sk_smooth)
        self.stepper.set_position(extruder.e_shares)
        self.stepper.set_trapq(extruder.get_trapq())
        if self.connected:
            self._apply_smoothed()
    # Callback from PrinterExtruder when its motor position is redefined
    # (the caller must flush step generation first)
    def set_extruder_position(self, extruder):
        if extruder.smoothed:
            self.stepper.set_position(extruder.e_shares)
        else:
            self.stepper.set_position([extruder.get_motor_position(),
                                       0., 0.])
    # Smoothed extruder model (see PrinterExtruder)
    def _get_axis_smoother(self, axis):
        if axis != 'z':
            smoother = self.extruder.get_shaper_smoother(axis)
            if smoother is not None:
                return smoother
        if self.pa_model.enabled():
            return (PA_SMOOTHER_COEFFS, self.smooth_time, 0.)
        return ([1.], 0., 0.)
    def _apply_smoothed(self, flush=False):
        # Changing the smoothing needs a full kinematic flush
        toolhead = self.printer.lookup_object('toolhead')
        motion_queuing = self.printer.lookup_object('motion_queuing')
        if flush:
            toolhead.flush_step_generation()
        ffi_main, ffi_lib = chelper.get_ffi()
        for axis in 'xyz':
            C, t_sm, t_offs = self._get_axis_smoother(axis)
            if ffi_lib.extruder_smooth_set_smoothing_params(
                    self.sk_smooth, axis.encode(), len(C), C, t_sm,
                    t_offs) != 0:
                raise self.printer.command_error(
                    "Unable to configure the %s smoothing of extruder '%s'"
                    % (axis, self.name))
        self._queue_smoothed_pa()
        motion_queuing.check_step_generation_scan_windows()
        self.pressure_advance = self.pa_model.get_pa_params()[0]
        self.pressure_advance_smooth_time = self.smooth_time
    def _queue_smoothed_pa(self):
        toolhead = self.printer.lookup_object('toolhead')
        ffi_main, ffi_lib = chelper.get_ffi()
        espa = ffi_lib.extruder_smooth_set_pressure_advance
        sk = self.sk_smooth
        pa_params = self.pa_model.get_pa_params()
        func = self.pa_model.get_func()
        time_offset = self.time_offset
        toolhead.register_lookahead_callback(
                lambda print_time: espa(sk, print_time, len(pa_params),
                                        pa_params, func, time_offset))
    def update_smoothing(self):
        # Called (after a flush) when the input shaper changes
        if self.connected and self.sk_smooth is not None:
            self._apply_smoothed()
    def _set_pressure_advance(self, pressure_advance, smooth_time):
        old_smooth_time = self.pressure_advance_smooth_time
        if not self.pressure_advance:
            old_smooth_time = 0.
        new_smooth_time = smooth_time
        if not pressure_advance:
            new_smooth_time = 0.
        toolhead = self.printer.lookup_object("toolhead")
        ffi_main, ffi_lib = chelper.get_ffi()
        espa = ffi_lib.extruder_set_pressure_advance
        if new_smooth_time != old_smooth_time:
            # Need full kinematic flush to change the smooth time
            toolhead.flush_step_generation()
            espa(self.sk_extruder, 0., pressure_advance, new_smooth_time)
            motion_queuing = self.printer.lookup_object('motion_queuing')
            motion_queuing.check_step_generation_scan_windows()
        else:
            toolhead.register_lookahead_callback(
                lambda print_time: espa(self.sk_extruder, print_time,
                                        pressure_advance, new_smooth_time))
        self.pressure_advance = pressure_advance
        self.pressure_advance_smooth_time = smooth_time
    cmd_SET_PRESSURE_ADVANCE_help = "Set pressure advance parameters"
    def cmd_default_SET_PRESSURE_ADVANCE(self, gcmd):
        extruder = self.printer.lookup_object('toolhead').get_extruder()
        if extruder.extruder_stepper is None:
            raise gcmd.error("Active extruder does not have a stepper")
        strapq = extruder.extruder_stepper.stepper.get_trapq()
        if strapq is not extruder.get_trapq():
            raise gcmd.error("Unable to infer active extruder stepper")
        extruder.extruder_stepper.cmd_SET_PRESSURE_ADVANCE(gcmd)
    def cmd_SET_PRESSURE_ADVANCE(self, gcmd):
        model_name = gcmd.get('MODEL', self.pa_model.name).lower()
        if model_name not in PA_MODELS:
            raise gcmd.error("Invalid MODEL='%s' (choose from %s)"
                             % (model_name, ', '.join(PA_MODELS)))
        time_offset = gcmd.get_float('TIME_OFFSET', self.time_offset,
                                     minval=-0.2, maxval=0.2)
        smoothed = self.extruder is not None and self.extruder.smoothed
        if not smoothed and model_name == 'linear' and not time_offset:
            # Classic pressure advance
            pressure_advance = gcmd.get_float(
                    'ADVANCE', self.pressure_advance, minval=0.)
            smooth_time = gcmd.get_float('SMOOTH_TIME',
                                         self.pressure_advance_smooth_time,
                                         minval=0., maxval=.200)
            self._set_pressure_advance(pressure_advance, smooth_time)
            self.pa_model = PALinearModel()
            self.pa_model.pressure_advance = pressure_advance
            self.smooth_time = smooth_time
            self.time_offset = 0.
            msg = ("pressure_advance: %.6f\n"
                   "pressure_advance_smooth_time: %.6f"
                   % (pressure_advance, smooth_time))
            self.printer.set_rollover_info(self.name,
                                           "%s: %s" % (self.name, msg))
            gcmd.respond_info(msg, log=False)
            return
        pa_model = self.pa_model
        if model_name != pa_model.name:
            # Start the new model from the current parameters
            old_model = pa_model
            pa_model = PA_MODELS[model_name]()
            if old_model.name == 'linear':
                pa_model.linear_advance = old_model.pressure_advance
            elif model_name == 'linear':
                pa_model.pressure_advance = old_model.linear_advance
            else:
                pa_model.linear_advance = old_model.linear_advance
                pa_model.nonlinear_offset = old_model.nonlinear_offset
                pa_model.linearization_velocity = (
                    old_model.linearization_velocity)
        else:
            pa_model = copy.copy(pa_model)
        pa_model.update(gcmd)
        smooth_time = gcmd.get_float('SMOOTH_TIME', self.smooth_time,
                                     minval=0., maxval=.200)
        if self.extruder is not None and not self.extruder.smoothed:
            self.extruder.use_smoothed_model()
        flush = (smooth_time != self.smooth_time
                 or time_offset != self.time_offset
                 or pa_model.enabled() != self.pa_model.enabled())
        self.pa_model = pa_model
        self.smooth_time = smooth_time
        self.time_offset = time_offset
        if self.extruder is not None and self.connected:
            if flush:
                self._apply_smoothed(flush=True)
            else:
                self._queue_smoothed_pa()
                self.pressure_advance = pa_model.get_pa_params()[0]
        msg = ("pressure_advance_model: %s\n%s\n"
               "pressure_advance_smooth_time: %.6f\n"
               "pressure_advance_time_offset: %.6f"
               % (pa_model.name, pa_model.get_msg(), smooth_time,
                  time_offset))
        self.printer.set_rollover_info(self.name, "%s: %s" % (self.name, msg))
        gcmd.respond_info(msg, log=False)
    cmd_SET_E_ROTATION_DISTANCE_help = "Set extruder rotation distance"
    def cmd_SET_E_ROTATION_DISTANCE(self, gcmd):
        rotation_dist = gcmd.get_float('DISTANCE', None)
        if rotation_dist is not None:
            if not rotation_dist:
                raise gcmd.error("Rotation distance can not be zero")
            invert_dir, orig_invert_dir = self.stepper.get_dir_inverted()
            next_invert_dir = orig_invert_dir
            if rotation_dist < 0.:
                next_invert_dir = not orig_invert_dir
                rotation_dist = -rotation_dist
            def apply_change(rd=rotation_dist, inv=next_invert_dir):
                self.stepper.set_rotation_distance(rd)
                self.stepper.set_dir_inverted(inv)
            aux = self.aux_stepper
            if aux is not None and aux.defer_while_homing(apply_change):
                # Keep one rotation distance for the whole homing move
                if next_invert_dir != orig_invert_dir:
                    rotation_dist = -rotation_dist
                gcmd.respond_info(
                    "%s '%s' rotation distance will be set to %0.6f"
                    " when its background homing move ends"
                    % (self.kind, self.name, rotation_dist))
                return
            toolhead = self.printer.lookup_object('toolhead')
            toolhead.flush_step_generation()
            apply_change()
        else:
            rotation_dist, spr = self.stepper.get_rotation_distance()
        invert_dir, orig_invert_dir = self.stepper.get_dir_inverted()
        if invert_dir != orig_invert_dir:
            rotation_dist = -rotation_dist
        gcmd.respond_info("%s '%s' rotation distance set to %0.6f"
                          % (self.kind, self.name, rotation_dist))
    cmd_SYNC_EXTRUDER_MOTION_help = "Set extruder stepper motion queue"
    def cmd_SYNC_EXTRUDER_MOTION(self, gcmd):
        ename = gcmd.get('MOTION_QUEUE')
        self.sync_to_extruder(ename)
        gcmd.respond_info("Extruder '%s' now syncing with '%s'"
                          % (self.name, ename))

# Extrusion multiplier as a function of the volumetric flow (mm^3/s)
# that a printing move asks for, from "flow:multiplier" points
class FlowMultipliers:
    def __init__(self, text):
        self.points = []
        for item in text.replace('\n', ',').split(','):
            item = item.strip()
            if not item:
                continue
            parts = item.split(':')
            if len(parts) != 2:
                raise ValueError("'%s' is not a flow:multiplier pair"
                                 % (item,))
            flow, mult = float(parts[0]), float(parts[1])
            if flow < 0. or not .1 <= mult <= 10.:
                raise ValueError("'%s': the flow must not be negative and"
                                 " the multiplier must be from 0.1 to 10"
                                 % (item,))
            self.points.append((flow, mult))
        self.points.sort()
        for (f1, m1), (f2, m2) in zip(self.points, self.points[1:]):
            if f1 == f2:
                raise ValueError("flow %g is given twice" % (f1,))
    def __bool__(self):
        return bool(self.points)
    def get_text(self):
        return ", ".join(["%g:%g" % p for p in self.points])
    def lookup(self, flow):
        points = self.points
        if flow <= points[0][0]:
            return points[0][1]
        for (f1, m1), (f2, m2) in zip(points, points[1:]):
            if flow <= f2:
                return m1 + (m2 - m1) * (flow - f1) / (f2 - f1)
        return points[-1][1]

# Motion owner (see aux_motion.MotionOwner) for homing an extruder's
# motion queue: the extruder's stepper and every stepper synced to it
# move together and stop together.  The G-Code E position does not
# change; the motors end up ahead of (or behind) it by the distance
# moved, as with the flow multipliers.
class ExtruderQueueMotion:
    def __init__(self, extruder, ref_stepper, accel):
        self.printer = extruder.printer
        self.toolhead = self.printer.lookup_object('toolhead')
        self.motion_queuing = self.printer.lookup_object('motion_queuing')
        self.extruder = extruder
        self.steppers = [es.stepper for es in extruder.synced_steppers]
        self.ref_name = ref_stepper.get_name()
        self.accel = accel
    def flush_step_generation(self):
        self.toolhead.flush_step_generation()
    def get_position(self):
        return [self.extruder.get_motor_position(), 0., 0., 0.]
    def set_position(self, newpos, homing_axes=""):
        self.toolhead.flush_step_generation()
        self.extruder.set_motor_position(newpos[0])
    def get_last_move_time(self):
        return self.toolhead.get_last_move_time()
    def dwell(self, delay):
        self.toolhead.dwell(delay)
    def drip_move(self, newpos, speed, drip_completion):
        # Start after the step generation window of earlier extrusion
        self.toolhead.dwell(self.motion_queuing.get_kin_flush_delay())
        start_time = self.toolhead.get_last_move_time()
        end_time = self.extruder.queue_manual_move(start_time, newpos[0],
                                                   speed, self.accel)
        self.motion_queuing.drip_update_time(start_time, end_time,
                                             drip_completion)
        # Drop the part of the move after the stop
        self.motion_queuing.wipe_trapq(self.extruder.get_trapq())
    def get_kinematics(self):
        return self
    def get_steppers(self):
        return list(self.steppers)
    def calc_position(self, stepper_positions):
        return [stepper_positions[self.ref_name], 0., 0.]

# Tracking for hotend heater, extrusion motion queue, and extruder stepper
class PrinterExtruder:
    def __init__(self, config, extruder_num):
        self.printer = config.get_printer()
        self.name = config.get_name()
        self.last_position = 0.
        # Motion model of the extruder trapq: the classic model queues the
        # extruder position in x; the smoothed model (for input shaper
        # sync and non-linear pressure advance) queues the extrusion split
        # into shares following the X, Y, and Z motion
        self.smoothed = False
        self.e_shares = None
        self.moves_queued = False
        self.synced_steppers = []
        self.shaper_smoothers = {}
        # Setup hotend heater
        pheaters = self.printer.load_object(config, 'heaters')
        gcode_id = 'T%d' % (extruder_num,)
        self.heater = pheaters.setup_heater(config, gcode_id)
        # Setup kinematic checks
        self.nozzle_diameter = config.getfloat('nozzle_diameter', above=0.)
        filament_diameter = config.getfloat(
            'filament_diameter', minval=self.nozzle_diameter)
        self.filament_area = math.pi * (filament_diameter * .5)**2
        def_max_cross_section = 4. * self.nozzle_diameter**2
        def_max_extrude_ratio = def_max_cross_section / self.filament_area
        max_cross_section = config.getfloat(
            'max_extrude_cross_section', def_max_cross_section, above=0.)
        self.max_extrude_ratio = max_cross_section / self.filament_area
        logging.info("Extruder max_extrude_ratio=%.6f", self.max_extrude_ratio)
        toolhead = self.printer.lookup_object('toolhead')
        max_velocity, max_accel = toolhead.get_max_velocity()
        self.max_e_velocity = config.getfloat(
            'max_extrude_only_velocity', max_velocity * def_max_extrude_ratio
            , above=0.)
        self.max_e_accel = config.getfloat(
            'max_extrude_only_accel', max_accel * def_max_extrude_ratio
            , above=0.)
        self.max_e_dist = config.getfloat(
            'max_extrude_only_distance', 50., minval=0.)
        self.instant_corner_v = config.getfloat(
            'instantaneous_corner_velocity', 1., minval=0.)
        # Flow dependent extrusion multiplier (the extruder motor then
        # runs ahead of or behind the G-Code position by motor_offset)
        try:
            self.flow_multipliers = FlowMultipliers(
                config.get('flow_multipliers', ''))
        except ValueError as e:
            raise config.error("Option 'flow_multipliers' in section '%s':"
                               " %s" % (self.name, str(e)))
        self.flow_multiplier = 1.
        self.motor_offset = 0.
        # Setup extruder trapq (trapezoidal motion queue)
        self.motion_queuing = self.printer.load_object(config, 'motion_queuing')
        self.trapq = self.motion_queuing.allocate_trapq()
        self.trapq_append = self.motion_queuing.lookup_trapq_append()
        # Setup extruder stepper
        # Setup extruder stepper (a manual stepper synced to this extruder,
        # so that it can also be moved and homed on its own)
        self.extruder_stepper = None
        if (config.get('step_pin', None) is not None
            or config.get('dir_pin', None) is not None
            or config.get('rotation_distance', None) is not None):
            from extras import manual_stepper
            mstepper = manual_stepper.ManualStepper(config, own_extruder=True)
            self.extruder_stepper = mstepper.extruder_stepper
            self.extruder_stepper.start_synced(self)
        # Register commands
        gcode = self.printer.lookup_object('gcode')
        if self.name == 'extruder':
            toolhead.set_extruder(self, 0.)
            gcode.register_command("M104", self.cmd_M104)
            gcode.register_command("M109", self.cmd_M109)
        gcode.register_mux_command("ACTIVATE_EXTRUDER", "EXTRUDER",
                                   self.name, self.cmd_ACTIVATE_EXTRUDER,
                                   desc=self.cmd_ACTIVATE_EXTRUDER_help)
        gcode.register_mux_command("SET_FLOW_MULTIPLIERS", "EXTRUDER",
                                   self.name, self.cmd_SET_FLOW_MULTIPLIERS,
                                   desc=self.cmd_SET_FLOW_MULTIPLIERS_help)
        if self.name == 'extruder':
            gcode.register_mux_command("SET_FLOW_MULTIPLIERS", "EXTRUDER",
                                       None,
                                       self.cmd_default_SET_FLOW_MULTIPLIERS)
    # Position of the extruder motion queue: the G-Code position plus the
    # effect of the flow multipliers and of homing moves
    def get_motor_position(self):
        return self.last_position + self.motor_offset
    # Redefine the motor position without changing the G-Code position
    # (the caller must flush step generation first)
    def set_motor_position(self, pos):
        self.motor_offset = pos - self.last_position
        if self.smoothed:
            self.e_shares[2] = pos - self.e_shares[0] - self.e_shares[1]
            coord = self.e_shares
        else:
            coord = [pos, 0., 0.]
        toolhead = self.printer.lookup_object('toolhead')
        ffi_main, ffi_lib = chelper.get_ffi()
        ffi_lib.trapq_set_position(self.trapq, toolhead.get_last_move_time(),
                                   coord[0], coord[1], coord[2])
        for es in self.synced_steppers:
            es.set_extruder_position(self)
    # Queue a move of the motion queue that is not a G-Code move (for
    # homing); returns the end time.  The caller must flush the toolhead
    # lookahead first and set the new position afterwards.
    def queue_manual_move(self, print_time, end_pos, speed, accel):
        self.moves_queued = True
        start_pos = self.get_motor_position()
        axis_r, accel_t, cruise_t, cruise_v = calc_move_time(
            end_pos - start_pos, speed, accel)
        with self.motion_queuing.motion_lock():
            if self.smoothed:
                # Extrude-only share (no pressure advance)
                pos = self.e_shares
                self.trapq_append(self.trapq, print_time,
                                  accel_t, cruise_t, accel_t,
                                  pos[0], pos[1], pos[2], 0., 0., axis_r,
                                  0., cruise_v, accel)
            else:
                # Signed velocity in x, pressure advance flag (y) off
                self.trapq_append(self.trapq, print_time,
                                  accel_t, cruise_t, accel_t,
                                  start_pos, 0., 0., 1., 0., 0.,
                                  0., cruise_v * axis_r, accel * axis_r)
        return print_time + accel_t + cruise_t + accel_t
    # Steppers following this extruder
    def note_stepper_sync(self, extruder_stepper):
        if extruder_stepper not in self.synced_steppers:
            self.synced_steppers.append(extruder_stepper)
        extruder_stepper.follow_extruder(self)
    def note_stepper_unsync(self, extruder_stepper):
        if extruder_stepper in self.synced_steppers:
            self.synced_steppers.remove(extruder_stepper)
    def use_smoothed_model(self):
        if self.smoothed:
            return
        if self.moves_queued:
            # Drop the queued moves of the classic layout
            toolhead = self.printer.lookup_object('toolhead')
            toolhead.flush_step_generation()
            self.motion_queuing.wipe_trapq(self.trapq)
        logging.info("Extruder '%s' uses the smoothed extruder model",
                     self.name)
        self.smoothed = True
        self.e_shares = [0., 0., self.get_motor_position()]
        for es in self.synced_steppers:
            es.follow_extruder(self)
        if self.moves_queued:
            self.motion_queuing.check_step_generation_scan_windows()
    # Extruder smoothers for the input shaper of the X and Y axes, as
    # {axis: (coeffs, smooth_time, time_offset)} (the caller must flush
    # step generation first)
    def set_shaper_smoothers(self, smoothers):
        self.use_smoothed_model()
        if smoothers == self.shaper_smoothers:
            return
        self.shaper_smoothers = dict(smoothers)
        for es in self.synced_steppers:
            es.update_smoothing()
    def get_shaper_smoother(self, axis):
        return self.shaper_smoothers.get(axis)
    def get_status(self, eventtime):
        sts = self.heater.get_status(eventtime)
        sts['can_extrude'] = self.heater.can_extrude
        if self.flow_multipliers:
            sts['flow_multiplier'] = self.flow_multiplier
        if self.extruder_stepper is not None:
            sts.update(self.extruder_stepper.get_status(eventtime))
        return sts
    def get_name(self):
        return self.name
    def get_heater(self):
        return self.heater
    def get_trapq(self):
        return self.trapq
    def get_axis_gcode_id(self):
        return 'E'
    def stats(self, eventtime):
        return self.heater.stats(eventtime)
    def check_move(self, move, ea_index):
        if not self.heater.can_extrude:
            raise self.printer.command_error(
                "Extrude below minimum temp\n"
                "See the 'min_extrude_temp' config option for details")
        axis_r = move.axes_r[ea_index]
        axis_d = move.axes_d[ea_index]
        if (not move.axes_d[0] and not move.axes_d[1]) or axis_r < 0.:
            # Extrude only move (or retraction move) - limit accel and velocity
            if abs(axis_d) > self.max_e_dist:
                raise self.printer.command_error(
                    "Extrude only move too long (%.3fmm vs %.3fmm)\n"
                    "See the 'max_extrude_only_distance' config"
                    " option for details" % (axis_d, self.max_e_dist))
            inv_extrude_r = 1. / abs(axis_r)
            move.limit_speed(self.max_e_velocity * inv_extrude_r,
                             self.max_e_accel * inv_extrude_r)
        elif axis_r > self.max_extrude_ratio:
            if axis_d <= self.nozzle_diameter * self.max_extrude_ratio:
                # Permit extrusion if amount extruded is tiny
                return
            area = axis_r * self.filament_area
            logging.debug("Overextrude: %s vs %s (area=%.3f dist=%.3f)",
                          axis_r, self.max_extrude_ratio, area, move.move_d)
            raise self.printer.command_error(
                "Move exceeds maximum extrusion (%.3fmm^2 vs %.3fmm^2)\n"
                "See the 'max_extrude_cross_section' config option for details"
                % (area, self.max_extrude_ratio * self.filament_area))
    def calc_junction(self, prev_move, move, ea_index):
        diff_r = move.axes_r[ea_index] - prev_move.axes_r[ea_index]
        if diff_r:
            return (self.instant_corner_v / abs(diff_r))**2
        return move.max_cruise_v2
    def _calc_flow_multiplier(self, move, ea_index):
        # Printing moves get the multiplier for the average volumetric
        # flow they ask for; extrude-only moves (such as retractions and
        # their unretractions) keep their length, so that they cancel out
        axis_d = move.axes_d[ea_index]
        if (not self.flow_multipliers or axis_d <= 0.
                or not move.is_kinematic_move):
            return 1.
        move_t = move.accel_t + move.cruise_t + move.decel_t
        flow = axis_d * self.filament_area / move_t
        self.flow_multiplier = mult = self.flow_multipliers.lookup(flow)
        self.motor_offset += axis_d * (mult - 1.)
        return mult
    def process_move(self, print_time, move, ea_index):
        self.moves_queued = True
        start_pos = self.get_motor_position()
        mult = self._calc_flow_multiplier(move, ea_index)
        if self.smoothed:
            self._process_smoothed_move(print_time, move, ea_index, mult)
            return
        axis_r = move.axes_r[ea_index] * mult
        accel = move.accel * axis_r
        start_v = move.start_v * axis_r
        cruise_v = move.cruise_v * axis_r
        can_pressure_advance = False
        if axis_r > 0. and (move.axes_d[0] or move.axes_d[1]):
            can_pressure_advance = True
        # Queue movement (x is extruder movement, y is pressure advance flag)
        self.trapq_append(self.trapq, print_time,
                          move.accel_t, move.cruise_t, move.decel_t,
                          start_pos, 0., 0.,
                          1., can_pressure_advance, 0.,
                          start_v, cruise_v, accel)
        self.last_position = move.end_pos[ea_index]
    def _process_smoothed_move(self, print_time, move, ea_index, mult=1.):
        axis_r = move.axes_r[ea_index] * mult
        abs_axis_r = abs(axis_r)
        accel = move.accel * abs_axis_r
        start_v = move.start_v * abs_axis_r
        cruise_v = move.cruise_v * abs_axis_r
        if move.is_kinematic_move:
            # Extrusion shares following the X, Y, and Z motion
            extr_r = [math.copysign(r * r, axis_r) for r in move.axes_r[:3]]
        else:
            # Extrude-only move, does not get pressure advance
            extr_r = [0., 0., axis_r]
        pos = self.e_shares
        self.trapq_append(self.trapq, print_time,
                          move.accel_t, move.cruise_t, move.decel_t,
                          pos[0], pos[1], pos[2],
                          extr_r[0], extr_r[1], extr_r[2],
                          start_v, cruise_v, accel)
        extr_d = abs(move.axes_d[ea_index]) * mult
        for i in range(3):
            pos[i] += extr_d * extr_r[i]
        self.last_position = move.end_pos[ea_index]
    def find_past_position(self, print_time):
        if self.extruder_stepper is None:
            return 0.
        return self.extruder_stepper.find_past_position(print_time)
    def cmd_M104(self, gcmd, wait=False):
        # Set Extruder Temperature
        temp = gcmd.get_float('S', 0.)
        index = gcmd.get_int('T', None, minval=0)
        if index is not None:
            section = 'extruder'
            if index:
                section = 'extruder%d' % (index,)
            extruder = self.printer.lookup_object(section, None)
            if extruder is None:
                if temp <= 0.:
                    return
                raise gcmd.error("Extruder not configured")
        else:
            extruder = self.printer.lookup_object('toolhead').get_extruder()
        pheaters = self.printer.lookup_object('heaters')
        pheaters.set_temperature(extruder.get_heater(), temp, wait)
    def cmd_M109(self, gcmd):
        # Set Extruder Temperature and Wait
        self.cmd_M104(gcmd, wait=True)
    cmd_ACTIVATE_EXTRUDER_help = "Change the active extruder"
    def cmd_default_SET_FLOW_MULTIPLIERS(self, gcmd):
        extruder = self.printer.lookup_object('toolhead').get_extruder()
        if not isinstance(extruder, PrinterExtruder):
            raise gcmd.error("Active extruder does not have a stepper")
        extruder.cmd_SET_FLOW_MULTIPLIERS(gcmd)
    cmd_SET_FLOW_MULTIPLIERS_help = (
        "Set the flow dependent extrusion multipliers of an extruder")
    def cmd_SET_FLOW_MULTIPLIERS(self, gcmd):
        text = gcmd.get('MULTIPLIERS', None)
        if text is not None:
            try:
                multipliers = FlowMultipliers(text)
            except ValueError as e:
                raise gcmd.error(str(e))
            # Moves already processed keep their multiplier
            self.flow_multipliers = multipliers
            self.flow_multiplier = 1.
        if not self.flow_multipliers:
            gcmd.respond_info("%s: no flow multipliers" % (self.name,))
            return
        gcmd.respond_info("%s: flow multipliers (mm^3/s:multiplier) %s"
                          % (self.name, self.flow_multipliers.get_text()))
    def cmd_ACTIVATE_EXTRUDER(self, gcmd):
        toolhead = self.printer.lookup_object('toolhead')
        if toolhead.get_extruder() is self:
            gcmd.respond_info("Extruder %s already active" % (self.name,))
            return
        gcmd.respond_info("Activating extruder %s" % (self.name,))
        toolhead.flush_step_generation()
        toolhead.set_extruder(self, self.last_position)
        self.printer.send_event("extruder:activate_extruder")

# Dummy extruder class used when a printer has no extruder at all
class DummyExtruder:
    def __init__(self, printer):
        self.printer = printer
    def check_move(self, move, ea_index):
        raise move.move_error("Extrude when no extruder present")
    def find_past_position(self, print_time):
        return 0.
    def calc_junction(self, prev_move, move, ea_index):
        return move.max_cruise_v2
    def get_name(self):
        return ""
    def get_heater(self):
        raise self.printer.command_error("Extruder not configured")
    def get_trapq(self):
        return None
    def get_axis_gcode_id(self):
        return 'E'

def add_printer_objects(config):
    printer = config.get_printer()
    for i in range(99):
        section = 'extruder'
        if i:
            section = 'extruder%d' % (i,)
        if not config.has_section(section):
            break
        pe = PrinterExtruder(config.getsection(section), i)
        printer.add_object(section, pe)
