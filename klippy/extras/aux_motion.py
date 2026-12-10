# Motion support for steppers that move outside the main toolhead
#
# Copyright (C) 2019-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math, logging
from . import homing

# A background homing move is queued (in pieces) this far ahead of the
# micro-controller (its steps are generated about 0.5s ahead, as for the
# rest of the motion), and checks for its end at this interval
BG_HOMING_AHEAD_TIME = 1.500
BG_HOMING_CHECK_TIME = 0.100
# If the steps reached the end of the queued part (the host was blocked
# for too long), the move is ended rather than continued late
BG_HOMING_MIN_LEAD = 0.050

# Calculate a symmetric trapezoid move: returns (axis_r, accel_t,
# cruise_t, cruise_v) for a move of 'dist' (may be negative).
def calc_move_time(dist, speed, accel):
    axis_r = 1.
    if dist < 0.:
        axis_r = -1.
        dist = -dist
    if not accel or not dist:
        return axis_r, 0., dist / speed, speed
    max_cruise_v2 = dist * accel
    if max_cruise_v2 < speed**2:
        speed = math.sqrt(max_cruise_v2)
    accel_t = speed / accel
    accel_decel_d = accel_t * speed
    cruise_t = (dist - accel_decel_d) / speed
    return axis_r, accel_t, cruise_t, speed


######################################################################
# Private trapq
######################################################################

# A trapq that is not the toolhead's, for steppers that move on their
# own.  Moves are single-axis trapezoids along the trapq's X axis.
class PrivateMotionQueue:
    def __init__(self, printer):
        self.motion_queuing = printer.lookup_object('motion_queuing')
        self.trapq = self.motion_queuing.allocate_trapq()
        self.trapq_append = self.motion_queuing.lookup_trapq_append()
    def get_trapq(self):
        return self.trapq
    # Queue a move; returns (end print time, move duration)
    def append_move(self, print_time, start_pos, end_pos, speed, accel):
        axis_r, accel_t, cruise_t, cruise_v = calc_move_time(
            end_pos - start_pos, speed, accel)
        self.trapq_append(self.trapq, print_time,
                          accel_t, cruise_t, accel_t,
                          start_pos, 0., 0., axis_r, 0., 0.,
                          0., cruise_v, accel)
        return (print_time + accel_t + cruise_t + accel_t,
                accel_t + cruise_t + accel_t)
    def note_activity(self, end_time):
        self.motion_queuing.note_mcu_movequeue_activity(end_time)
    # Queue a move whose steps are generated in small "drip" segments
    # until drip_completion signals (used for homing)
    def drip_move(self, start_time, start_pos, end_pos, speed, accel,
                  drip_completion):
        end_time, move_t = self.append_move(start_time, start_pos, end_pos,
                                            speed, accel)
        self.motion_queuing.drip_update_time(start_time, end_time,
                                             drip_completion)
        # Clear trapq of any remaining parts of movement
        self.wipe()
    def wipe(self):
        self.motion_queuing.wipe_trapq(self.trapq)


######################################################################
# Motion owner interface
######################################################################

# Interface that homing.HomingMove needs from whatever owns the
# steppers being homed.  The toolhead provides it for the main axes;
# AuxAxisMotion provides it for a single auxiliary axis.
class MotionOwner:
    def flush_step_generation(self):
        raise NotImplementedError()
    def get_position(self):
        raise NotImplementedError()
    def set_position(self, newpos, homing_axes=""):
        raise NotImplementedError()
    def get_last_move_time(self):
        raise NotImplementedError()
    def dwell(self, delay):
        raise NotImplementedError()
    def drip_move(self, newpos, speed, drip_completion):
        raise NotImplementedError()
    # Returns an object with get_steppers() and calc_position()
    def get_kinematics(self):
        raise NotImplementedError()

# Motion for one auxiliary axis driven by its own private trapq.  Moves
# are queued in step with the toolhead's print time.
class AuxAxisMotion(MotionOwner):
    def __init__(self, printer, rail, steppers):
        self.printer = printer
        self.rail = rail
        self.steppers = steppers
        self.queue = PrivateMotionQueue(printer)
        self.trapq = self.queue.get_trapq()
        self.next_cmd_time = 0.
        self.commanded_pos = 0.
        self.homing_accel = 0.
        # Homing results and background (SYNC=0) homing
        self.last_home_triggered = False
        self.last_home_distance = 0.
        self.bg_homing = None
        self.bg_error = None
    def sync_print_time(self):
        toolhead = self.printer.lookup_object('toolhead')
        print_time = toolhead.get_last_move_time()
        if self.next_cmd_time > print_time:
            toolhead.dwell(self.next_cmd_time - print_time)
        else:
            self.next_cmd_time = print_time
    def do_set_position(self, setpos):
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.flush_step_generation()
        self.commanded_pos = setpos
        self.rail.set_position([self.commanded_pos, 0., 0.])
    def _submit_move(self, movetime, movepos, speed, accel):
        end_time, move_t = self.queue.append_move(
            movetime, self.commanded_pos, movepos, speed, accel)
        self.commanded_pos = movepos
        return end_time
    def do_move(self, movepos, speed, accel, sync=True):
        self.sync_print_time()
        motion_queuing = self.printer.lookup_object('motion_queuing')
        with motion_queuing.motion_lock():
            # Check the time again with the motion lock held, so that the
            # host stall rescue cannot end the planned motion before this
            # move is queued (this check does not wait)
            self.sync_print_time()
            self.next_cmd_time = self._submit_move(
                self.next_cmd_time, movepos, speed, accel)
            self.queue.note_activity(self.next_cmd_time)
        if sync:
            self.sync_print_time()
    # Background homing
    def get_kind(self):
        return "Stepper"
    def get_homing_status(self):
        return {'last_home_triggered': self.last_home_triggered,
                'last_home_distance': self.last_home_distance,
                'background_homing': self.bg_homing is not None}
    def wait_background(self):
        # Wait for a background homing move to finish, and report its
        # failure (once) to the command that waited
        bg = self.bg_homing
        if bg is not None:
            bg.wait()
        error = self.bg_error
        if error is not None:
            self.bg_error = None
            raise self.printer.command_error(error)
    def defer_while_homing(self, callback):
        # Run callback when a background homing move ends (returns False,
        # without running it, if there is none)
        if self.bg_homing is None:
            return False
        self.bg_homing.defer(callback)
        return True
    def start_background_homing(self, endstop, movepos, speed, accel,
                                probe_pos, triggered, check_triggered):
        self.wait_background()
        bg = BackgroundHoming(self, endstop, movepos, speed, accel,
                              probe_pos, triggered, check_triggered)
        bg.start()
    def start_background_move(self, endstop_start, movepos, speed, accel):
        # Plan a move that starts after earlier moves of this stepper,
        # without making the toolhead wait for it; the caller queues it
        # piece by piece with queue_background_move().  Calls
        # endstop_start(print_time) first; returns the start time and the
        # move.
        toolhead = self.printer.lookup_object('toolhead')
        motion_queuing = self.printer.lookup_object('motion_queuing')
        with motion_queuing.motion_lock():
            start_time = max(self.next_cmd_time,
                             toolhead.get_last_move_time())
            endstop_start(start_time)
            move = SplitMove(start_time + homing.HOMING_START_DELAY,
                             self.commanded_pos, movepos, speed, accel)
            self.commanded_pos = movepos
            self.next_cmd_time = move.end_time
        return start_time, move
    def queue_background_move(self, move, end_time):
        motion_queuing = self.printer.lookup_object('motion_queuing')
        with motion_queuing.motion_lock():
            if move.queue_until(self.trapq_append, self.trapq, end_time):
                self.queue.note_activity(move.queued_until)
    def wipe_queue(self):
        motion_queuing = self.printer.lookup_object('motion_queuing')
        with motion_queuing.motion_lock():
            self.queue.wipe()
    def set_position_now(self, setpos):
        # Redefine the position of the stepper (which must not have any
        # queued moves) without a toolhead flush
        motion_queuing = self.printer.lookup_object('motion_queuing')
        with motion_queuing.motion_lock():
            self.commanded_pos = setpos
            self.rail.set_position([setpos, 0., 0.])
            self.next_cmd_time = 0.
    # MotionOwner interface (used by homing)
    def flush_step_generation(self):
        toolhead = self.printer.lookup_object('toolhead')
        toolhead.flush_step_generation()
    def get_position(self):
        return [self.commanded_pos, 0., 0., 0.]
    def set_position(self, newpos, homing_axes=""):
        self.do_set_position(newpos[0])
    def get_last_move_time(self):
        self.sync_print_time()
        return self.next_cmd_time
    def dwell(self, delay):
        self.next_cmd_time += max(0., delay)
    def drip_move(self, newpos, speed, drip_completion):
        self.sync_print_time()
        start_time = self.next_cmd_time
        start_pos = self.commanded_pos
        self.commanded_pos = newpos[0]
        self.queue.drip_move(start_time, start_pos, newpos[0], speed,
                             self.homing_accel, drip_completion)
    def get_kinematics(self):
        return self
    def get_steppers(self):
        return self.steppers
    def calc_position(self, stepper_positions):
        return [stepper_positions[self.rail.get_name()], 0., 0.]


######################################################################
# Background homing
######################################################################

# A homing move (SYNC=0) of an AuxAxisMotion stepper that runs while
# later commands go on.  Its steps are generated with the rest of the
# motion, the micro-controller stops the stepper when the endstop
# triggers, and a reactor callback then ends the move as
# homing.HomingMove would.  Later commands for the stepper wait for it
# (see AuxAxisMotion.wait_background()).
class BackgroundHoming:
    def __init__(self, aux, endstop, movepos, speed, accel,
                 probe_pos, triggered, check_triggered):
        self.aux = aux
        self.printer = aux.printer
        self.reactor = self.printer.get_reactor()
        self.endstop = endstop
        self.movepos = movepos
        self.speed = speed
        self.accel = accel
        self.probe_pos = probe_pos
        self.triggered = triggered
        self.check_triggered = check_triggered
        self.done = self.reactor.completion()
        self.deferred = []
        self.trigger = None
        self.move = None
        self.start_pos = 0.
        self.start_mcu_pos = 0
        self.start_time = self.end_time = 0.
    # Interface for "homing:homing_move_begin/end" event handlers
    def get_mcu_endstops(self):
        return [self.endstop.mcu_endstop]
    def defer(self, callback):
        self.deferred.append(callback)
    def wait(self):
        self.done.wait()
    def start(self):
        aux = self.aux
        gcode = self.printer.lookup_object('gcode')
        gcode.check_abort()
        stepper = aux.steppers[0]
        self.start_pos = aux.commanded_pos
        self.start_mcu_pos = stepper.get_mcu_position(self.start_pos)
        dist = abs(self.movepos - self.start_pos)
        steps = dist / stepper.get_step_dist()
        rest_time = .001
        if steps > 0.:
            rest_time = dist / self.speed / steps
        mcu_endstop = self.endstop.mcu_endstop
        triggers = []
        def endstop_start(print_time):
            triggers.append(mcu_endstop.home_start(
                print_time, homing.ENDSTOP_SAMPLE_TIME,
                homing.ENDSTOP_SAMPLE_COUNT, rest_time,
                triggered=self.triggered))
        self.endstop.attach(aux.steppers)
        try:
            self.printer.send_event("homing:homing_move_begin", self)
            self.start_time, self.move = aux.start_background_move(
                endstop_start, self.movepos, self.speed, self.accel)
            self.end_time = self.move.end_time
            self._queue_ahead(self.reactor.monotonic())
        except:
            if triggers:
                mcu_endstop.home_request_stop()
                mcu_endstop.home_wait(0.)
            self.endstop.detach()
            raise
        self.trigger = homing.AbortableTrigger(self.printer, triggers[0])
        aux.bg_homing = self
        self.reactor.register_callback(self._run)
    def _queue_ahead(self, eventtime):
        # Queue the move a while ahead, but not all of it at once: the
        # planned motion would then reach the end of the move (and a
        # toolhead flush would wait for all of it)
        move = self.move
        mcu = self.aux.steppers[0].get_mcu()
        if mcu.is_fileoutput():
            self.aux.queue_background_move(move, move.end_time)
            return True
        if move.queued_until >= move.end_time:
            return True
        est_print_time = mcu.estimated_print_time(eventtime)
        motion_queuing = self.printer.lookup_object('motion_queuing')
        if (move.queued_until > move.start_time
            and (motion_queuing.last_step_gen_time >= move.queued_until
                 or est_print_time + BG_HOMING_MIN_LEAD > move.queued_until)):
            # The steps reached the end of the queued part (the host was
            # blocked): the rest would be late
            return False
        want = max(est_print_time, self.start_time) + BG_HOMING_AHEAD_TIME
        self.aux.queue_background_move(move, want)
        return True
    def _wait_end(self):
        # Wait for the trigger, the end of the move, or an abort
        mcu = self.aux.steppers[0].get_mcu()
        completion = self.trigger.completion
        if mcu.is_fileoutput():
            # No real time: generate the whole move (as a drip move does)
            motion_queuing = self.printer.lookup_object('motion_queuing')
            motion_queuing.flush_all_steps()
            return
        while not completion.test():
            curtime = self.reactor.monotonic()
            if mcu.estimated_print_time(curtime) > self.end_time:
                return
            if not self._queue_ahead(curtime):
                raise self.printer.command_error(
                    "Background homing of '%s' stopped: the host was busy"
                    " for too long" % (self.aux.get_name().split()[-1],))
            completion.wait(curtime + BG_HOMING_CHECK_TIME)
    def _run(self, eventtime):
        aux = self.aux
        mcu_endstop = self.endstop.mcu_endstop
        name = self.endstop.endstop_name
        error = None
        aborted = False
        trigger_time = 0.
        try:
            self._wait_end()
        except self.printer.command_error as e:
            error = str(e)
        except Exception as e:
            logging.exception("Background homing wait")
            error = "Background homing of '%s' failed: %s" % (
                aux.get_name(), str(e))
        try:
            aborted = self.trigger.finish()
            if aborted or error is not None:
                mcu_endstop.home_request_stop()
            # No steps for the rest of the move
            aux.wipe_queue()
            trigger_time = mcu_endstop.home_wait(self.end_time)
        except self.printer.command_error as e:
            error = str(e)
        except Exception as e:
            logging.exception("Background homing of '%s'", aux.get_name())
            error = "Background homing of '%s' failed: %s" % (
                aux.get_name(), str(e))
        try:
            self._note_end(trigger_time, aborted or error is not None)
            if (trigger_time <= 0. and self.check_triggered
                    and not aborted and error is None):
                error = "No trigger on %s after full movement" % (name,)
        except Exception as e:
            logging.exception("Background homing of '%s'", aux.get_name())
            if error is None:
                error = "Background homing of '%s' failed: %s" % (
                    aux.get_name(), str(e))
        self.endstop.detach()
        try:
            self.printer.send_event("homing:homing_move_end", self)
        except Exception as e:
            logging.exception("homing:homing_move_end handler")
            if error is None:
                error = str(e)
        motion_queuing = self.printer.lookup_object('motion_queuing')
        for cb in self.deferred:
            try:
                with motion_queuing.motion_lock():
                    cb()
            except Exception:
                logging.exception("Deferred stepper update")
        gcode = self.printer.lookup_object('gcode')
        sname = "%s '%s'" % (aux.get_kind(), aux.get_name().split()[-1])
        if aborted:
            gcode.respond_info("%s background homing aborted" % (sname,))
        elif error is not None:
            aux.bg_error = error
            logging.warning("%s background homing: %s", sname, error)
            gcode.respond_raw("!! %s" % (error,))
        else:
            state = "triggered"
            if not aux.last_home_triggered:
                state = "not triggered"
            gcode.respond_info(
                "%s background homing: endstop '%s' %s after %.3fmm"
                % (sname, self.endstop.name, state, aux.last_home_distance))
        aux.bg_homing = None
        self.done.complete(True)
    def _note_end(self, trigger_time, use_halt_pos):
        # Determine the stepper position, as homing.HomingMove does
        aux = self.aux
        stepper = aux.steppers[0]
        step_dist = stepper.get_step_dist()
        halt_pos = stepper.get_mcu_position()
        tt = self.end_time
        if trigger_time > 0.:
            tt = trigger_time
        trig_pos = stepper.get_past_mcu_position(tt)
        if self.probe_pos or use_halt_pos:
            newpos = (self.start_pos
                      + (halt_pos - self.start_mcu_pos) * step_dist)
        else:
            newpos = self.movepos + (halt_pos - trig_pos) * step_dist
        aux.set_position_now(newpos)
        aux.last_home_triggered = trigger_time > 0.
        aux.last_home_distance = (trig_pos - self.start_mcu_pos) * step_dist


# A trapezoid move that can be queued piece by piece (see
# AuxAxisMotion.queue_background_move())
class SplitMove:
    def __init__(self, start_time, start_pos, end_pos, speed, accel):
        self.start_time = self.queued_until = start_time
        self.start_pos = start_pos
        axis_r, accel_t, cruise_t, cruise_v = calc_move_time(
            end_pos - start_pos, speed, accel)
        self.axis_r = axis_r
        self.cruise_v = cruise_v
        self.accel = accel
        if not accel_t:
            self.accel = 0.
        # Phase boundaries (relative to start_time)
        self.phases = [0., accel_t, accel_t + cruise_t,
                       accel_t + cruise_t + accel_t]
        self.end_time = start_time + self.phases[3]
    def _dist_vel(self, t):
        accel_t, cruise_end = self.phases[1], self.phases[2]
        v, a = self.cruise_v, self.accel
        if t <= accel_t:
            return .5 * a * t * t, a * t
        accel_d = .5 * a * accel_t * accel_t
        if t <= cruise_end:
            return accel_d + v * (t - accel_t), v
        td = t - cruise_end
        return accel_d + v * (cruise_end - accel_t) + (v - .5*a*td) * td, (
            v - a * td)
    def queue_until(self, trapq_append, trapq, end_time):
        # Queue the part from queued_until up to end_time (returns False
        # if there was nothing to queue)
        t1 = self.queued_until - self.start_time
        t2 = min(end_time, self.end_time) - self.start_time
        if t2 <= t1:
            return False
        for phase in range(3):
            pt1 = max(t1, self.phases[phase])
            pt2 = min(t2, self.phases[phase + 1])
            if pt2 <= pt1:
                continue
            dist, v1 = self._dist_vel(pt1)
            dt = pt2 - pt1
            pos = self.start_pos + self.axis_r * dist
            print_time = self.start_time + pt1
            if phase == 0:
                trapq_append(trapq, print_time, dt, 0., 0., pos, 0., 0.,
                             self.axis_r, 0., 0., v1, v1 + self.accel * dt,
                             self.accel)
            elif phase == 1:
                v = self.cruise_v
                trapq_append(trapq, print_time, 0., dt, 0., pos, 0., 0.,
                             self.axis_r, 0., 0., v, v, 0.)
            else:
                trapq_append(trapq, print_time, 0., 0., dt, pos, 0., 0.,
                             self.axis_r, 0., 0., v1, v1, self.accel)
        self.queued_until = self.start_time + t2
        return True
