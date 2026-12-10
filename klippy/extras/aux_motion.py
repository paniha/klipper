# Motion support for steppers that move outside the main toolhead
#
# Copyright (C) 2019-2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math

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
        # Results of the last homing move
        self.last_home_triggered = False
        self.last_home_distance = 0.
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
    def get_homing_status(self):
        return {'last_home_triggered': self.last_home_triggered,
                'last_home_distance': self.last_home_distance}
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
