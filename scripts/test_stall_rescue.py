#!/usr/bin/env python3
# Test the host stall rescue ("guard") in steppersync.c with a fake clock
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import sys, os, threading, time, unittest
KLIPPY_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                          '..', 'klippy')
sys.path.insert(0, KLIPPY_DIR)
import chelper
from extras import motion_queuing

MCU_FREQ = 16000000.
STEP_DIST = .0125
MAX_ERROR = int(.000025 * MCU_FREQ)
KIN_FLUSH_DELAY = motion_queuing.SDS_CHECK_TIME
SYS_OFFSET = 100. # fake system time at print_time 0
NEVER = 9999999999999999.
GUARD_IDLE, GUARD_FLUSHED, GUARD_RUNOUT = 0, 1, 2

# Motion code (trapq, stepper kinematics, steppersync) of a fake printer
class Motion:
    def __init__(self, axes):
        ffi_main, ffi_lib = chelper.get_ffi()
        self.ffi_main, self.ffi_lib = ffi_main, ffi_lib
        self.devnull = open(os.devnull, 'wb')
        self.sq = ffi_lib.serialqueue_alloc(self.devnull.fileno(), b'f', 0,
                                            b"test")
        self.ssm = ffi_main.gc(ffi_lib.steppersyncmgr_alloc(),
                               ffi_lib.steppersyncmgr_free)
        ss = ffi_lib.steppersyncmgr_alloc_steppersync(self.ssm)
        self.trapq = ffi_main.gc(ffi_lib.trapq_alloc(), ffi_lib.trapq_free)
        self.steppers = {}
        for i, axis in enumerate(axes):
            se = ffi_lib.steppersync_alloc_syncemitter(ss, axis.encode(), 1)
            sc = ffi_lib.syncemitter_get_stepcompress(se)
            ffi_lib.stepcompress_fill(sc, i, MAX_ERROR, 1, 2)
            coeffs = [1. if a == axis else 0. for a in 'xyz']
            sk = ffi_main.gc(ffi_lib.cartesian_stepper_alloc(*coeffs),
                             ffi_lib.free)
            ffi_lib.itersolve_set_trapq(sk, self.trapq, STEP_DIST)
            ffi_lib.syncemitter_set_stepper_kinematics(se, sk)
            self.steppers[axis] = (sc, sk)
        ffi_lib.steppersync_setup_movequeue(ss, self.sq, 500)
        ffi_lib.steppersync_set_time(ss, 0., MCU_FREQ)
        self.status = ffi_main.new('struct steppersyncmgr_status *')
        self.end_time = 0.
    def close(self):
        self.ffi_lib.serialqueue_exit(self.sq)
        self.ffi_lib.serialqueue_free(self.sq)
        self.devnull.close()
    def add_move(self, print_time, start, end, speed=50., accel=1000.):
        dist = [e - s for s, e in zip(start, end)]
        move_d = sum(d**2 for d in dist)**.5
        accel_t = speed / accel
        accel_d = .5 * speed * accel_t
        cruise_t = (move_d - 2. * accel_d) / speed
        assert cruise_t > 0.
        axes_r = [d / move_d for d in dist]
        self.ffi_lib.trapq_append(
            self.trapq, print_time, accel_t, cruise_t, accel_t,
            start[0], start[1], start[2], axes_r[0], axes_r[1], axes_r[2],
            0., speed, accel)
        self.end_time = print_time + 2. * accel_t + cruise_t
        return self.end_time
    # Host side calls
    def host_gen_steps(self, flush_time, step_gen_time):
        ret = self.ffi_lib.steppersyncmgr_gen_steps(
            self.ssm, flush_time, step_gen_time, 0.)
        assert ret == self.ffi_main.NULL
    def guard_update(self, need_step_gen_time, event_times=()):
        limit, need = motion_queuing.calc_guard_limits(
            need_step_gen_time, KIN_FLUSH_DELAY, event_times)
        self.ffi_lib.steppersyncmgr_guard_update(self.ssm, limit, need, 0.)
        # print_time 0 is at system time SYS_OFFSET
        self.ffi_lib.steppersyncmgr_guard_set_time(self.ssm, SYS_OFFSET, 0.)
        return limit, need
    def note_waketime(self, print_time):
        waketime = print_time + SYS_OFFSET if print_time < NEVER else NEVER
        self.ffi_lib.steppersyncmgr_guard_note_waketime(self.ssm, waketime)
    def poll(self, print_time):
        return self.ffi_lib.steppersyncmgr_guard_poll(
            self.ssm, print_time + SYS_OFFSET)
    def get_status(self):
        self.ffi_lib.steppersyncmgr_get_status(self.ssm, self.status)
        return self.status
    def first_activity(self, axis, flush_time):
        sc, sk = self.steppers[axis]
        return self.ffi_lib.itersolve_check_active(sk, flush_time)
    # Generated steps
    def get_position(self, axis, print_time):
        sc, sk = self.steppers[axis]
        clock = int(print_time * MCU_FREQ)
        return self.ffi_lib.stepcompress_find_past_position(sc, clock)
    def get_step_clocks(self, axis):
        sc, sk = self.steppers[axis]
        data = self.ffi_main.new('struct pull_history_steps[4096]')
        count = self.ffi_lib.stepcompress_extract_old(sc, data, 4096,
                                                      0, 1<<63)
        assert count < 4096
        clocks = []
        for h in reversed(list(data[0:count])):
            for i in range(abs(h.step_count)):
                clocks.append(h.first_clock + i * h.interval
                              + h.add * i * (i + 1) // 2)
        return clocks

class TestStallRescue(unittest.TestCase):
    def setUp(self):
        self.motions = []
    def tearDown(self):
        for m in self.motions:
            m.close()
    def make_motion(self, axes='xyz'):
        m = Motion(axes)
        self.motions.append(m)
        return m
    def start_x_move(self, m):
        # One 60mm X move from print_time 0.5 to 1.75; the host has
        # generated steps up to 0.95 at print_time 0.25
        end_time = m.add_move(.5, (0., 0., 0.), (60., 0., 0.))
        need = end_time + KIN_FLUSH_DELAY
        m.host_gen_steps(.90, .95)
        m.guard_update(need)
        m.note_waketime(.50)
        return need
    def poll_until(self, m, start, end, step=.010):
        actions = []
        t = start
        while t < end:
            ret = m.poll(t)
            if ret != GUARD_IDLE:
                actions.append((round(t, 3), ret))
            t += step
        return actions
    def test_idle_while_host_flush_timer_not_late(self):
        m = self.make_motion()
        self.start_x_move(m)
        # The flush timer is due at 0.50; the guard waits 0.1s past that
        self.assertEqual(m.poll(.59), GUARD_IDLE)
        self.assertEqual(m.get_status().last_step_gen_time, .95)
        # No flush timer pending (the host has nothing more to flush)
        m.note_waketime(NEVER)
        self.assertEqual(self.poll_until(m, .5, 3.), [])
    def test_idle_while_lead_is_enough(self):
        m = self.make_motion()
        self.start_x_move(m)
        # Overdue, but 0.25s or more of steps are still left
        self.assertEqual(m.poll(.65), GUARD_IDLE)
        self.assertEqual(m.poll(.69), GUARD_IDLE)
        self.assertEqual(m.get_status().guard_flushes, 0)
    def test_flush_then_run_out(self):
        m = self.make_motion()
        need = self.start_x_move(m)
        limit = need - 2. * KIN_FLUSH_DELAY
        self.assertEqual(m.poll(.72), GUARD_FLUSHED)
        st = m.get_status()
        self.assertAlmostEqual(st.last_step_gen_time, .72 + .7)
        self.assertAlmostEqual(st.last_flush_time, .72 + .7 - .05)
        self.assertAlmostEqual(st.guard_min_lead, .95 - .72)
        actions = self.poll_until(m, .73, 3.)
        st = m.get_status()
        # One more flush (to the limit), then the end of the motion
        self.assertEqual([a for t, a in actions],
                         [GUARD_FLUSHED, GUARD_RUNOUT])
        self.assertEqual((st.guard_flushes, st.guard_runouts), (2, 1))
        self.assertGreater(actions[1][0], limit - .25)
        self.assertEqual(st.last_step_gen_time, need)
        self.assertEqual(st.last_flush_time, need)
        self.assertEqual(m.get_position('x', 3.), int(60. / STEP_DIST))
    def test_same_steps_as_host(self):
        rescued = self.make_motion()
        self.start_x_move(rescued)
        self.poll_until(rescued, .5, 3.)
        host = self.make_motion()
        need = self.start_x_move(host)
        t = .95
        while t < need:
            t = min(t + .25, need)
            host.host_gen_steps(t - .05 if t < need else need, t)
        rescued_clocks = rescued.get_step_clocks('x')
        host_clocks = host.get_step_clocks('x')
        self.assertEqual(len(rescued_clocks), int(60. / STEP_DIST))
        self.assertEqual(len(rescued_clocks), len(host_clocks))
        max_diff = max(abs(a - b) for a, b in zip(rescued_clocks,
                                                   host_clocks))
        self.assertLessEqual(max_diff, 2 * MAX_ERROR)
        for pt in [.6, .9, 1., 1.3, 1.5, 1.7, 2.]:
            self.assertLessEqual(abs(rescued.get_position('x', pt)
                                     - host.get_position('x', pt)), 1)
    def test_stops_before_disabled_motor(self):
        # An X move, then a Y move of a motor the host has not enabled
        m = self.make_motion()
        m.add_move(.5, (0., 0., 0.), (30., 0., 0.))
        y_start = m.end_time
        end_time = m.add_move(y_start, (30., 0., 0.), (30., 30., 0.))
        need = end_time + KIN_FLUSH_DELAY
        m.host_gen_steps(.90, .95)
        event = m.first_activity('y', need)
        self.assertAlmostEqual(event, y_start)
        limit, run_out = m.guard_update(need, [event])
        self.assertAlmostEqual(limit, y_start - KIN_FLUSH_DELAY)
        self.assertEqual(run_out, limit)
        m.note_waketime(.50)
        self.poll_until(m, .5, 4.)
        st = m.get_status()
        # Steps stop short of the Y move, and the motion is not ended
        self.assertEqual(st.last_step_gen_time, limit)
        self.assertEqual(st.guard_runouts, 0)
        self.assertEqual(m.get_position('y', 4.), 0)
        # The host takes over once it is back (and has enabled Y)
        m.host_gen_steps(need, need)
        self.assertEqual(m.get_position('x', 4.), int(30. / STEP_DIST))
        self.assertEqual(m.get_position('y', 4.), int(30. / STEP_DIST))
    def test_no_event_keeps_normal_limits(self):
        limit, run_out = motion_queuing.calc_guard_limits(2., .005, [0., 0.])
        self.assertEqual((limit, run_out), (2. - .01, 2.))
        limit, run_out = motion_queuing.calc_guard_limits(2., .005, [1.999])
        self.assertEqual((limit, run_out), (2. - .01, 2. - .01))
    def test_motion_lock_blocks_guard(self):
        # The toolhead holds the motion lock while it queues a batch of
        # moves; the guard must not run in the middle of it
        m = self.make_motion()
        self.start_x_move(m)
        ffi_main, ffi_lib = chelper.get_ffi()
        lock = motion_queuing._MotionLock(ffi_lib.motion_lock_acquire,
                                          ffi_lib.motion_lock_release)
        result = []
        thread = threading.Thread(target=lambda: result.append(m.poll(.72)))
        with lock:
            thread.start()
            time.sleep(.1)
            self.assertEqual(result, [])
            self.assertAlmostEqual(m.get_status().last_step_gen_time, .95)
        thread.join(5.)
        self.assertEqual(result, [GUARD_FLUSHED])

if __name__ == '__main__':
    unittest.main()
