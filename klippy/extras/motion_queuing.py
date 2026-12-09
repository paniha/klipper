# Helper code for low-level motion queuing and flushing
#
# Copyright (C) 2025  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
import chelper

BGFLUSH_LOW_TIME = 0.200
BGFLUSH_HIGH_TIME = 0.400
BGFLUSH_SG_LOW_TIME = 0.450
BGFLUSH_SG_HIGH_TIME = 0.700
BGFLUSH_EXTRA_TIME = 0.250

MOVE_HISTORY_EXPIRE = 30.
MIN_KIN_TIME = 0.100
STEPCOMPRESS_FLUSH_TIME = 0.050
SDS_CHECK_TIME = 0.001 # step+dir+step filter in stepcompress.c

DRIP_SEGMENT_TIME = 0.050
DRIP_TIME = 0.100

MIN_REQUEST_LEAD = 0.050

# Determine how far the host stall rescue may generate steps: it keeps
# 2*kin_flush_delay away from the end of the planned motion (only a
# "run out" generates the rest), and stops short of any event the host
# must handle first (such as enabling a stepper motor). Returns
# (step_gen_limit, run_out_time).
def calc_guard_limits(need_step_gen_time, kin_flush_delay, event_times):
    limit = need_step_gen_time - 2. * kin_flush_delay
    events = [t - kin_flush_delay for t in event_times if t]
    if not events:
        return limit, need_step_gen_time
    # The motion does not end before the host handles the event
    limit = min([limit] + events)
    return limit, limit

class _MotionLock:
    def __init__(self, acquire, release):
        self.acquire = acquire
        self.release = release
    def __enter__(self):
        self.acquire()
    def __exit__(self, exc_type, exc_value, tb):
        self.release()

# Without the host stall rescue there is no other thread to lock out
class _NoLock:
    def __enter__(self):
        pass
    def __exit__(self, exc_type, exc_value, tb):
        pass
_NO_LOCK = _NoLock()

class PrinterMotionQueuing:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        self.reactor = printer.get_reactor()
        # C trapq tracking
        self.trapqs = []
        ffi_main, ffi_lib = chelper.get_ffi()
        self.trapq_finalize_moves = ffi_lib.trapq_finalize_moves
        # C steppersync tracking
        self.steppersyncmgr = ffi_main.gc(ffi_lib.steppersyncmgr_alloc(),
                                          ffi_lib.steppersyncmgr_free)
        self.syncemitters = []
        self.syncemitter_to_name = {}
        self.steppersyncs = []
        self.steppersyncmgr_gen_steps = ffi_lib.steppersyncmgr_gen_steps
        self.steppersyncmgr_get_status = ffi_lib.steppersyncmgr_get_status
        self.ssm_status = ffi_main.new('struct steppersyncmgr_status *')
        # Host stall rescue: a "guard" thread keeps step generation going
        # while the reactor is blocked (see steppersync.c)
        self.rescue_enabled = config.getsection('printer').getboolean(
            'host_stall_rescue', False)
        self.guard_active = False
        self.guard_flushes = self.guard_runouts = 0
        self.guard_runout_pending = False
        self.guard_limit_callbacks = []
        self.motion_lock_acquire = ffi_lib.motion_lock_acquire
        self.motion_lock_release = ffi_lib.motion_lock_release
        # History expiration
        self.clear_history_time = 0.
        # Flush notification callbacks
        self.flush_callbacks = []
        # Kinematic step generation scan window time tracking
        self.kin_flush_delay = SDS_CHECK_TIME
        # MCU tracking
        self.all_mcus = [m for n, m in printer.lookup_objects(module='mcu')]
        self.mcu = self.all_mcus[0]
        self.can_pause = True
        if self.mcu.is_fileoutput():
            self.can_pause = False
        # Flush tracking
        flush_handler = self._flush_handler
        if not self.can_pause:
            flush_handler = self._flush_handler_debug
        self.flush_timer = self.reactor.register_timer(flush_handler)
        self.do_kick_flush_timer = True
        self.need_flush_time = self.need_step_gen_time = 0.
        # "Drip" timing (for homing and probing moves)
        self.drip_start_times = []
        # Register handlers
        printer.register_event_handler("klippy:shutdown", self._handle_shutdown)
        printer.register_event_handler("klippy:ready", self._handle_ready)
        printer.register_event_handler("klippy:disconnect",
                                       self._handle_disconnect)
    # C trapq tracking
    def allocate_trapq(self):
        ffi_main, ffi_lib = chelper.get_ffi()
        trapq = ffi_main.gc(ffi_lib.trapq_alloc(), ffi_lib.trapq_free)
        self.trapqs.append(trapq)
        return trapq
    def wipe_trapq(self, trapq):
        # Expire any remaining movement in the trapq (force to history list)
        self.trapq_finalize_moves(trapq, self.reactor.NEVER, 0.)
    def lookup_trapq_append(self):
        ffi_main, ffi_lib = chelper.get_ffi()
        return ffi_lib.trapq_append
    # C steppersync tracking
    def _lookup_steppersync(self, mcu):
        for ss_mcu, ss in self.steppersyncs:
            if ss_mcu is mcu:
                return ss
        ffi_main, ffi_lib = chelper.get_ffi()
        ss = ffi_lib.steppersyncmgr_alloc_steppersync(self.steppersyncmgr)
        self.steppersyncs.append((mcu, ss))
        return ss
    def allocate_syncemitter(self, mcu, name, alloc_stepcompress=True):
        sname = name.split()[-1]
        thread_name = sname.encode("utf-8")[:15]
        ss = self._lookup_steppersync(mcu)
        ffi_main, ffi_lib = chelper.get_ffi()
        se = ffi_lib.steppersync_alloc_syncemitter(ss, thread_name,
                                                   alloc_stepcompress)
        if se == ffi_main.NULL:
            raise self.printer.config_error(
                "Unable to allocate step generation for '%s'" % (name,))
        self.syncemitter_to_name[se] = name
        self.syncemitters.append(se)
        return se
    def setup_mcu_movequeue(self, mcu, serialqueue, move_count):
        # Setup steppersync object for the mcu's main movequeue
        ffi_main, ffi_lib = chelper.get_ffi()
        ss = self._lookup_steppersync(mcu)
        ffi_lib.steppersync_setup_movequeue(ss, serialqueue, move_count)
        mcu_freq = float(mcu.seconds_to_clock(1.))
        ffi_lib.steppersync_set_time(ss, 0., mcu_freq)
    def stats(self, eventtime):
        # Globally calibrate mcu clocks (and step generation clocks)
        sync_time = self.last_step_gen_time
        ffi_main, ffi_lib = chelper.get_ffi()
        for mcu, ss in self.steppersyncs:
            offset, freq = mcu.calibrate_clock(sync_time, eventtime)
            ffi_lib.steppersync_set_time(ss, offset, freq)
        # Calculate history expiration
        est_print_time = self.mcu.estimated_print_time(eventtime)
        self.clear_history_time = max(0., est_print_time - MOVE_HISTORY_EXPIRE)
        self._check_guard()
        self._update_guard()
        if not self.guard_flushes and not self.guard_runouts:
            return False, ""
        return False, "host_stall_rescues=%d/%d" % (self.guard_flushes,
                                                    self.guard_runouts)
    # Step generation progress (the stall rescue may advance it)
    def _get_status(self):
        self.steppersyncmgr_get_status(self.steppersyncmgr, self.ssm_status)
        return self.ssm_status
    @property
    def last_flush_time(self):
        return self._get_status().last_flush_time
    @property
    def last_step_gen_time(self):
        return self._get_status().last_step_gen_time
    # Hold the motion lock across a multi-step update of the planned
    # motion, so the guard thread does not run in the middle of it
    def motion_lock(self):
        if not self.guard_active:
            return _NO_LOCK
        return _MotionLock(self.motion_lock_acquire, self.motion_lock_release)
    # Host stall rescue
    def _handle_ready(self):
        if self.can_pause and self.rescue_enabled:
            self.guard_active = True
            self._set_guard_enabled(True)
    def register_guard_limit(self, callback):
        # callback(need_step_gen_time) returns the time of an event the
        # host must handle before steps are generated for it (or 0.)
        self.guard_limit_callbacks.append(callback)
        self._update_guard()
    def unregister_guard_limit(self, callback):
        if callback in self.guard_limit_callbacks:
            self.guard_limit_callbacks.remove(callback)
            self._update_guard()
    def get_min_request_time(self):
        # Earliest print time a queued host request (such as an output pin
        # change) should be sent for. Normally requests are sent well
        # ahead; after a rescued stall, requests that came due while the
        # host was blocked are sent late instead of in the past.
        if not self.guard_active:
            return 0.
        systime = self.reactor.monotonic()
        return self.mcu.estimated_print_time(systime) + MIN_REQUEST_LEAD
    def _handle_disconnect(self):
        self.guard_active = False
        self._set_guard_enabled(False)
    def _set_guard_enabled(self, enable):
        ffi_main, ffi_lib = chelper.get_ffi()
        if enable:
            self._update_guard()
        ffi_lib.steppersyncmgr_guard_enable(self.steppersyncmgr, enable)
    def _update_guard(self):
        # Tell the guard how far the planned motion goes (and the clock)
        if not self.guard_active:
            return
        ffi_main, ffi_lib = chelper.get_ffi()
        need_sg_time = self.need_step_gen_time
        event_times = [cb(need_sg_time) for cb in self.guard_limit_callbacks]
        limit, need_sg_time = calc_guard_limits(
            need_sg_time, self.kin_flush_delay, event_times)
        ffi_lib.steppersyncmgr_guard_update(
            self.steppersyncmgr, limit, need_sg_time, self.clear_history_time)
        systime = self.reactor.monotonic()
        est_print_time = self.mcu.estimated_print_time(systime)
        ffi_lib.steppersyncmgr_guard_set_time(self.steppersyncmgr, systime,
                                              est_print_time)
    def _note_flush_waketime(self, waketime):
        # The guard waits until the reactor's flush timer is overdue
        if not self.guard_active:
            return
        ffi_main, ffi_lib = chelper.get_ffi()
        ffi_lib.steppersyncmgr_guard_note_waketime(self.steppersyncmgr,
                                                   waketime)
    def _check_guard(self, report_error=True):
        if not self.guard_active:
            return
        st = self._get_status()
        ffi_main, ffi_lib = chelper.get_ffi()
        if st.guard_error != ffi_main.NULL:
            if not report_error:
                return
            msg = "Internal error in stepcompress"
            queue_name = self.syncemitter_to_name.get(st.guard_error)
            self.printer.invoke_shutdown(msg, {"queue_name": queue_name,
                                               "source": "host stall rescue"})
            return
        if st.guard_flushes != self.guard_flushes:
            logging.warning("Host stall rescue: generated steps %d times"
                            " while the host was busy (smallest lead %.3fs)",
                            st.guard_flushes - self.guard_flushes,
                            st.guard_min_lead)
            self.guard_flushes = st.guard_flushes
        if st.guard_runouts != self.guard_runouts:
            self.guard_runouts = st.guard_runouts
            self.guard_runout_pending = True
            msg = ("The host was busy for too long: the planned moves ran"
                   " out and the toolhead stopped")
            logging.warning("Host stall rescue: %s", msg)
            gcode = self.printer.lookup_object('gcode')
            gcode.respond_info(msg)
    def check_guard_runout(self):
        # Report (once) that the guard ended the planned motion
        if not self.guard_active:
            return False
        self._check_guard(report_error=False)
        pending = self.guard_runout_pending
        self.guard_runout_pending = False
        return pending
    def get_guard_stats(self):
        return {'host_stall_rescues': self.guard_flushes,
                'host_stall_runouts': self.guard_runouts}
    # Flush notification callbacks
    def register_flush_callback(self, callback, can_add_trapq=False):
        if can_add_trapq:
            self.flush_callbacks = [callback] + self.flush_callbacks
        else:
            self.flush_callbacks = self.flush_callbacks + [callback]
    def unregister_flush_callback(self, callback):
        if callback in self.flush_callbacks:
            fcbs = list(self.flush_callbacks)
            fcbs.remove(callback)
            self.flush_callbacks = fcbs
    # Kinematic step generation scan window time tracking
    def get_kin_flush_delay(self):
        return self.kin_flush_delay
    def check_step_generation_scan_windows(self):
        self._check_step_generation_scan_windows()
        self._update_guard()
    def _check_step_generation_scan_windows(self):
        ffi_main, ffi_lib = chelper.get_ffi()
        kin_flush_delay = SDS_CHECK_TIME
        for se in self.syncemitters:
            sk = ffi_lib.syncemitter_get_stepper_kinematics(se)
            if sk == ffi_main.NULL:
                continue
            trapq = ffi_lib.itersolve_get_trapq(sk)
            if trapq == ffi_main.NULL:
                continue
            pre_active = ffi_lib.itersolve_get_gen_steps_pre_active(sk)
            post_active = ffi_lib.itersolve_get_gen_steps_post_active(sk)
            kin_flush_delay = max(kin_flush_delay, pre_active, post_active)
        self.kin_flush_delay = kin_flush_delay
    # Flush tracking
    def _handle_shutdown(self):
        self.can_pause = False
        self.guard_active = False
        self._set_guard_enabled(False)
    def _advance_flush_time(self, want_flush_time, want_step_gen_time=0.):
        st = self._get_status()
        last_flush_time = st.last_flush_time
        last_step_gen_time = st.last_step_gen_time
        flush_time = max(want_flush_time, last_flush_time,
                         want_step_gen_time - STEPCOMPRESS_FLUSH_TIME)
        step_gen_time = max(want_step_gen_time, last_step_gen_time,
                            flush_time)
        # Invoke flush callbacks (if any)
        with self.reactor.assert_no_pause():
            for cb in self.flush_callbacks:
                cb(flush_time, step_gen_time)
        # Determine maximum history to keep
        trapq_free_time = step_gen_time - self.kin_flush_delay
        clear_history_time = self.clear_history_time
        if not self.can_pause:
            clear_history_time = max(0., trapq_free_time - MOVE_HISTORY_EXPIRE)
        # Generate stepper movement and transmit
        ret = self.steppersyncmgr_gen_steps(self.steppersyncmgr, flush_time,
                                            step_gen_time, clear_history_time)
        if ret:
            msg = "Internal error in stepcompress"
            queue_name = self.syncemitter_to_name.get(ret)
            err_details = {
                "queue_name": queue_name,
                "flush_time": flush_time, "step_gen_time": step_gen_time,
                "last_flush_time": last_flush_time,
                "last_step_gen_time": last_step_gen_time,
                "clear_history_time": clear_history_time }
            self.printer.invoke_shutdown(msg, err_details)
            raise self.mcu.error(msg)
        self._update_guard()
        # Move processed trapq entries to history list, and expire old history
        for trapq in self.trapqs:
            self.trapq_finalize_moves(trapq, trapq_free_time,
                                      clear_history_time)
    def _await_flush_time(self, want_flush_time):
        while 1:
            if self.last_flush_time >= want_flush_time or not self.can_pause:
                return
            systime = self.reactor.monotonic()
            est_print_time = self.mcu.estimated_print_time(systime)
            wait = want_flush_time - BGFLUSH_HIGH_TIME - est_print_time
            if wait <= 0.:
                return
            self.reactor.pause(systime + min(1., wait))
    def flush_all_steps(self):
        flush_time = self.need_step_gen_time
        self._await_flush_time(flush_time)
        self._advance_flush_time(flush_time)
    def calc_step_gen_restart(self, est_print_time):
        kin_time = max(est_print_time + MIN_KIN_TIME, self.last_step_gen_time)
        return kin_time + self.kin_flush_delay
    def _flush_handler(self, eventtime):
        try:
            self._check_guard()
            est_print_time = self.mcu.estimated_print_time(eventtime)
            aggr_sg_time = self.need_step_gen_time - 2.*self.kin_flush_delay
            if self.last_step_gen_time < aggr_sg_time:
                # Actively stepping - want more aggressive flushing
                want_sg_time = est_print_time + BGFLUSH_SG_HIGH_TIME
                batch_time = BGFLUSH_SG_HIGH_TIME - BGFLUSH_SG_LOW_TIME
                next_batch_time = self.last_step_gen_time + batch_time
                if next_batch_time > est_print_time:
                    # Improve run-to-run reproducibility by batching from last
                    if next_batch_time > want_sg_time + 0.005:
                        # Delay flushing until next wakeup
                        next_batch_time = self.last_step_gen_time
                    want_sg_time = next_batch_time
                want_sg_time = min(want_sg_time, aggr_sg_time)
                # Flush motion queues (if needed)
                if want_sg_time > self.last_step_gen_time:
                    self._advance_flush_time(0., want_sg_time)
            else:
                # Not stepping (or only step remnants) - use relaxed flushing
                want_flush_time = est_print_time + BGFLUSH_HIGH_TIME
                max_flush_time = self.need_flush_time + BGFLUSH_EXTRA_TIME
                want_flush_time = min(want_flush_time, max_flush_time)
                # Flush motion queues (if needed)
                if want_flush_time > self.last_flush_time:
                    self._advance_flush_time(want_flush_time)
            # Reschedule timer
            aggr_sg_time = self.need_step_gen_time - 2.*self.kin_flush_delay
            if self.last_step_gen_time < aggr_sg_time:
                waketime = self.last_step_gen_time - BGFLUSH_SG_LOW_TIME
            else:
                self.do_kick_flush_timer = True
                max_flush_time = self.need_flush_time + BGFLUSH_EXTRA_TIME
                if self.last_flush_time >= max_flush_time:
                    self._note_flush_waketime(self.reactor.NEVER)
                    return self.reactor.NEVER
                waketime = self.last_flush_time - BGFLUSH_LOW_TIME
            systime = eventtime + waketime - est_print_time
            self._note_flush_waketime(systime)
            return systime
        except:
            logging.exception("Exception in flush_handler")
            self.printer.invoke_shutdown("Exception in flush_handler")
        return self.reactor.NEVER
    def _flush_handler_debug(self, eventtime):
        # Use custom flushing code when in batch output mode
        try:
            faux_time = self.need_flush_time - 1.5
            batch_time = BGFLUSH_SG_HIGH_TIME - BGFLUSH_SG_LOW_TIME
            flush_count = 0
            while self.last_step_gen_time < faux_time:
                target = self.last_step_gen_time + batch_time
                if flush_count > 100. and faux_time > target:
                    target += int((faux_time-target) / batch_time) * batch_time
                self._advance_flush_time(0., target)
                flush_count += 1
            if flush_count:
                return self.reactor.NOW
            self._advance_flush_time(self.need_flush_time + BGFLUSH_EXTRA_TIME)
            self.do_kick_flush_timer = True
            return self.reactor.NEVER
        except:
            logging.exception("Exception in flush_handler_debug")
            self.printer.invoke_shutdown("Exception in flush_handler_debug")
        return self.reactor.NEVER
    def note_mcu_movequeue_activity(self, mq_time, is_step_gen=True):
        if is_step_gen:
            mq_time += self.kin_flush_delay
            self.need_step_gen_time = max(self.need_step_gen_time, mq_time)
        self.need_flush_time = max(self.need_flush_time, mq_time)
        if is_step_gen:
            self._update_guard()
        if self.do_kick_flush_timer:
            self.do_kick_flush_timer = False
            self.reactor.update_timer(self.flush_timer, self.reactor.NOW)
            if self.guard_active:
                self._note_flush_waketime(self.reactor.monotonic())
    # "Drip" timing (for homing and probing moves)
    def drip_update_time(self, start_time, end_time, drip_completion):
        self.drip_start_times.append(start_time)
        # The guard must not generate steps past the drip segments
        if self.guard_active:
            self._set_guard_enabled(False)
        try:
            self._drip_update_time(start_time, end_time, drip_completion)
        finally:
            # Restore background flushing (even if an error occurred)
            self.drip_start_times.remove(start_time)
            if self.guard_active and not self.drip_start_times:
                self._note_flush_waketime(self.reactor.monotonic())
                self._set_guard_enabled(True)
            self.reactor.update_timer(self.flush_timer, self.reactor.NOW)
    def _drip_update_time(self, start_time, end_time, drip_completion):
        self._await_flush_time(start_time)
        # Disable background flushing from timer
        self.reactor.update_timer(self.flush_timer, self.reactor.NEVER)
        self.do_kick_flush_timer = False
        self._advance_flush_time(start_time - SDS_CHECK_TIME, start_time)
        # Flush in segments until drip_completion signal
        flush_time = start_time
        while flush_time < end_time:
            if drip_completion.test():
                break
            curtime = self.reactor.monotonic()
            est_print_time = self.mcu.estimated_print_time(curtime)
            wait_time = flush_time - est_print_time - DRIP_TIME
            if wait_time > 0. and self.can_pause:
                # Pause before sending more steps
                drip_completion.wait(curtime + wait_time)
                continue
            flush_time = min(flush_time + DRIP_SEGMENT_TIME, end_time)
            self.note_mcu_movequeue_activity(flush_time)
            self._advance_flush_time(flush_time - SDS_CHECK_TIME, flush_time)
        self._advance_flush_time(flush_time + self.kin_flush_delay)
    def check_drip_timing(self):
        if not self.drip_start_times:
            return None
        return min(self.drip_start_times)

def load_config(config):
    return PrinterMotionQueuing(config)
