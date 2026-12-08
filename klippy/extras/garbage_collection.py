# Garbage collection optimizations
#
# Copyright (C) 2025  Branden Cash <ammmze@gmail.com>
# Copyright (C) 2016-2026  Kevin O'Connor <kevin@koconnor.net>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import gc
import logging
from types import FunctionType, MethodType

THRESHOLD = 0.05

def get_function_owner(cb):
    if type(cb) in (FunctionType, MethodType):
        code = cb.__code__
        fn_name = getattr(cb, "__qualname__", None) or cb.__name__
        file = code.co_filename.rpartition("/")[2]
        line = code.co_firstlineno
        return "\'%s (%s:%d)\'" % (fn_name, file, line)
    return repr(cb)

def _analyze_callback(eventtime, prev_eventtime, cbs):
    duration = eventtime - prev_eventtime
    pretty_cbs = [get_function_owner(cb) for cb in cbs]
    logging.warning("Reactor %.3f busy for %.3f with:\n- %s" % (
        eventtime, duration, ',\n- '.join(pretty_cbs)))
    return duration, pretty_cbs

class GarbageCollection:
    def __init__(self, config):
        self.printer = printer = config.get_printer()
        # Perform gc on reactor idle
        self._last_gc_times = [0., 0., 0.]
        reactor = printer.get_reactor()
        reactor.set_idle_notifier(self._handle_idle)
        printer.register_event_handler("klippy:analyze_shutdown",
                                       self._handle_analyze_shutdown)
        gc.disable()
        # feature check ... freeze/unfreeze is only available in python 3.7+
        can_freeze = hasattr(gc, 'freeze') and hasattr(gc, 'unfreeze')
        if can_freeze:
            printer.register_event_handler("klippy:ready", self._handle_ready)
            printer.register_event_handler("klippy:disconnect",
                                           self._handle_disconnect)
        printer.register_event_handler("klippy:ready",
                                       self._handle_ready_latency)
        # Reactor stalls (callbacks that ran THRESHOLD or longer)
        self.stall_count = 0
        self.longest_stall = self.last_stall = 0.
        self.last_stall_callbacks = []

    def _handle_analyze_shutdown(self, msg, details):
        logging.info("Reactor garbage collection: %s", self._last_gc_times)

    def _handle_idle(self, eventtime, start_busy_time):
        gi = gc.get_count()
        if gi[0] < 700:
            return False
        # Reactor is idle and gc is due - run it
        gc_level = 0
        if gi[1] >= 10:
            gc_level = 1
            if gi[2] >= 10:
                gc_level = 2
        self._last_gc_times[gc_level] = eventtime
        gc.collect(gc_level)
        return True

    def _handle_ready(self):
        logging.debug("Running full garbage collection and freezing")
        for n in range(3):
            gc.collect(n)
        gc.freeze()

    def _handle_ready_latency(self):
        reactor = self.printer.get_reactor()
        def set_latency_notifier(eventtime):
            reactor.set_latency_notifier(THRESHOLD, self._note_stall)
        reactor.register_callback(set_latency_notifier)

    def _note_stall(self, eventtime, prev_eventtime, cbs):
        duration, pretty_cbs = _analyze_callback(eventtime, prev_eventtime,
                                                 cbs)
        self.stall_count += 1
        self.longest_stall = max(self.longest_stall, duration)
        self.last_stall = duration
        self.last_stall_callbacks = pretty_cbs

    def get_stall_stats(self):
        return {'reactor_stalls': self.stall_count,
                'longest_reactor_stall': round(self.longest_stall, 3),
                'last_reactor_stall': round(self.last_stall, 3)}

    def _handle_disconnect(self):
        logging.debug("Unfreezing garbage collection")
        gc.unfreeze()

def load_config(config):
    return GarbageCollection(config)
