# Digital inputs: one watched signal with debounce, live state and
# change callbacks, plus the policies that act on input changes
#
# Copyright (C) 2019-2025  Kevin O'Connor <kevin@koconnor.net>
# Copyright (C) 2019  Eric Callahan <arksine.code@gmail.com>
# Copyright (C) 2019  Alec Plumb <alec@etherwalker.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging


######################################################################
# Input source
######################################################################

# A digital input read from a GPIO pin (polled by the MCU "buttons"
# code) or from an ADC pin with an 'analog_range' threshold.  Every
# input can be queried with QUERY_INPUT INPUT="<config section name>".
class DigitalInput:
    def __init__(self, config, pin_option='pin', debounce=True):
        self.printer = config.get_printer()
        self.section = config.get_name()
        self.state = 0
        self.callbacks = []
        pin = config.get(pin_option)
        buttons = self.printer.load_object(config, 'buttons')
        if config.get('analog_range', None) is None:
            if debounce:
                buttons.register_debounce_button(pin, self._note_state, config)
            else:
                buttons.register_buttons([pin], self._note_state)
        else:
            amin, amax = config.getfloatlist('analog_range', count=2)
            pullup = config.getfloat('analog_pullup_resistor', 4700., above=0.)
            if debounce:
                buttons.register_debounce_adc_button(pin, amin, amax, pullup,
                                                     self._note_state, config)
            else:
                buttons.register_adc_button(pin, amin, amax, pullup,
                                            self._note_state)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_mux_command("QUERY_INPUT", "INPUT", self.section,
                                   self.cmd_QUERY_INPUT,
                                   desc=self.cmd_QUERY_INPUT_help)
    # Register callback(eventtime, state) for every state change
    def add_callback(self, callback):
        self.callbacks.append(callback)
    def get_state(self):
        return self.state
    def _note_state(self, eventtime, state):
        self.state = state
        for cb in self.callbacks:
            cb(eventtime, state)
    cmd_QUERY_INPUT_help = "Report the state of a digital input"
    def cmd_QUERY_INPUT(self, gcmd):
        gcmd.respond_info("%s: %s" % (self.section,
                                      "TRIGGERED" if self.state else "open"))


######################################################################
# Action policy: run G-Code on press and release
######################################################################

class ActionPolicy:
    def __init__(self, config, press_option='press_gcode',
                 release_option='release_gcode'):
        self.printer = config.get_printer()
        gcode_macro = self.printer.load_object(config, 'gcode_macro')
        self.press_template = gcode_macro.load_template(config, press_option)
        self.release_template = gcode_macro.load_template(config,
                                                          release_option, '')
        self.gcode = self.printer.lookup_object('gcode')
    def note_state(self, eventtime, state):
        template = self.press_template
        if not state:
            template = self.release_template
        try:
            commands = template.render()
            if not commands.strip():
                return
            self.gcode.run_script_request(commands)
        except:
            logging.exception("Script running error")


######################################################################
# Runout policy: pause on filament runout, run G-Code on insert
######################################################################

class RunoutPolicy:
    def __init__(self, config):
        self.name = config.get_name().split()[-1]
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        # Read config
        self.runout_pause = config.getboolean('pause_on_runout', True)
        if self.runout_pause:
            self.printer.load_object(config, 'pause_resume')
        self.runout_gcode = self.insert_gcode = None
        gcode_macro = self.printer.load_object(config, 'gcode_macro')
        if self.runout_pause or config.get('runout_gcode', None) is not None:
            self.runout_gcode = gcode_macro.load_template(
                config, 'runout_gcode', '')
        if config.get('insert_gcode', None) is not None:
            self.insert_gcode = gcode_macro.load_template(
                config, 'insert_gcode')
        self.pause_delay = config.getfloat('pause_delay', .5, above=.0)
        self.event_delay = config.getfloat('event_delay', 3., minval=.0)
        # Also run insert_gcode while the printer is busy ("Printing")
        self.insert_while_printing = config.getboolean(
            'insert_while_printing', False)
        self.insert_during_print = False
        # Internal state
        self.min_event_systime = self.reactor.NEVER
        self.filament_present = False
        self.sensor_enabled = True
        # Register commands and event handlers
        self.printer.register_event_handler("klippy:ready", self._handle_ready)
        self.gcode.register_mux_command(
            "QUERY_FILAMENT_SENSOR", "SENSOR", self.name,
            self.cmd_QUERY_FILAMENT_SENSOR,
            desc=self.cmd_QUERY_FILAMENT_SENSOR_help)
        self.gcode.register_mux_command(
            "SET_FILAMENT_SENSOR", "SENSOR", self.name,
            self.cmd_SET_FILAMENT_SENSOR,
            desc=self.cmd_SET_FILAMENT_SENSOR_help)
    def _handle_ready(self):
        self.min_event_systime = self.reactor.monotonic() + 2.
    def _runout_event_handler(self, eventtime):
        # Pausing from inside an event requires that the pause portion
        # of pause_resume execute immediately.
        pause_prefix = ""
        if self.runout_pause:
            pause_resume = self.printer.lookup_object('pause_resume')
            pause_resume.send_pause_command()
            pause_prefix = "PAUSE\n"
            self.printer.get_reactor().pause(eventtime + self.pause_delay)
        self._exec_gcode(pause_prefix, self.runout_gcode)
    def _insert_event_handler(self, eventtime):
        # While printing, don't wait for the moves to finish (that would
        # stall the print)
        self._exec_gcode("", self.insert_gcode,
                         wait=not self.insert_during_print)
    def _exec_gcode(self, prefix, template, wait=True):
        try:
            script = prefix + template.render()
            if wait:
                script += "\nM400"
            self.gcode.run_script(script)
        except Exception:
            logging.exception("Script running error")
        self.min_event_systime = self.reactor.monotonic() + self.event_delay
    def note_filament_present(self, eventtime, is_filament_present):
        if is_filament_present == self.filament_present:
            return
        self.filament_present = is_filament_present

        if eventtime < self.min_event_systime or not self.sensor_enabled:
            # do not process during the initialization time, duplicates,
            # during the event delay time, while an event is running, or
            # when the sensor is disabled
            return
        # Determine "printing" status
        now = self.reactor.monotonic()
        idle_timeout = self.printer.lookup_object("idle_timeout")
        is_printing = idle_timeout.get_status(now)["state"] == "Printing"
        # Perform filament action associated with status change (if any)
        if is_filament_present:
            if ((not is_printing or self.insert_while_printing)
                    and self.insert_gcode is not None):
                # insert detected
                self.min_event_systime = self.reactor.NEVER
                self.insert_during_print = is_printing
                logging.info(
                    "Filament Sensor %s: insert event detected%s, Time %.2f"
                    % (self.name, " (while printing)" if is_printing else "",
                       now))
                self.reactor.register_callback(self._insert_event_handler)
        elif is_printing and self.runout_gcode is not None:
            # runout detected
            self.min_event_systime = self.reactor.NEVER
            logging.info(
                "Filament Sensor %s: runout event detected, Time %.2f" %
                (self.name, now))
            self.reactor.register_callback(self._runout_event_handler)
    def get_status(self, eventtime):
        return {
            "filament_detected": bool(self.filament_present),
            "enabled": bool(self.sensor_enabled)}
    cmd_QUERY_FILAMENT_SENSOR_help = "Query the status of the Filament Sensor"
    def cmd_QUERY_FILAMENT_SENSOR(self, gcmd):
        if self.filament_present:
            msg = "Filament Sensor %s: filament detected" % (self.name)
        else:
            msg = "Filament Sensor %s: filament not detected" % (self.name)
        gcmd.respond_info(msg)
    cmd_SET_FILAMENT_SENSOR_help = "Sets the filament sensor on/off"
    def cmd_SET_FILAMENT_SENSOR(self, gcmd):
        self.sensor_enabled = gcmd.get_int("ENABLE", 1)
