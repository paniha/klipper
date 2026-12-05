# Support for executing gcode when a hardware button is pressed or released.
#
# Copyright (C) 2019 Alec Plumb <alec@etherwalker.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import digital_input

# [gcode_button] is a digital input with a G-Code action policy
class GCodeButton:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split(' ')[-1]
        self.input = digital_input.DigitalInput(config)
        self.action = digital_input.ActionPolicy(config)
        self.input.add_callback(self.action.note_state)
        gcode = self.printer.lookup_object('gcode')
        gcode.register_mux_command("QUERY_BUTTON", "BUTTON", self.name,
                                   self.cmd_QUERY_BUTTON,
                                   desc=self.cmd_QUERY_BUTTON_help)

    cmd_QUERY_BUTTON_help = "Report on the state of a button"
    def cmd_QUERY_BUTTON(self, gcmd):
        gcmd.respond_info(self.name + ": " + self.get_status()['state'])

    def get_status(self, eventtime=None):
        if self.input.get_state():
            return {'state': "PRESSED"}
        return {'state': "RELEASED"}

def load_config_prefix(config):
    return GCodeButton(config)
