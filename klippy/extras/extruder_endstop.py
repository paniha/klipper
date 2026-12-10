# Endstops for homing extruder steppers
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from kinematics import extruder

# An endstop that extruder steppers can home to (with HOME_EXTRUDER or
# MANUAL_STEPPER ... STOP_ON_ENDSTOP).  Any extruder stepper may be
# synced to the stepper being homed, so the endstop must be able to stop
# each of them: the steppers that move are attached for the homing move
# only, and the endstop serves one homing move at a time.
class ExtruderEndstop:
    def __init__(self, printer, name, mcu_endstop, endstop_name):
        self.printer = printer
        self.name = name
        self.mcu_endstop = mcu_endstop
        self.endstop_name = endstop_name
        self.busy = False
        self.saved_steppers = []
    def get_endstops(self):
        return [(self.mcu_endstop, self.endstop_name)]
    def attach(self, steppers):
        if self.busy:
            raise self.printer.command_error(
                "Endstop '%s' is in use by another homing move"
                % (self.name,))
        mcu_endstop = self.mcu_endstop
        self.saved_steppers = mcu_endstop.get_steppers()
        for s in self.saved_steppers:
            mcu_endstop.remove_stepper(s)
        try:
            for s in steppers:
                mcu_endstop.add_stepper(s)
        except:
            self._restore()
            raise
        self.busy = True
    def _restore(self):
        mcu_endstop = self.mcu_endstop
        for s in mcu_endstop.get_steppers():
            mcu_endstop.remove_stepper(s)
        for s in self.saved_steppers:
            mcu_endstop.add_stepper(s)
        self.saved_steppers = []
    def detach(self):
        self._restore()
        self.busy = False

# The endstops for extruder homing, by name: the endstop_pin of an
# [extruder], [extruder_stepper] or [manual_stepper], or an
# [extruder_endstop] switch
class PrinterExtruderEndstops:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.endstops = {}
        self.printer.register_event_handler("klippy:mcu_identify",
                                            self._handle_mcu_identify)
    def add_endstop(self, config, name, mcu_endstop, endstop_name):
        if not hasattr(mcu_endstop, 'prepare_stepper'):
            raise config.error(
                "The endstop in section '%s' can not be used to home"
                " extruder steppers" % (config.get_name(),))
        if name in self.endstops:
            raise config.error(
                "Section '%s': there is already an extruder endstop named"
                " '%s'" % (config.get_name(), name))
        endstop = ExtruderEndstop(self.printer, name, mcu_endstop,
                                  endstop_name)
        self.endstops[name] = endstop
        return endstop
    def lookup_endstop(self, name):
        endstop = self.endstops.get(name)
        if endstop is None:
            raise self.printer.command_error(
                "Unknown extruder endstop '%s'" % (name,))
        return endstop
    def _handle_mcu_identify(self):
        # The trigger sync object for each mcu with an extruder stepper
        # must exist before the mcus are configured
        steppers = [es.stepper
                    for es in extruder.lookup_extruder_steppers(self.printer)]
        for endstop in self.endstops.values():
            for s in steppers:
                endstop.mcu_endstop.prepare_stepper(s)

# A stand-alone switch for extruder homing
class ExtruderEndstopSwitch:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        ppins = self.printer.lookup_object('pins')
        mcu_endstop = ppins.setup_pin('endstop', config.get('endstop_pin'))
        query_endstops = self.printer.load_object(config, 'query_endstops')
        query_endstops.register_endstop(mcu_endstop, config.get_name())
        registry = self.printer.load_object(config, 'extruder_endstop')
        registry.add_endstop(config, self.name, mcu_endstop,
                             config.get_name())
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
    def _handle_connect(self):
        for es in extruder.lookup_extruder_steppers(self.printer):
            if es.name == self.name:
                raise self.printer.config_error(
                    "[extruder_endstop %s] has the name of an extruder"
                    " stepper, so ENDSTOP=%s would be ambiguous"
                    % (self.name, self.name))

def load_config(config):
    return PrinterExtruderEndstops(config)

def load_config_prefix(config):
    return ExtruderEndstopSwitch(config)
