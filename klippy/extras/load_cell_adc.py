# Shared support for 24-bit ADC chips used with load cells
#
# Copyright (C) 2024-2026  Gareth Farrington <gareth@waves.ky>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
from . import bulk_sensor

UPDATE_INTERVAL = 0.10

# Each chip's MCU code follows the same command naming: config_<prefix>,
# query_<prefix>, query_<prefix>_status, <prefix>_attach_trigger_analog
# and an "<prefix>_error:" enumeration.  Samples are signed 24-bit
# counts sent as 32-bit values; a top byte other than 0x00 or 0xff
# carries an error code instead of a sample.
class LoadCellADC:
    def __init__(self, config, mcu, sps, sensor_type, cmd_prefix):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.mcu = mcu
        self.sps = sps
        self.sensor_type = sensor_type
        self.cmd_prefix = cmd_prefix
        self.oid = mcu.create_oid()
        self.last_error_count = 0
        self.consecutive_fails = 0
        self._sensor_errors = {}
        self.query_cmd = None
        # Clock tracking
        chip_smooth = sps * UPDATE_INTERVAL * 2
        self.ffreader = bulk_sensor.FixedFreqReader(mcu, chip_smooth, "<i")
        # Process messages in batches
        self.batch_bulk = bulk_sensor.BatchBulkHelper(
            self.printer, self._process_batch, self._start_measurements,
            self._finish_measurements, UPDATE_INTERVAL)
    # Called by the chip driver once its config command is known
    def _setup_mcu_commands(self, config_cmd):
        self.mcu.add_config_cmd(config_cmd)
        self.mcu.add_config_cmd("query_%s oid=%d rest_ticks=0"
                                % (self.cmd_prefix, self.oid), on_restart=True)
        self.mcu.register_config_callback(self._build_config)
    def _get_command_queue(self):
        return self.mcu.alloc_command_queue()
    def _build_config(self):
        cmd_queue = self._get_command_queue()
        self.query_cmd = self.mcu.lookup_command(
            "query_%s oid=%%c rest_ticks=%%u" % (self.cmd_prefix,),
            cq=cmd_queue)
        self.ffreader.setup_query_command(
            "query_%s_status oid=%%c" % (self.cmd_prefix,),
            oid=self.oid, cq=cmd_queue)
        errors = self.mcu.get_enumerations().get(
            "%s_error:" % (self.cmd_prefix,), {})
        self._sensor_errors = {v: k for k, v in errors.items()}
    def setup_trigger_analog(self, trigger_analog_oid):
        self.mcu.add_config_cmd(
            "%s_attach_trigger_analog oid=%d trigger_analog_oid=%d"
            % (self.cmd_prefix, self.oid, trigger_analog_oid), is_init=True)
    # Sensor interface used by load_cell and load_cell_probe
    def get_mcu(self):
        return self.mcu
    def get_samples_per_second(self):
        return self.sps
    def get_status(self, eventtime):
        return {
            'errors': self.last_error_count,
            'overflows': self.ffreader.get_last_overflows(),
            'sample_rate': self.get_samples_per_second(),
        }
    def lookup_sensor_error(self, error_code):
        return self._sensor_errors.get(
            error_code, "Unknown %s error %d" % (self.sensor_type, error_code))
    # Minimum and maximum raw value, used to detect a saturated reading
    def get_range(self):
        return -0x800000, 0x7FFFFF
    def add_client(self, callback):
        self.batch_bulk.add_client(callback)
    # Measurement decoding
    def _convert_samples(self, samples):
        adc_factor = 1. / (1 << 23)
        count = 0
        for ptime, val in samples:
            top_byte = (val >> 24) & 0xFF
            if top_byte != 0x00 and top_byte != 0xFF:
                self.last_error_count += 1
                logging.error("'%s' sample error: %s"
                              % (self.name, self.lookup_sensor_error(top_byte)))
                continue
            samples[count] = (round(ptime, 6), val, round(val * adc_factor, 9))
            count += 1
        del samples[count:]
    # Start, stop, and process message batches
    def _start_chip(self):
        # Hook for drivers that must reset or configure the chip first
        pass
    def _start_measurements(self):
        self.last_error_count = 0
        self.consecutive_fails = 0
        self._start_chip()
        # Start bulk reading
        rest_ticks = self.mcu.seconds_to_clock(1. / (10. * self.sps))
        self.query_cmd.send([self.oid, rest_ticks])
        logging.info("%s starting '%s' measurements",
                     self.sensor_type, self.name)
        # Initialize clock tracking
        self.ffreader.note_start()
    def _finish_measurements(self):
        # Don't use serial connection after shutdown
        if self.printer.is_shutdown():
            return
        # Halt bulk reading
        self.query_cmd.send_wait_ack([self.oid, 0])
        self.ffreader.note_end()
        logging.info("%s finished '%s' measurements",
                     self.sensor_type, self.name)
    def _process_batch(self, eventtime):
        samples = self.ffreader.pull_samples()
        self._convert_samples(samples)
        return {'data': samples, 'errors': self.last_error_count,
                'overflows': self.ffreader.get_last_overflows()}
