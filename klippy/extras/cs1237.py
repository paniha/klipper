# Chipsea CS1237 support
#
# Copyright (C) 2026  Xiaoyue Cui <2508041672@qq.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from . import load_cell_adc


class CS1237(load_cell_adc.LoadCellADC):
    def __init__(self, config):
        printer = config.get_printer()

        rate_options = {'10': 0, '40': 1, '640': 2, '1280': 3}
        gain_options = {'1': 0, '2': 1, '64': 2, '128': 3}
        sps = config.getchoice('sample_rate',
                               {key: int(key) for key in rate_options},
                               default='640')
        rate = config.getchoice('sample_rate', rate_options, default='640')
        gain = config.getchoice('gain', gain_options, default='128')
        self.reference_output = config.getboolean('reference_output', True)
        ref_off = 0 if self.reference_output else 1
        self.chip_config = (ref_off << 6) | (rate << 4) | (gain << 2)

        dout_pin_name = config.get('dout_pin')
        sclk_pin_name = config.get('sclk_pin')
        ppins = printer.lookup_object('pins')
        dout_ppin = ppins.lookup_pin(dout_pin_name)
        sclk_ppin = ppins.lookup_pin(sclk_pin_name)
        mcu = dout_ppin['chip']
        if sclk_ppin['chip'] is not mcu:
            raise config.error("CS1237 config error: All pins must be "
                               "connected to the same MCU")
        self.dout_pin = dout_ppin['pin']
        self.sclk_pin = sclk_ppin['pin']
        load_cell_adc.LoadCellADC.__init__(self, config, mcu, sps,
                                           "cs1237", "cs1237")
        self._setup_mcu_commands(
            "config_cs1237 oid=%d config=%d dout_pin=%s sclk_pin=%s"
            % (self.oid, self.chip_config, self.dout_pin, self.sclk_pin))


CS1237_SENSOR_TYPE = {'cs1237': CS1237}
