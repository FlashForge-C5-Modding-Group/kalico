import json

import klippy_testing as kt
import pytest

from klippy import mcu as mcu_mod
from klippy import pins

CONFIG = """
[mcu]
serial: /dev/null

[mcu feeder]
serial: /dev/null
"""


class _Printer(kt.PrinterShim):
    def get_reactor(self):
        return self.lookup_object("gcode").reactor

    def register_event_handler(self, event, callback):
        pass

    def load_object(self, config, section):
        pass


def _identify(tmp_path, options="", app="Klipper"):
    """Load both mcus from a config file and identify them.

    The options are added to [mcu feeder]. Returns the printer.
    """
    config_file = tmp_path / "printer.cfg"
    config_file.write_text(CONFIG + options)
    with _Printer({"config_file": str(config_file)}) as printer:
        config = printer.load_config()
        pins.add_printer_objects(config)
        mcu_mod.add_printer_objects(config)
        printer.lookup_object("configfile").check_unused_options(config, True)
        identify_data = json.dumps(
            {
                "commands": {},
                "responses": {},
                "app": app,
                "version": "v1.2.3",
                "config": {"CLOCK_FREQ": 1000000, "STATS_SUMSQ_BASE": 256},
            }
        ).encode()
        for name in ("mcu", "mcu feeder"):
            mcu = printer.lookup_object(name)
            msgparser = mcu._serial.get_msgparser()
            msgparser.process_identify(identify_data, decompress=False)
            mcu._stats_helper._mcu_identify()
    return printer


def _warnings(printer):
    status = printer.lookup_object("configfile").get_status(0.0)
    return [w["message"] for w in status["warnings"]]


@pytest.mark.parametrize("app", ["Klipper", "Danger-Klipper"])
@pytest.mark.parametrize("options", ["", "ignore_reflash_warning: False\n"])
def test_reflash_warning_is_shown_by_default(tmp_path, options, app):
    main, feeder = _warnings(_identify(tmp_path, options, app))
    assert main.startswith(
        f"MCU 'mcu' currently has firmware compiled for {app}"
    )
    assert feeder.startswith(
        f"MCU 'feeder' currently has firmware compiled for {app}"
    )


@pytest.mark.parametrize("app", ["Klipper", "Danger-Klipper"])
def test_option_hides_the_warning_for_its_own_mcu_only(tmp_path, app):
    printer = _identify(tmp_path, "ignore_reflash_warning: True\n", app)
    (warning,) = _warnings(printer)
    assert warning.startswith("MCU 'mcu' ")
    # The firmware is still reported in the status
    status = printer.lookup_object("mcu feeder").get_status()
    assert (status["app"], status["mcu_version"]) == (app, "v1.2.3")


def test_option_keeps_the_frequency_warning(tmp_path):
    printer = _identify(tmp_path, "ignore_reflash_warning: True\n", "Kalico")
    assert _warnings(printer) == []
    feeder = printer.lookup_object("mcu feeder")
    feeder.is_fileoutput = lambda: False
    # The mcu clock runs at twice the configured 1Mhz
    feeder._stats_helper._clocksync.get_clock = lambda t: int(t * 2000000)
    feeder._stats_helper._ready()
    assert _warnings(printer) == [
        "MCU 'feeder' configured for 1Mhz but running at 2Mhz!"
    ]
