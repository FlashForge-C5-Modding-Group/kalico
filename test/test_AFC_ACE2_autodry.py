"""The ACE 2 Pro's automatic drying, over simulated hours."""
import importlib.util
import pathlib
import types
import unittest
from unittest import mock

PATH = (pathlib.Path(__file__).resolve().parents[1]
        / "klippy/extras/AFC_ACE2_autodry.py")
SPEC = importlib.util.spec_from_file_location("AFC_ACE2_autodry", PATH)
autodry = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(autodry)
MINUTE, HOUR = 60., 3600.


class AutoDryTest(unittest.TestCase):
    def setUp(self):
        self.now, self.humidity, self.ends = 1000., 30, None
        self.printing = self.paused = False
        self.saved = types.SimpleNamespace(allVariables={})
        ace = mock.Mock(connected=True)
        ace.start_drying.side_effect = (
            lambda temp, fan, minutes: setattr(self, "ends", self.now + minutes * 60))
        self.slots = [{"status": "ready"}, {"status": "empty"}]
        self.unit = types.SimpleNamespace(
            name="ACE_1", _ace=ace, _hw_status_time=self.now, logger=mock.Mock(),
            gcode=mock.Mock(), max_dryer_temperature=70.,
            _DRYER_IDLE=("", "stop"), _operation_active=False,
            _slot_map={"lane1": 0, "lane2": 1},
            lanes={"lane1": types.SimpleNamespace(material="PETG"),
                   "lane2": types.SimpleNamespace(material="PLA")},
            _box_climate=lambda: (25., self.humidity),
            printer=mock.Mock(), afc=mock.Mock())
        self.unit.printer.lookup_object.side_effect = lambda *a: self.saved
        self.unit.afc.function.is_printing.side_effect = lambda: self.printing
        self.unit.afc.function.is_paused.side_effect = lambda: self.paused
        self.unit.afc.reactor.monotonic.side_effect = lambda: self.now
        self.start = ace.start_drying
        self.dry = self.make(auto_dry=True)

    def make(self, **options):
        config = mock.Mock()
        for get in ("getboolean", "getint", "getfloat"):
            getattr(config, get).side_effect = (
                lambda key, default, **kw: options.get(key, default))
        return autodry.ACE2AutoDry(self.unit, config)

    def run_for(self, seconds, fresh=True):
        end = self.now + seconds
        while self.now < end:
            self.now += autodry.TICK
            drying = self.ends is not None and self.now < self.ends
            self.unit._cached_hw_status = {
                "status": "ready", "slots": self.slots,
                "dryer_status": {"status": "drying" if drying else "stop"}}
            if fresh:
                self.unit._hw_status_time = self.now
            self.dry._tick(self.now)

    def test_starts_only_after_it_stayed_humid(self):
        self.humidity = 55
        self.run_for(9 * MINUTE)
        self.start.assert_not_called()
        self.humidity = 30      # the lid was open
        self.run_for(MINUTE)
        self.humidity = 55
        self.run_for(9 * MINUTE)
        self.start.assert_not_called()
        self.run_for(3 * MINUTE)
        self.start.assert_called_once_with(65., 7000, 240.)
        self.assertEqual(self.dry.state, "drying")

    def test_off_never_starts(self):
        self.dry, self.humidity = self.make(), 80
        self.run_for(3 * HOUR)
        self.start.assert_not_called()

    def test_rests_then_gives_up_when_it_stays_humid(self):
        self.humidity = 60
        self.run_for(4 * HOUR + 2 * HOUR + 5 * MINUTE)
        self.assertEqual(self.start.call_count, 1)
        self.run_for(48 * HOUR)
        self.assertEqual(self.start.call_count, autodry.MOST_TRIES)
        self.assertEqual(self.dry.state, "gave_up")
        self.unit.logger.warning.assert_called_once()
        self.humidity = 30      # new desiccant
        self.run_for(HOUR)
        self.humidity = 60
        self.run_for(HOUR)
        self.assertEqual(self.start.call_count, autodry.MOST_TRIES + 1)

    def test_a_dryer_stopped_by_hand_stays_off_for_the_rest(self):
        self.humidity = 60
        self.run_for(15 * MINUTE)
        self.assertEqual(self.start.call_count, 1)
        self.ends = self.now
        self.run_for(1.9 * HOUR)
        self.assertEqual(self.start.call_count, 1)

    def test_waits_for_prints_and_for_the_ace(self):
        self.humidity = 60
        for name, state in (("printing", "printing"), ("paused", "printing")):
            setattr(self, name, True)
            self.run_for(HOUR)
            self.assertEqual(self.dry.state, state)
            setattr(self, name, False)
        self.unit._operation_active = True
        self.run_for(HOUR)
        self.assertEqual(self.dry.state, "busy")
        self.start.assert_not_called()
        self.unit._operation_active = False
        self.run_for(MINUTE)
        self.start.assert_called_once()

    def test_no_fresh_reading_or_no_filament_never_heats(self):
        self.humidity = 60
        self.run_for(MINUTE)
        self.run_for(HOUR, fresh=False)
        self.assertEqual(self.dry.state, "no_reading")
        self.humidity = 0
        self.run_for(HOUR)
        self.assertEqual(self.dry.state, "no_reading")
        self.humidity, self.slots = 60, [{"status": "empty"}] * 2
        self.run_for(HOUR)
        self.assertEqual(self.dry.state, "empty")
        self.start.assert_not_called()

    def test_the_most_delicate_spool_sets_the_temperature(self):
        lanes = self.unit.lanes
        for first, second, option, want in (
                ("ASA-CF", None, None, 70.), ("ASA-CF", "PLA+", None, 50.),
                ("PA6-CF", "", None, 45.), ("PETG", None, 80., 70.),
                ("PLA-CF", "ABS", 70., 55.), ("", None, 60., 60.), ("PLA", None, 45., 45.),
                ("ABS", None, 55., 55.)):
            lanes["lane1"].material = first
            lanes["lane2"].material = second
            self.slots = [{"status": "ready"},
                          {"status": "empty" if second is None else "ready"}]
            self.unit._cached_hw_status = {"slots": self.slots}
            self.dry.temperature = option
            self.assertEqual(self.dry.target(), want, (first, second, option))

    def test_choice_is_saved_and_read_back(self):
        gcmd = mock.Mock()
        gcmd.get_int.side_effect = lambda key, *a, **k: {"ENABLE": 1, "HUMIDITY": 35, "TEMP": 60}[key]
        self.dry = self.make()
        self.dry.cmd(gcmd)
        self.unit.gcode.run_script_from_command.assert_called_once_with(
            'SAVE_VARIABLE VARIABLE=auto_dry_ace_1 VALUE="[1, 35, 60]"')
        for value, want in (([1, 35], (True, 35, None)), ([1, 35, 60], (True, 35, 60)), ([0, 35, 0], (False, 35, None)),
                            ([1, 35, 7], (True, 35, None)), ("rubbish", (False, 40, None)), ([1, 500, 50], (False, 40, None))):
            self.saved.allVariables = {"auto_dry_ace_1": value}
            other = self.make()
            other._ready()
            self.assertEqual((other.enabled, other.humidity, other.temperature), want)


if __name__ == "__main__":
    unittest.main()
