"""The AFC_ACE2K unit: ACE_CALIBRATE, and tubes of other lengths."""

from __future__ import annotations

import logging
import types
import unittest

import test_AFC_ACE2K as base  # first: it finds and prepares Kalico
from extras.AFC import State
from fake_ace2k import DRIVE_MM
from test_AFC_ACE2K import IN_HEAD, saved_lane

PLA_TEMP = 210.0


class CalibrateTest(base.Ace2kTest):
    def begin(self, *in_head: int, waiting=()):
        """Start with these lanes in their heads, and these at their switch."""

        def setup(ace) -> None:
            for n in (*in_head, *waiting):
                fake = ace.fake_lanes[n - 1]
                fake.spool_in()
                fake.tip_mm = fake.switch_mm + 5.0
                if n in in_head:
                    fake.tip_mm = fake.nozzle_mm
                fake.scale_source = "default"

        lanes = {f"lane{n}": IN_HEAD for n in in_head}
        lanes |= {f"lane{n}": saved_lane() for n in waiting}
        m = self.start(lanes, setup)
        # What ace2k and the printer's macros do is seen from here
        self.cal_error: str | None = None
        self.calibrated: list[int] = []
        self.alarms: list[bool] = []  # the wheel's, while it calibrates
        self.docked: list[tuple[int, float]] = []  # the head, and its target
        gcode = m.objects["gcode"]
        gcode.register_command("ACEK_CALIBRATE_ENCODER", self._calibrate)
        gcode.register_command("_ACE_AUTOLOAD_DOCK", self._dock)
        for slot in range(4):
            changer = types.SimpleNamespace(tool_swap=self._select)
            m.head(slot).tc_unit_obj = changer
        return m

    def _select(self, lane, **kwargs) -> None:
        self.m.mounted, self.m.at_bucket = lane.index - 1, False

    def _calibrate(self, gcmd) -> None:
        m, n = self.m, gcmd.get_int("LANE")
        self.assertEqual(gcmd.get_int("AUTO"), 1)
        self.assertEqual(m.mounted, n - 1)
        self.assertTrue(m.at_bucket)
        temp = m.extruders[m.mounted].heater.now()
        self.assertAlmostEqual(temp, PLA_TEMP, delta=2.0)
        self.alarms.append(m.wheel(n - 1).runout_helper.sensor_enabled)
        self.calibrated.append(n)
        if self.cal_error:
            raise gcmd.error(self.cal_error)

    def _dock(self, gcmd) -> None:
        heater = self.m.extruders[self.m.mounted].heater
        self.docked.append((self.m.mounted, heater.target_temp))

    def calibrate(self, which: int | str, **kwargs) -> None:
        self.do(f"ACE_CALIBRATE LANE={which} CONFIRM=1", 1500.0, **kwargs)

    def assertAllCold(self) -> None:
        for head in self.m.extruders:
            self.assertEqual(head.heater.target_temp, 0.0)
        self.assertEqual(self.m.afc.current_state, State.IDLE)

    def assertCalibrated(self, *lanes: int) -> None:
        self.assertEqual(self.calibrated, list(lanes))
        # Hot, or the macro would not know how far to cool it
        self.assertEqual(self.docked, [(n - 1, PLA_TEMP) for n in lanes])
        self.assertAllCold()

    def test_it_asks_first(self):
        m = self.begin(1)
        self.do("ACE_CALIBRATE LANE=1")
        self.assertSaid("prompt_show")
        self.assertSaid("Start|ACE_CALIBRATE LANE=1 CONFIRM=1|primary")
        self.assertEqual((self.calibrated, m.temps), ([], []))
        self.assertAllCold()

    def test_in_the_head(self):
        for name in (1, "lane1"):
            with self.subTest(name):
                self.begin(1)
                self.calibrate(name)
                self.assertCalibrated(1)
                self.assertSaid("Run SAVE_CONFIG to keep it")
                self.assertEqual(self.fed(), [])  # it was loaded already
                self.assertEqual(self.alarms, [False])
                alarm = self.m.wheel(0).runout_helper
                self.assertTrue(alarm.sensor_enabled)

    def test_a_spool_that_says_too_cold(self):
        self.begin(1)
        self.lane().extruder_temp = 190.0
        self.calibrate(1)
        self.assertCalibrated(1)

    def test_a_head_still_hot_from_another_material(self):
        """It calibrates at the temperature of this lane's filament."""
        self.begin(1)
        self.m.extruders[0].heater.set(260.0)
        self.run_for(60.0)
        self.calibrate(1)
        self.assertCalibrated(1)

    def test_all(self):
        """One after the other, and one hot head at a time. It loads what is
        not in its head."""
        m = self.begin(1, 3, waiting=[2, 4])
        self.calibrate("all")
        self.assertCalibrated(1, 2, 3, 4)
        self.assertTrue(self.lane(2).tool_loaded)
        self.assertEqual(m.most_hot, 1)
        self.assertSaid("Run SAVE_CONFIG to keep it")

    def test_all_stops_before_the_first_if_one_can_not(self):
        self.begin(1, 2, 3)
        self.calibrate("ALL", error="lane4: its slot is empty")
        self.assertEqual(self.calibrated, [])

    def test_all_stops_at_a_failure(self):
        m = self.begin(1, 2, 3, 4)
        self.cal_error = "aborted, nothing changed"
        self.calibrate(
            "ALL",
            error="aborted, nothing changed. The heater is off. To try again, "
            "run ACE_CALIBRATE LANE=1.",
        )
        self.assertEqual(self.calibrated, [1])
        self.assertSaid("Run SAVE_CONFIG", 0)
        self.assertAllCold()
        self.assertTrue(m.wheel(0).runout_helper.sensor_enabled)
        self.assertTrue(self.lane().tool_loaded)
        self.assertFollows(1, 2, 3, 4)
        self.cal_error = None
        self.calibrated.clear()
        self.calibrate(1)
        self.assertCalibrated(1)

    def test_a_load_that_fails(self):
        m = self.begin(waiting=[1])
        self.calibrate(
            1,
            when=lambda: self.fake.run,
            then=m.ace.link_down,
            error="wasn't loaded into its head",
        )
        self.assertEqual(self.calibrated, [])
        self.assertAllCold()
        m.ace.link_up()
        self.run_for(3.0)
        self.calibrate(1)
        self.assertCalibrated(1)

    def test_refused(self):
        def printing(m) -> None:
            m.print_state = "printing"

        def paused(m) -> None:
            m.print_state = "paused"

        def away(m) -> None:
            m.ace.link_down()

        def no_material(m) -> None:
            self.lane().material = ""

        def ran_out(m) -> None:
            self.run_out(fed_out=False)

        def new_spool_behind_the_old_end(m) -> None:
            self.run_out(fed_out=False)
            self.fake.filled = True
            self.run_for(3.0)

        for prepare, error in (
            (printing, "not during a print"),
            (paused, "not during a print"),
            (away, "not connected"),
            (no_material, "set its spool or its material first"),
            (ran_out, "its slot is empty"),
            (new_spool_behind_the_old_end, "the end of an old spool"),
        ):
            with self.subTest(prepare.__name__):
                prepare(self.begin(1))
                self.do("ACE_CALIBRATE LANE=1", error=error)
                self.assertSaid("prompt_show", 0)
                self.calibrate(1, error=error)
                self.assertEqual(self.calibrated, [])
        self.begin()
        self.do("ACE_CALIBRATE", error="missing LANE")
        for bad in ("0", "5", "lane5"):
            self.calibrate(bad, error="has no lane")
        self.put_in(1)
        self.run_for(5.0)
        self.calibrate(1, error="still being pulled in")

    def test_reminder(self):
        m = self.begin(1, waiting=[2])
        self.assertSaid("Not calibrated yet", 2)
        self.assertSaid("ACE_CALIBRATE LANE=2")
        for fake in m.ace.fake_lanes:
            fake.scale_source = "config"
        m.console.clear()
        self.do("PREP", 20.0)
        self.assertSaid("Not calibrated yet", 0)


class TubeTest(base.Ace2kTest):
    """No tube is measured, so a load must work with all of them."""

    def test_round(self):
        """In, its tag again, into the head and back, and never out."""
        for switch_mm, unit in (
            (807.0, ""),
            (912.0, ""),
            (1012.0, ""),
            (560.0, "tube_length: 560"),
            (1500.0, "tube_length: 1400"),
        ):
            with self.subTest(switch_mm):
                self.start(unit=unit)
                fake = self.put_in()
                fake.switch_mm = switch_mm
                fake.gears_mm = switch_mm + 705.0
                fake.nozzle_mm = fake.gears_mm + 72.0
                self.goes_round(fake)

    def goes_round(self, fake) -> None:
        lowest = []

        def watch(eventtime: float) -> float:
            if self.mode() == "rollback":
                lowest.append(fake.tip_mm)
            return eventtime + 0.05

        self.m.reactor.register_timer(watch, self.m.reactor.NOW)
        self.run_for(60.0)
        self.assertTrue(self.m.head(0).tool_start_state)
        self.do("ACE_READ_TAG LANE=1")
        self.assertTrue(self.m.head(0).tool_start_state)
        self.load()
        self.assertLoaded()
        self.unload()
        self.assertFalse(self.lane().tool_loaded)
        self.assertTrue(self.lane().prep_state and fake.filled)
        self.assertLess(fake.tip_mm, fake.switch_mm)
        self.assertGreater(min(lowest), DRIVE_MM)
        self.load()
        self.assertLoaded()

    def test_a_long_one_without_the_setting(self):
        self.start()
        self.put_in().switch_mm = 1500.0
        self.run_for(60.0)
        self.assertSaid("did not get to the head's switch")
        self.assertSaid("to tube_length, now 912")
        self.assertAlmostEqual(self.fake.tip_mm, 1062.0, delta=1.0)
        self.assertEqual(self.unit.inserts.running, set())


if __name__ == "__main__":
    logging.disable(logging.CRITICAL)
    unittest.main(warnings="ignore")
