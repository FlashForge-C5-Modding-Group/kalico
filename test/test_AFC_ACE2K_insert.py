"""The AFC_ACE2K unit: a new spool, and its tag looked up in Spoolman."""

from __future__ import annotations

import logging
import unittest

import test_AFC_ACE2K as base  # first: it finds and prepares Kalico
from extras.ace2k_tags.base import SpoolRecord
from extras.AFC_lane import AFCLaneState
from fake_ace2k import NO_ANSWER, End
from test_AFC_ACE2K import (
    NO_TAG,
    OTHER_TAG,
    TAG,
    patch,
    saved_lane,
)

READ_TAG = "ACE_READ_TAG LANE=1"
UNKNOWN_TAG = "04CCCCCCCCCCCC"  # Spoolman has no spool for it
FROM_TAG = "taken from its tag"


def record(**values) -> dict:
    """What ace2k makes of an Anycubic tag."""
    values = {
        "brand": "Anycubic",
        "material": "PLA",
        "color_rgba": "FF8000FF",
        "weight_g": 1000,
        "hotend_min_c": 190,
        "hotend_max_c": 230,
        "bed_min_c": 50,
        "bed_max_c": 60,
        **values,
    }
    return SpoolRecord("anycubic", UNKNOWN_TAG, **values).as_dict()


class InsertTest(base.Ace2kTest):
    def assertWaits(self, n: int = 1) -> None:
        """At the switch of its head, and not in the head."""
        lane, fake = self.lane(n), self.m.ace.fake_lanes[n - 1]
        self.assertTrue(lane.prep_state and lane.loaded_to_hub)
        self.assertFalse(lane.tool_loaded)
        self.assertEqual(lane.status, AFCLaneState.LOADED)
        self.assertGreaterEqual(fake.tip_mm, fake.switch_mm)
        self.assertLess(fake.tip_mm, fake.switch_mm + 15.0)
        self.assertIsNone(fake.run)
        self.assertEqual(self.unit.inserts.running, set())

    def assertNoSpool(self) -> None:
        lane = self.lane()
        self.assertEqual(
            (lane.spool_id, lane.material, lane.color, lane.weight),
            (None, "", "#000000", 1000),
        )

    def assertSpool(self, spool_id: int, n: int = 1) -> None:
        lane = self.lane(n)
        self.assertEqual((lane.spool_id, lane.weight), (spool_id, 640.0))
        self.assertSaid(f"it is spool {spool_id}")
        self.assertSaid(f"lane{n}: {NO_TAG}", 0)

    def set_heat(self, temp: float) -> None:
        self.m.extruders[0].heater.set(temp)
        self.run_for(60.0)


class SpoolTest(InsertTest):
    def test_with_a_tag(self):
        m = self.start()
        inserted, macro = [], []
        m.register_event_handler("afc:lane_inserted", inserted.append)
        m.objects["gcode"].register_command(
            "AFC_POST_PREP", lambda gcmd: macro.append(gcmd.get("LANE"))
        )
        self.lane().post_prep_macro = "AFC_POST_PREP"
        m.afc.function.check_macro_present = lambda name: True
        send = m.afc.moonraker.send_lane_data
        with patch(m.afc.spool, "set_active_spool") as active:
            self.put_in()
            self.run_for(5.0)
            self.assertNoSpool()  # and not yet
            self.assertEqual(send.call_args[0][0]["value"]["color"], "#000000")
            self.assertSaid(NO_TAG, 0)
            self.run_for(20.0)
        self.assertWaits()
        self.assertSpool(7)
        self.assertEqual(self.modes(), ["load"])  # one pull, and never back
        self.assertEqual(inserted, [self.lane()])
        self.assertEqual(macro, ["lane1"])
        self.assertEqual(m.saved()["lane1"]["spool_id"], 7)
        self.assertEqual(m.extruders[0].heater.target_temp, 0.0)
        active.assert_not_called()  # it isn't in a head
        (asked,) = self.spoolman.asked
        self.assertEqual(asked["path"], "/v1/tag/scan")
        self.assertEqual(asked["request_method"], "POST")
        self.assertTrue(asked["use_v2_response"])
        self.assertEqual(asked["body"]["uid"], TAG)

    def test_power_lost_on_the_way(self):
        """The next start must not pull it in again."""
        m = self.start()
        self.put_in(tag=None)
        self.run_for(5.0)
        saved = m.saved()["lane1"]
        self.assertTrue(saved["loaded_to_hub"])
        self.assertEqual(saved["color"], "#000000")

    def test_without_a_tag(self):
        self.start()
        self.put_in(tag=None)
        self.run_for(30.0)
        self.assertWaits()
        self.assertNoSpool()
        self.assertSaid("run ACE_READ_TAG LANE=1")
        self.assertEqual(self.spoolman.asked, [])
        self.assertEqual(self.modes(), ["load"])

    def test_the_load_from_the_switch_winds_nothing_back(self):
        """Also after a way in that was blocked once."""
        for blocks in (0, 1):
            with self.subTest(blocks=blocks):
                self.start()
                fake = self.put_in()
                fake.block_at_mm, fake.blocks = 500.0, blocks
                self.run_for(40.0)
                self.load()
                self.assertLoaded()
                self.assertEqual(
                    self.modes(),
                    ["load", *["feed"] * (blocks + 2), "assist_both"],
                )

    def test_put_in_while_klipper_was_off(self):
        self.start(setup=lambda ace: ace.fake_lanes[0].spool_in())
        self.run_for(30.0)
        self.assertWaits()

    def test_a_restart_moves_no_waiting_lane(self):
        def setup(ace) -> None:
            fake = ace.fake_lanes[0]
            fake.spool_in()
            fake.tip_mm = 915.0
            fake.uid = TAG  # restored by ace2k

        self.start({"lane1": saved_lane()}, setup)
        self.run_for(30.0)
        self.assertEqual(self.modes(), [])
        self.assertEqual(self.lane().material, "PLA")  # as it was saved
        self.assertEqual(self.spoolman.asked, [])

    def test_after_an_unload_it_parks_in_the_ace(self):
        self.start()
        self.put_in()
        self.run_for(30.0)
        self.load()
        self.lane().material = "PLA"
        self.unload()
        self.run_for(30.0)
        self.assertParked()

    def test_taken_out_and_another_one_in(self):
        self.start()
        self.put_in()
        self.run_for(30.0)
        self.fake.spool_out()
        self.m.set_switch(0, False)
        self.run_for(3.0)
        lane = self.lane()
        self.assertEqual((lane.spool_id, lane.color), (None, ""))
        self.assertFalse(lane.loaded_to_hub)
        self.put_in(tag=OTHER_TAG)
        self.run_for(30.0)
        self.assertWaits()
        self.assertSpool(8)

    def test_not_while_the_old_filament_is_in_the_way(self):
        m = self.start()
        m.set_switch(0, True)
        self.put_in()
        self.run_for(10.0)
        self.assertEqual(self.modes(), [])
        self.assertSaid("the head still has the old filament")
        m.set_switch(0, False)
        self.run_for(30.0)
        self.assertWaits()
        self.assertSpool(7)

    def test_behind_a_spool_that_ran_out(self):
        """The head prints the rest. After its unload the new one goes in."""
        m = self.in_head()
        self.run_out(fed_out=True)
        self.put_in()
        m.set_switch(0, True)
        self.run_for(10.0)
        self.assertEqual(self.modes(), ["assist_both"])
        self.assertTrue(self.lane().tool_loaded)
        self.assertEqual(self.lane().material, "PLA")
        m.set_switch(0, False)
        self.do("UNSET_LANE_LOADED", 10.0)
        self.run_for(30.0)
        self.assertWaits()
        self.assertSpool(7)

    def test_behind_an_old_end_that_the_ace_may_hold(self):
        """What the message says, step by step, brings the new spool in."""
        m = self.in_head()
        self.lane().spool_id = 5
        self.run_out(fed_out=False)
        self.put_in()
        m.set_switch(0, True)
        self.run_for(3.0)
        self.assertSaid("Then eject the lane and put the spool")
        m.set_switch(0, False)
        self.do("UNSET_LANE_LOADED", 10.0)
        self.run_for(3.0)
        self.do("LANE_UNLOAD LANE=lane1")
        self.assertSaid("ejected as soon as", 0)
        self.put_in()
        self.run_for(30.0)
        self.assertWaits()
        self.assertSpool(7)


class TwoSpoolsTest(InsertTest):
    def test_same_reader(self):
        """The second one is held at once, and follows when its tag can be
        read. Together they would spoil each other's tag."""
        for second in (0.0, 4.0):
            with self.subTest(second):
                self.start()
                self.put_in(1)
                self.run_for(second)
                held = self.put_in(2, OTHER_TAG)
                self.run_for(5.0)
                self.assertEqual(held.tip_mm, 40.0)
                self.assertIsNone(held.run)
                self.assertSaid("lane2: the ACE holds")
                self.run_for(35.0)
                for n, modes in ((1, ["load"]), (2, ["feed", "load"])):
                    self.assertWaits(n)
                    self.assertSpool(n + 6, n)
                    self.assertEqual(self.modes(n), modes)

    def test_all_four(self):
        """Two at a time: each reader takes one."""
        self.start()
        self.spoolman.spools = {f"0{n}": n for n in range(1, 5)}
        for n in range(1, 5):
            self.put_in(n, f"0{n}")
        for seconds, lanes in ((20.0, (1, 3)), (25.0, (1, 2, 3, 4))):
            self.run_for(seconds)
            for n in lanes:
                self.assertGreater(self.m.ace.fake_lanes[n - 1].tip_mm, 912.0)
        for n in range(1, 5):
            self.assertWaits(n)
            self.assertSpool(n, n)

    def test_a_grip_that_fails(self):
        """The hand was too slow. The way in works all the same."""
        self.start()
        self.put_in(1)
        self.run_for(2.0)
        self.put_in(2, OTHER_TAG).next_end = End("blocked", after_mm=20.0)
        self.run_for(40.0)
        self.assertWaits(2)
        self.assertSpool(8, 2)
        self.assertSaid("lane2: the ACE holds", 0)
        self.assertCounts(pauses=0)

    def test_two_with_the_same_spool(self):
        """AFC says no to the second one, and says why."""
        self.start()
        self.put_in(1)
        self.put_in(3)
        self.run_for(30.0)
        ids = {self.lane(1).spool_id, self.lane(3).spool_id}
        self.assertEqual(ids, {7, None})
        self.assertSaid("already assigned to a lane")
        self.assertSaid("it is spool 7")

    def test_beside_a_lane_that_prints(self):
        self.in_head(printing=True)
        self.put_in(2, OTHER_TAG)
        self.run_for(30.0)
        self.assertWaits(2)
        self.assertSpool(8, 2)
        self.assertFollows(1)
        self.assertCounts(pauses=0)
        self.assertEqual(self.modes(), ["assist_both"])


class TagTest(InsertTest):
    def test_late(self):
        """ace2k can prove a tag later, with any move of the lane."""
        m = self.start()
        self.put_in().unread = 1
        self.run_for(30.0)
        self.assertSaid(NO_TAG)
        self.assertNoSpool()
        m.ace.tag_read(0, TAG)
        self.run_for(3.0)
        self.assertEqual(self.lane().spool_id, 7)
        self.assertEqual(len(self.spoolman.asked), 1)

    def test_late_in_the_head_that_prints(self):
        m = self.in_head()
        self.unit.inserts.tags.expect(self.lane())
        m.afc.function.get_current_lane = lambda: "lane1"
        m.ace.tag_read(0, TAG)
        with patch(m.afc.spool, "set_active_spool") as active:
            self.run_for(3.0)
        self.assertEqual(m.afc.current, "lane1")
        active.assert_called_once_with(7)

    def test_set_by_hand_wins(self):
        """Before the tag is read, while Spoolman is asked, and after."""
        for wait_s, asked in ((3.0, 0), (20.6, 1), (50.0, 1)):
            with self.subTest(wait_s):
                self.start()
                self.spoolman.answer_s = 12.0
                self.put_in()
                self.run_for(wait_s)
                self.assertEqual(len(self.spoolman.asked), asked)
                spool_id = 7 if wait_s == 50.0 else None
                self.assertEqual(self.lane().spool_id, spool_id)
                self.do("SET_MATERIAL LANE=lane1 MATERIAL=ABS", 70.0)
                self.assertEqual(self.lane().material, "ABS")
                self.assertWaits()
                self.assertSaid(NO_TAG, 0)

    def test_set_before_it_is_put_in(self):
        """For the next lane, for this one, or remembered from before."""

        def next_spool() -> None:
            self.m.afc.spool.next_spool_id = 5

        def this_lane() -> None:
            self.do("SET_SPOOL_ID LANE=lane1 SPOOL_ID=3", 10.0)

        def material() -> None:
            self.lane().material = "PLA"

        for unit, choose, spool_id, text in (
            ("", next_spool, 5, "PETG"),
            ("", this_lane, 3, "PETG"),
            ("remember_spool: True", material, None, "PLA"),
        ):
            with self.subTest(spool_id=spool_id):
                self.start(unit=unit)
                choose()
                self.put_in()
                self.run_for(30.0)
                self.assertWaits()
                self.assertEqual(self.lane().spool_id, spool_id)
                self.assertEqual(self.lane().material, text)
                self.assertEqual(self.spoolman.asked, [])
                self.assertIsNone(self.m.afc.spool.next_spool_id)
                self.assertSaid(NO_TAG, 0)

    def test_a_long_proof(self):
        """The ACE turns the spool back and forth at the tag, up to 100 s."""
        self.start()
        self.put_in().proof_s = 100.0
        self.run_for(130.0)
        self.assertWaits()
        self.assertSpool(7)

    def test_no_answer_to_use(self):
        """When there is one, the tag can be read again."""

        def answer(status=None, **response) -> dict:
            error = status and {"status_code": status}
            return {"response": response or None, "error": error}

        for text, reply in (
            ("isn't linked", answer(matched_filament_id=2)),
            ("needs version 0.27", answer(404)),
            ("needs version 0.27", answer(405)),
            ("doesn't answer", answer(502)),
            ("doesn't answer", None),
            ("found no Spoolman", None),
        ):
            with self.subTest(text, reply=reply):
                m = self.start()
                self.spoolman.answer = reply
                self.spoolman.up = False
                if text == "found no Spoolman":
                    m.afc.spoolman = None
                self.put_in()
                self.run_for(30.0)
                self.assertWaits()
                self.assertNoSpool()
                self.assertSaid(text)
                self.assertSaid("Set the spool or its material")
                m.afc.spoolman = "http://spoolman"
                self.spoolman.answer, self.spoolman.up = None, True
                self.do(READ_TAG)
                self.assertEqual(self.lane().spool_id, 7)

    def test_taken_out_while_spoolman_is_slow(self):
        self.start()
        self.spoolman.answer_s = 10.0
        self.put_in()
        self.run_for(18.0)
        self.assertEqual(len(self.spoolman.asked), 1)
        self.fake.spool_out()
        self.m.set_switch(0, False)
        self.run_for(40.0)
        lane = self.lane()
        self.assertEqual((lane.spool_id, lane.prep_state), (None, False))
        self.assertEqual(lane.status, AFCLaneState.NONE)


class RecordTest(InsertTest):
    """What is written on the tag, for a spool that Spoolman can't tell."""

    def put_in_record(self, tag=UNKNOWN_TAG, **values) -> None:
        self.put_in(tag=tag).record = record(**values)

    def assertFilled(self, *expected) -> None:
        """Brand, material, colour, and the nozzle's and bed's temperature."""
        lane = self.lane()
        self.assertIsNone(lane.spool_id)
        self.assertEqual(
            (
                lane.spool_vendor,
                lane.material,
                lane.color,
                lane.extruder_temp,
                lane.bed_temp,
            ),
            expected or ("Anycubic", "PLA", "#ff8000", 210, 55),
        )

    def test_a_linked_spool_wins(self):
        self.start()
        self.put_in_record(TAG)
        self.run_for(30.0)
        self.assertSpool(7)
        self.assertEqual(self.lane().material, "PETG")
        self.assertSaid(FROM_TAG, 0)

    def test_no_spool_from_spoolman(self):
        def no_spoolman() -> None:
            self.m.afc.spoolman = None

        def down() -> None:
            self.spoolman.up = False

        def old() -> None:
            self.spoolman.answer = {"error": {"status_code": 404}}

        for text, prepare in (
            ("isn't linked", lambda: None),
            ("doesn't answer", down),
            ("needs version 0.27", old),
            ("", no_spoolman),
        ):
            with self.subTest(text):
                m = self.start()
                prepare()
                self.put_in_record()
                self.run_for(30.0)
                self.assertWaits()
                self.assertFilled()
                self.assertSaid(
                    "lane1: taken from its tag: Anycubic, PLA, #ff8000, "
                    "nozzle 210 C, bed 55 C."
                )
                self.assertSaid(text or FROM_TAG)
                self.assertSaid("by hand", 0)
                self.assertSaid("found no Spoolman", 0)
                self.assertLessEqual(len(self.spoolman.asked), 1)
                sent = m.afc.moonraker.send_lane_data.call_args[0][0]["value"]
                self.assertEqual(sent["material"], "PLA")
                self.assertEqual(sent["nozzle_temp"], 210)
                self.assertEqual(m.saved()["lane1"]["material"], "PLA")

    def test_set_by_hand_while_spoolman_is_asked(self):
        for command, field, value in (
            ("SET_MATERIAL LANE=lane1 MATERIAL=ABS", "material", "ABS"),
            ("SET_COLOR LANE=lane1 COLOR=123456", "color", "#123456"),
            (
                "AFC_SET_SPOOL_TEMP LANE=lane1 EXTRUDER_TEMP=260 BED_TEMP=90",
                "extruder_temp",
                260,
            ),
        ):
            with self.subTest(field):
                self.start()
                self.spoolman.answer_s = 12.0
                self.put_in_record()
                self.run_for(20.6)
                self.assertEqual(len(self.spoolman.asked), 1)
                self.do(command, 30.0)
                self.assertEqual(getattr(self.lane(), field), value)
                self.assertEqual(self.lane().spool_vendor, "")
                self.assertSaid(FROM_TAG, 0)

    def test_names_set_by_hand_stay(self):
        """AFC doesn't count those."""
        self.start()
        self.put_in_record()
        self.run_for(3.0)
        self.do(
            "SET_FILAMENT_INFO LANE=lane1 VENDOR=Mine NAME=Best FILAMENT_ID=X1",
            30.0,
        )
        self.assertFilled("Mine", "PLA", "#ff8000", 210, 55)
        lane = self.lane()
        self.assertEqual((lane.filament_name, lane.filament_id), ("Best", "X1"))
        self.assertSaid("taken from its tag: PLA, #ff8000")

    def test_another_tag_read(self):
        """Nothing stays of the spool before, also if the new tag says less."""
        less = dict.fromkeys(("brand", "color_rgba", "hotend_max_c"))
        less["bed_min_c"] = less["bed_max_c"] = 0
        for values, expected in (
            ({}, ()),
            (less, ("", "PLA", "#000000", None, None)),
            ({"material": None}, ("Anycubic", "", "#ff8000", 210, 55)),
        ):
            with self.subTest(values):
                m = self.start()
                old = {"hotend_min_c": 250, "hotend_max_c": 250}
                old |= {"bed_min_c": 100, "bed_max_c": 100}
                self.put_in_record(brand="X", material="ABS", **old)
                self.run_for(30.0)
                self.assertFilled("X", "ABS", "#ff8000", 250, 100)
                lane = self.lane()
                lane.filament_name, lane.filament_id = "Old", "X1"
                lane.multi_color, lane.color_mode = ["1", "2"], "coaxial"
                self.fake.tag, self.fake.record = OTHER_TAG, record(**values)
                self.spoolman.spools = {}
                with patch(
                    m.afc.spool, "set_snapmaker_filament_params"
                ) as screen:
                    self.do(READ_TAG)
                self.assertFilled(*expected)
                self.assertEqual(
                    (lane.filament_name, lane.filament_id), ("", "")
                )
                self.assertEqual((lane.multi_color, lane.color_mode), ([], ""))
                screen.assert_called_once_with(lane)

    def test_taken_out_while_spoolman_is_asked(self):
        for unit, material, color in (
            ("", "", ""),
            ("remember_spool: True", None, "#000000"),
        ):
            with self.subTest(unit):
                self.start(unit=unit)
                self.spoolman.answer_s = 10.0
                self.put_in_record()
                self.run_for(18.0)
                self.assertEqual(len(self.spoolman.asked), 1)
                self.fake.spool_out()
                self.m.set_switch(0, False)
                self.run_for(40.0)
                self.assertFilled("", material, color, None, None)
                self.assertSaid(FROM_TAG, 0)

    def test_the_ace_loses_the_tag_for_a_moment(self):
        """While Spoolman is asked. The spool is set once the tag is back."""
        self.start()
        self.spoolman.answer_s = 10.0
        fake = self.put_in()
        self.run_for(18.0)
        self.assertEqual(len(self.spoolman.asked), 1)
        fake.uid = None
        self.run_for(20.0)
        self.assertIsNone(self.lane().spool_id)
        self.assertEqual(len(self.spoolman.asked), 1)
        fake.uid = TAG
        self.run_for(40.0)
        self.assertSpool(7)

    def test_another_spool_while_spoolman_is_asked(self):
        self.start(unit="remember_spool: True")
        self.spoolman.answer_s = 10.0
        self.put_in_record()
        self.run_for(18.0)
        self.assertEqual(len(self.spoolman.asked), 1)
        self.fake.spool_out()
        self.m.set_switch(0, False)
        self.run_for(2.0)
        self.put_in()
        self.run_for(60.0)
        self.assertSpool(7)

    def test_partial_or_wrong(self):
        no_temps = dict.fromkeys(
            ("hotend_min_c", "hotend_max_c", "bed_min_c", "bed_max_c"), 0
        )
        for values, expected in (
            (no_temps, ("Anycubic", "PLA", "#ff8000", None, None)),
            (
                {"color_rgba": None, "hotend_min_c": None},
                ("Anycubic", "PLA", "#000000", 230, 55),
            ),
            (
                {"color_rgba": "0ZZZZZFF", "brand": None},
                ("", "PLA", "#000000", 210, 55),
            ),
            (
                {"hotend_min_c": 850, "hotend_max_c": 500, "bed_max_c": 900},
                ("Anycubic", "PLA", "#ff8000", None, None),
            ),
            (
                {"hotend_min_c": 300, "hotend_max_c": 200, "bed_min_c": 70},
                ("Anycubic", "PLA", "#ff8000", None, None),
            ),
            (
                {"hotend_min_c": 100, "hotend_max_c": 140},
                ("Anycubic", "PLA", "#ff8000", None, 55),
            ),
            (
                {"brand": " Any\ncubic\x00", "material": "PLA\r\n"},
                ("Anycubic", "PLA", "#ff8000", 210, 55),
            ),
            (
                {"color_rgba": "000000FF"},
                ("Anycubic", "PLA", "#000000", 210, 55),
            ),
        ):
            with self.subTest(values):
                self.start()
                self.put_in_record(**values)
                self.run_for(30.0)
                self.assertWaits()
                self.assertFilled(*expected)
                self.assertSaid(FROM_TAG)
                self.assertSaid("None", 0)

    def test_without_a_material(self):
        """As a Creality tag, if ace2k has no table of its materials."""
        self.start()
        self.put_in_record(material=None)
        self.run_for(30.0)
        self.assertFilled("Anycubic", "", "#ff8000", 210, 55)
        self.assertSaid("Set the material by hand")

    def test_nothing_to_use(self):
        for material in (None, "\x01\n "):
            with self.subTest(material):
                self.start()
                self.put_in_record(material=material, color_rgba=None)
                self.run_for(30.0)
                self.assertNoSpool()
                self.assertSaid("Set the spool or its material by hand")
                self.assertSaid(FROM_TAG, 0)
                self.assertEqual(len(self.spoolman.asked), 1)

    def test_read_again_keeps_the_spool(self):
        """Spoolman may only be away for a moment."""
        self.start()
        self.put_in_record(TAG)
        self.run_for(30.0)
        self.spoolman.up = False
        self.do(READ_TAG)
        lane = self.lane()
        self.assertEqual((lane.spool_id, lane.material), (7, "PETG"))
        self.assertSaid("doesn't answer")
        self.assertSaid(FROM_TAG, 0)


class TroubleTest(InsertTest):
    def test_the_event_of_the_end_is_lost(self):
        self.start()
        self.put_in().next_end = End("loaded", after_mm=1062.0, found=True)
        self.run_for(30.0)
        self.assertWaits()

    def test_blocked_for_good(self):
        m = self.start()
        fake = self.put_in()
        fake.block_at_mm, fake.blocks = 500.0, 99
        self.run_for(40.0)
        self.assertSaid("the spool wasn't pulled in")
        self.assertSaid("something in the tube blocks")
        self.assertSaid("To try again, run ACE_READ_TAG LANE=1")
        # Only the first pull looks for the tag. Then nothing any more
        self.assertEqual(self.modes(), ["load", "feed", "feed", "feed"])
        self.assertIsNone(fake.run)
        self.assertCounts(pauses=0)
        self.assertEqual(self.lane().spool_id, 7)  # the tag was read before
        self.assertTrue(m.saved()["lane1"]["loaded_to_hub"])

    def test_after_a_block_it_can_be_loaded_or_ejected(self):
        for command, loaded in (("TOOL_LOAD", True), ("LANE_UNLOAD", False)):
            with self.subTest(command):
                self.start()
                fake = self.put_in()
                fake.block_at_mm, fake.blocks = 500.0, 4
                self.run_for(40.0)
                self.do(f"{command} LANE=lane1")
                self.assertEqual(self.lane().tool_loaded, loaded)
                self.assertEqual(fake.filled, loaded)

    def test_the_ace_refuses(self):
        self.start()
        self.put_in().next_start = NO_ANSWER
        self.run_for(30.0)
        self.assertSaid("the spool wasn't pulled in")
        self.assertSaid("no answer from the unit")

    def test_link_lost_on_the_way(self):
        m = self.start()
        self.put_in()
        self.run_for(8.0)
        m.ace.link_down()
        self.run_for(10.0)
        self.assertSaid("the ACE is not connected")
        m.ace.link_up()
        self.run_for(30.0)
        self.assertEqual(self.modes(), ["load"])  # nothing by itself
        self.load()
        self.assertLoaded()

    def test_taken_out_on_the_way(self):
        self.start()
        self.put_in()
        self.run_for(5.0)
        self.fake.spool_out()
        self.run_for(20.0)
        self.assertEqual(self.lane().status, AFCLaneState.NONE)
        self.assertFalse(self.said("wasn't pulled in") or self.said(NO_TAG))
        self.put_in()
        self.run_for(30.0)
        self.assertWaits()

    def test_taken_out_while_it_waits_for_the_other(self):
        m = self.start()
        self.put_in(1)
        self.run_for(1.5)
        self.put_in(2)
        self.run_for(5.0)
        m.ace.fake_lanes[1].spool_out()
        self.run_for(30.0)
        self.assertEqual(self.lane(2).status, AFCLaneState.NONE)
        self.assertSaid("lane2: the spool wasn't", 0)
        self.assertWaits(1)

    def test_a_load_on_the_way(self):
        """A cold head takes longer than the pull. With a hot one the load is
        refused at once, and the spool goes on in."""
        for temp in (0.0, 210.0):
            with self.subTest(temp):
                self.start()
                self.set_heat(temp)
                self.put_in()
                self.run_for(5.0)
                self.load()
                if temp:
                    self.assertSaid("still being pulled in")
                    self.assertWaits()
                else:
                    self.assertLoaded()
                self.assertCounts(pauses=0)
                self.assertSpool(7)

    def test_a_load_that_was_faster(self):
        """Typed before the driver has seen the spool, while its neighbour
        has the reader. Nothing pushes into the full head after it."""
        m = self.start()
        self.set_heat(210.0)
        check, self.unit._check_slot = self.unit._check_slot, lambda lane: None

        def neighbour() -> None:
            with self.unit.moves.hold(self.lane(2)):
                m.reactor.pause(m.reactor.now + 10.0)
                self.unit._check_slot = check
                m.reactor.pause(m.reactor.now + 10.0)
                self.assertEqual(self.unit.inserts.running, {"lane1"})

        self.background(neighbour)
        self.put_in()
        self.lane().prep_state = True
        self.load()
        self.assertLoaded()
        self.assertNotIn("load", self.modes())
        self.assertEqual(self.unit.inserts.running, set())

    def test_an_eject_on_the_way(self):
        """It has its turn after the pull, and the slot is empty then."""
        self.start()
        self.put_in()
        self.run_for(5.0)
        self.do("LANE_UNLOAD LANE=lane1")
        self.assertSaid("ejected as soon as")
        self.assertFalse(self.fake.filled)
        lane = self.lane()
        self.assertEqual((lane.status, lane.spool_id), ("None", None))
        self.assertEqual(self.modes(), ["load", "unload"])

    def test_a_long_command_does_not_hold_it_up(self):
        m = self.start()
        m.objects["gcode"].register_command(
            "LONG", lambda gcmd: m.reactor.pause(m.reactor.now + 100.0)
        )
        self.background(m.objects["gcode"].run_script, "LONG")
        self.put_in()
        self.run_for(30.0)
        self.assertWaits()
        self.assertSpool(7)


class ReadTagTest(InsertTest):
    def test_again(self):
        """With a reader that hangs. The filament never leaves the ACE."""
        m = self.start()
        self.put_in()
        m.ace.stuck_readers.add(0)
        self.run_for(30.0)
        self.assertSaid(NO_TAG)
        least = []
        self.do(
            READ_TAG,
            when=lambda: self.mode() == "load",
            then=lambda: least.append(self.fake.tip_mm),
        )
        self.assertAlmostEqual(least[0], 162.0, delta=15.0)
        self.assertWaits()
        self.assertEqual(self.lane().spool_id, 7)

    def test_after_a_restart(self):
        """From the park, or deep in the head's tube after a load that failed.
        ace2k reads a tag that it has restored only after a forget."""
        for tip_mm in (313.0, 1450.0):
            with self.subTest(tip_mm):
                self.parked(tip_mm)
                self.fake.tag, self.fake.uid = OTHER_TAG, TAG
                self.fake.by_hand = True
                self.do(READ_TAG)
                self.assertWaits()
                self.assertEqual(self.lane().spool_id, 8)

    def test_the_switch_fails_on_the_way(self):
        """It looks no further than a bit past where the tip came from."""
        self.start()
        self.put_in()
        self.run_for(30.0)
        self.do(
            READ_TAG,
            when=lambda: self.fake.tip_mm < 600.0,
            then=lambda: setattr(self.fake, "switch_mm", 1500.0),
            error="did not get to the head's switch",
        )
        self.assertAlmostEqual(self.fake.tip_mm, 1062.0, delta=15.0)

    def test_still_no_tag(self):
        """What the lane had stays."""
        self.parked()
        self.do(READ_TAG)
        self.assertSaid(NO_TAG)
        self.assertEqual(self.lane().material, "PLA")

    def test_the_old_tag_is_not_taken_again(self):
        """It waits for the other slot of the reader first."""
        self.start()
        fake = self.put_in()
        self.run_for(30.0)
        fake.tag = OTHER_TAG
        self.put_in(2, None)
        self.run_for(3.0)
        self.do(READ_TAG)
        self.assertEqual(self.lane().spool_id, 8)
        self.assertWaits(1)
        self.assertWaits(2)
        self.assertCounts(pauses=0)

    def test_refused(self):
        def printing(m) -> None:
            m.print_state = "printing"

        def away(m) -> None:
            m.ace.link_down()

        def not_taken_in(m) -> None:
            self.lane().loaded_to_hub = False
            m.set_switch(0, True)

        for prepare, error in (
            (printing, "not during a print"),
            (away, "not connected"),
            (not_taken_in, "still has the old filament"),
        ):
            with self.subTest(error):
                prepare(self.parked())
                self.do(READ_TAG, 60.0, error=error)
                self.assertEqual(self.modes(), [])
        self.in_head()
        self.put_in(3)
        self.run_for(5.0)
        for which, error in (
            ("LANE=1", "loaded in its head"),
            ("LANE=lane1", "loaded in its head"),
            ("LANE=LANE1", "loaded in its head"),
            ("LANE=2", "its slot is empty"),
            ("LANE=3", "still being pulled in"),
            ("LANE=5", "has no lane 5"),
            ("LANE=lane5", "has no lane lane5"),
            ("", "missing LANE"),
        ):
            with self.subTest(which):
                self.do(f"ACE_READ_TAG {which}", 1.0, error=error)

    def test_link_lost_on_the_way(self):
        m = self.parked()
        self.do(
            READ_TAG,
            when=lambda: self.mode() == "rollback",
            then=m.ace.link_down,
            error="not connected",
        )
        self.assertCounts(pauses=0)
        m.ace.link_up()
        self.run_for(3.0)
        self.load()
        self.assertLoaded()


if __name__ == "__main__":
    logging.disable(logging.CRITICAL)
    unittest.main(warnings="ignore")
