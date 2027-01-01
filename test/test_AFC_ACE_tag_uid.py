"""The chip UID of a spool's tag, which OpenCubic's ACE firmware reports: the spool
it is on is known again. Any other firmware has none, and all is as without."""
import ast
import logging
import os
import pathlib
import re
import struct
import sys
import tempfile
import types
import typing
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from test_AFC_ACE_rfid_defer import PETG, Lane, make_unit, tag_spools  # noqa: E402

ONE, TWO = "04A1B2C3D4E5F6", "DC27D402"
EXTRAS = pathlib.Path(__file__).resolve().parents[1] / "klippy" / "extras"


def protocol():
    """The ACE 2's protocol, without what needs Klipper."""
    tree = ast.parse((EXTRAS / "AFC_ACE2.py").read_text(encoding="utf-8"))
    body = []
    for node in tree.body:
        if isinstance(node, ast.ClassDef) and node.name == "ACE2Connection":
            break
        if isinstance(node, (ast.FunctionDef, ast.ClassDef, ast.Assign, ast.AnnAssign)):
            body.append(node)
    space = dict(vars(typing), struct=struct, logging=logging, re=re, os=os)
    body.insert(0, ast.ImportFrom("__future__", [ast.alias("annotations")], 0))
    exec(compile(ast.fix_missing_locations(ast.Module(body, [])), "AFC_ACE2.py", "exec"), space)
    return space


def text(field, value):
    return bytes([field << 3 | 2, len(value)]) + value.encode()


class ReplyTests(unittest.TestCase):
    def test_ace_2(self):
        ace2 = protocol()
        read = lambda payload: ace2["v2_response_to_v1"](ace2["Cmd"].GET_FILAMENT_INFO, 1, payload)["result"]
        tag = text(3, "AHPTG-1") + text(4, "PETG")
        # the guide's own example
        self.assertEqual(read(tag + bytes.fromhex("6A084443323744343032"))["uid"], TWO)
        self.assertEqual(read(tag)["uid"], "")
        self.assertEqual((read(text(13, ONE))["uid"], read(text(13, ONE))["rfid"]), (ONE, 0))
        slots = b"".join(bytes([9 << 3 | 2, 4, 8, 1, 16, state]) for state in (0, 1, 2, 3))
        status = ace2["v2_response_to_v1"](ace2["Cmd"].GET_STATUS, 1, slots)["result"]
        self.assertEqual([(s["tag_state"], s["rfid"]) for s in status["slots"]],
                         [(0, 0), (1, 0), (2, 2), (3, 0)])

    def test_only_a_uid_is_one(self):
        for value in (ONE, TWO):
            self.assertEqual(tag_spools.chip_uid(value), value)
        for value in (None, "", "04a1b2c3", "04A1B2C3D4", "04 A1 B2 C3", 4, "0" * 20):
            self.assertEqual(tag_spools.chip_uid(value), "")


class SpoolTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.folder = folder.name

    def unit(self, kind, **values):
        """An ACE Pro, an ACE 2 Pro that identifies by itself, or one that doesn't."""
        unit = make_unit(skip_factory_autostage={"pro": None, "2": False, "2 plain": True}[kind], **values)
        vars(unit).pop("_shared_rfid_ambiguous")
        unit._reader_sibling_slot = lambda slot: None if kind == "pro" else slot ^ 1
        unit.afc.spoolman, unit.afc.cfgloc = "http://x", self.folder
        self.addCleanup(lambda: unit._tag_spools().close())
        self.state_key = "rfid" if kind == "pro" else "tag_state"
        return unit

    def slot(self, unit, state):
        unit._cached_hw_status["slots"] = [dict(s) for s in unit._cached_hw_status["slots"]]
        unit._cached_hw_status["slots"][0].update(
            {self.state_key: state, "rfid": state if self.state_key == "rfid" or state == 2 else 0})
        unit._hw_status_time = unit.reactor.monotonic() + 1.5

    def put_in(self, unit, reply, state=2, lane=None):
        """A spool goes in, and the ACE has read its tag once it was staged."""
        lane = lane or Lane()
        unit.afc.lanes = dict(unit.afc.lanes, lane0=lane)
        lane._afc_rfid_slot_emptied = True
        if not unit._defer_factory_rfid():
            unit.ace.response = reply
        unit.fresh_response = reply
        self.slot(unit, state)
        unit.on_filament_insert(lane, gcmd="callback")
        self.slot(unit, state)
        unit.reactor.run_callbacks()
        return lane

    def test_a_chosen_spool_is_known_by_its_tag(self):
        for kind in ("pro", "2", "2 plain"):
            with self.subTest(kind):
                self.setUp()
                unit = self.unit(kind)
                lane = self.put_in(unit, dict(PETG, uid=ONE))
                self.assertEqual((lane.material, lane.spool_id), ("PETG", None))
                lane.spool_id = 7
                unit.remember_tag_spool(lane)
                # the same filament from another spool, and then this one again
                unit._clear_slot_inventory(0)
                self.assertIsNone(self.put_in(unit, dict(PETG, uid=TWO)).spool_id)
                unit._clear_slot_inventory(0)
                self.assertEqual(self.put_in(unit, dict(PETG, uid=ONE)).spool_id, 7)
                # also in another ACE, after a restart
                unit._tag_spools().close()
                self.assertEqual(self.put_in(self.unit("2"), dict(PETG, uid=ONE)).spool_id, 7)

    def test_firmware_without_it(self):
        for kind in ("pro", "2", "2 plain"):
            for reply in (PETG, dict(PETG, uid=""), dict(PETG, uid=None)):
                unit = self.unit(kind)
                lane = self.put_in(unit, dict(reply))
                self.assertEqual((lane.material, lane.spool_id), ("PETG", None))
                lane.spool_id = 7
                unit.remember_tag_spool(lane)
                self.assertFalse(os.path.exists(unit._tag_spools().path))
                self.assertFalse([m for level, m in unit.logger.messages if level != "debug" and "UID" in m])

    def test_a_tag_of_unknown_material(self):
        for kind in ("pro", "2", "2 plain"):
            with self.subTest(kind):
                unit = self.unit(kind)
                unit._tag_spools().set(ONE, 9)
                lane = self.put_in(unit, {"sku": "", "type": "", "rfid": 1, "uid": ONE}, state=1)
                self.assertEqual(lane.spool_id, 9)

    def test_what_the_spool_before_has_left_behind(self):
        for kind in ("pro", "2", "2 plain"):
            with self.subTest(kind):
                unit = self.unit(kind)
                unit._tag_spools().set(ONE, 9)
                unit._slot_inventory[0]["raw"] = dict(PETG, uid=ONE)
                # the ACE is still reading: this may be the old answer
                self.assertIsNone(self.put_in(unit, dict(PETG, uid=ONE), state=3).spool_id)
                self.assertEqual(self.put_in(unit, dict(PETG, uid=ONE), state=2).spool_id, 9)

    def test_the_neighbours_tag(self):
        unit = self.unit("2 plain")
        unit._tag_spools().set(ONE, 9)
        unit._slot_inventory[1].update(uid=ONE, sku="AHPTG-1")
        self.assertIsNone(self.put_in(unit, dict(PETG, uid=ONE)).spool_id)
        # the same filament there, but another spool
        unit._slot_inventory[1].update(uid=TWO)
        self.assertFalse(unit._shared_rfid_ambiguous(0))
        unit._slot_inventory[1].update(uid="")
        self.assertTrue(unit._shared_rfid_ambiguous(0))

    def test_when_it_is_not_taken(self):
        unit = self.unit("2 plain")
        unit._tag_spools().set(ONE, 9)
        other = Lane("lane1")
        other.spool_id = 9
        unit.afc.lanes = {"lane1": other}
        self.assertIsNone(self.put_in(unit, dict(PETG, uid=ONE)).spool_id)
        # no Spoolman
        unit = self.unit("2 plain")
        unit.afc.spoolman = None
        lane = self.put_in(unit, dict(PETG, uid=ONE))
        self.assertEqual((lane.spool_id, lane.material), (None, "PETG"))
        # Spoolman doesn't know that spool any more: the tag's own values
        unit = self.unit("2 plain")
        unit.afc.spool.set_spoolID = lambda *a, **kw: False
        lane = self.put_in(unit, dict(PETG, uid=ONE))
        self.assertEqual((lane.spool_id, lane.material), (None, "PETG"))
        # one that was just scanned counts more
        lane = Lane()
        lane.spool_id = lane._afc_staged_spool_id = 3
        self.assertEqual(self.put_in(self.unit("2 plain"), dict(PETG, uid=ONE), lane=lane).spool_id, 3)

    def test_reading_it_again(self):
        unit = self.unit("2 plain")
        lane = Lane()
        unit.lanes = unit.afc.lanes = {"lane0": lane}
        said = []
        gcmd = types.SimpleNamespace(get=lambda key: "lane0", respond_info=said.append)
        for reply, want in ((PETG, "PETG #c80000"), (dict(PETG, uid=ONE), "PETG #c80000, tag UID " + ONE),
                            ({"uid": TWO}, "no tag read on lane0 (slot 0), tag UID " + TWO)):
            unit.ace.response = reply
            unit.cmd_AFC_ACE_RFID_RESCAN(gcmd)
            self.assertTrue(said[-1].endswith(want), said[-1])
        unit._tag_spools().set(TWO, 9)
        unit.cmd_AFC_ACE_RFID_RESCAN(gcmd)
        self.assertEqual((lane.spool_id, "has spool 9" in said[-1]), (9, True))

    def test_a_broken_file_is_an_empty_one(self):
        path = os.path.join(self.folder, "AFC.tag_spools.json")
        for content in ("", "[1]", '{"%s": "x"}' % ONE, '{"nonsense": 3}'):
            with open(path, "w") as f:
                f.write(content)
            self.assertIsNone(tag_spools.TagSpools(path).get(ONE))


if __name__ == "__main__":
    unittest.main()
