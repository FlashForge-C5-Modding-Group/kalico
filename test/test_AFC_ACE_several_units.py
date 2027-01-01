"""Several ACEs at once, of one kind or both: tool numbers, clashes and USB order."""
import ast
import configparser
import contextlib
import glob
import itertools
import os
import pathlib
import re
import tempfile
import threading
import time
import types
import unittest
from typing import Any, Dict, List, Optional, Tuple
from unittest import mock

EXTRAS = pathlib.Path(__file__).resolve().parents[1] / "klippy" / "extras"


class Error(Exception):
    pass


def load(file, *names, **given):
    """The named functions and methods, without importing Linux-only Klippy."""
    tree = ast.parse((EXTRAS / file).read_text(encoding="utf-8"))
    found = [n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name in names]
    assert len(found) == len(names), names
    for n in found:
        n.returns = None
        for a in n.args.args + n.args.kwonlyargs:
            a.annotation = None
    space = dict(Any=Any, Dict=Dict, List=List, Optional=Optional, Tuple=Tuple, os=os, re=re,
                 glob=glob, time=time, threading=threading, itertools=itertools,
                 contextlib=contextlib, error=Error)
    space.update(given)
    exec(compile(ast.Module(body=found, type_ignores=[]), file, "exec"), space)
    return space


UNIT = load("AFC_ACE.py", "_ace_feeds", "_multiplex_tool_numbers", "_check_other_units",
            "_make_slot_lanes")


def unit_section(name, index=1, heads=None, multiplex=False, **more):
    lines = ["[%s]" % name, "serial_port: auto", "ace_index: %d" % index]
    if heads:
        lines.append("heads: " + heads)
    if multiplex:
        lines.append("multiplex: True")
    return "\n".join(lines + ["%s: %s" % item for item in more.items()]) + "\n"


def lane_section(name, unit, head, tool):
    return "[AFC_lane %s]\nunit: %s\nextruder: extruder%d\nmap: %s\n" % (name, unit, head, tool)


SHIPPED = "".join(lane_section("lane%d" % (i + 1), "ACE_1:%d" % (i + 1), i, "T%d" % i)
                  for i in range(4))


class SeveralUnitsTest(unittest.TestCase):
    def start(self, text, order=None):
        """Load every unit as Klipper does, and return {lane: (head, T number)}."""
        fileconfig = configparser.RawConfigParser(strict=False)
        fileconfig.read_string(text)
        names = [s for s in fileconfig.sections() if s.split()[0] in ("AFC_ACE", "AFC_ACE2")]
        for name in order or names:
            def get(option, default=None, _name=name, **kw):
                return fileconfig.get(_name, option, fallback=default)
            config = types.SimpleNamespace(
                fileconfig=fileconfig, get_name=lambda _name=name: _name, get=get,
                getfloat=lambda *a, _get=get, **kw: float(_get(*a)))
            unit = mock.Mock(SLOTS_PER_UNIT=4, serial_port=get("serial_port"),
                             ace_index=int(get("ace_index")), multiplex=get("multiplex") == "True")
            unit.name = name.split()[-1]
            unit.printer.objects = {}

            def load_object(config, section, _unit=unit, _name=name):
                if section.startswith("AFC_lane "):     # a lane asks for its unit
                    self.assertIs(_unit.printer.objects.get(_name), _unit)
            unit.printer.load_object = load_object
            unit._ace_feeds = UNIT["_ace_feeds"]
            unit._multiplex_tool_numbers = (
                lambda c, _unit=unit: UNIT["_multiplex_tool_numbers"](_unit, c))
            UNIT["_check_other_units"](unit, config)
            if get("heads"):
                UNIT["_make_slot_lanes"](unit, config, get("heads").split(","))
        return {s.split()[1]: (fileconfig.get(s, "extruder")[8:], fileconfig.get(s, "map"))
                for s in fileconfig.sections() if s.startswith("AFC_lane ")}

    def tools(self, *args, **kw):
        return {lane: tool for lane, (_, tool) in self.start(*args, **kw).items()}

    def test_one_ace_as_before(self):
        self.assertEqual(self.tools(unit_section("AFC_ACE2 ACE_1", 1, "0, 0, 0, 0", True)),
                         {"ACE_1_lane1": "T0", "ACE_1_lane2": "T4",
                          "ACE_1_lane3": "T5", "ACE_1_lane4": "T6"})
        self.assertEqual(self.tools(unit_section("AFC_ACE ACE_1", 1, "0, 1, 2, -")),
                         {"ACE_1_lane1": "T0", "ACE_1_lane2": "T1", "ACE_1_lane3": "T2"})

    def test_an_ace_pro_and_an_ace_2_pro_can_both_be_the_first(self):
        text = (unit_section("AFC_ACE ACE_1", 1, "0, 0, 1, -", True)
                + unit_section("AFC_ACE2 ACE_2", 1, "0, 0, 1, 2", True))
        want = {"ACE_1_lane1": "T0", "ACE_1_lane2": "T4", "ACE_1_lane3": "T1",
                "ACE_2_lane1": "T5", "ACE_2_lane2": "T6", "ACE_2_lane3": "T7",
                "ACE_2_lane4": "T2"}
        self.assertEqual(self.tools(text), want)
        # whichever Klipper loads first
        self.assertEqual(self.tools(text, order=["AFC_ACE2 ACE_2", "AFC_ACE ACE_1"]), want)

    def test_two_of_each_kind(self):
        text = "".join(unit_section("%s %s" % (kind, name), index, "0, 1, 2, 3", True)
                       for kind, name, index in (("AFC_ACE", "A", 1), ("AFC_ACE", "B", 2),
                                                 ("AFC_ACE2", "C", 1), ("AFC_ACE2", "D", 2)))
        tools = self.tools(text)
        self.assertEqual(sorted(tools.values(), key=lambda t: int(t[1:])),
                         ["T%d" % i for i in range(16)])
        self.assertEqual([tools["A_lane%d" % i] for i in range(1, 5)], ["T0", "T1", "T2", "T3"])

    def test_a_second_ace_beside_the_shipped_lanes(self):
        for kind, index in (("AFC_ACE2", 2), ("AFC_ACE", 1)):
            tools = self.tools(unit_section("AFC_ACE2 ACE_1", multiplex=True) + SHIPPED
                               + unit_section(kind + " ACE_2", index, "0, 1, 2, 3", True))
            self.assertEqual(tools, {
                "lane1": "T0", "lane2": "T1", "lane3": "T2", "lane4": "T3",
                "ACE_2_lane1": "T4", "ACE_2_lane2": "T5", "ACE_2_lane3": "T6", "ACE_2_lane4": "T7"})

    def test_two_aces_on_their_own_heads_need_no_multiplexing(self):
        self.assertEqual(self.tools(unit_section("AFC_ACE ACE_1", 1, "0, 1, -, -")
                                    + unit_section("AFC_ACE2 ACE_2", 1, "2, 3, -, -")),
                         {"ACE_1_lane1": "T0", "ACE_1_lane2": "T1",
                          "ACE_2_lane1": "T2", "ACE_2_lane2": "T3"})

    def test_a_head_is_only_shared_with_multiplexing_on_both(self):
        for first in (unit_section("AFC_ACE2 ACE_1") + SHIPPED,
                      unit_section("AFC_ACE2 ACE_1", 1, "0, -, -, -")):
            with self.assertRaisesRegex(Error, "turn multiplex on for both"):
                self.start(first + unit_section("AFC_ACE2 ACE_2", 2, "0, -, -, -", True))

    def test_units_that_cannot_be_told_apart(self):
        with self.assertRaisesRegex(Error, "same name"):
            self.start(unit_section("AFC_ACE ACE_1") + unit_section("AFC_ACE2 ACE_1"))
        with self.assertRaisesRegex(Error, "ace_index: 1"):
            self.start(unit_section("AFC_ACE2 ACE_1") + unit_section("AFC_ACE2 ACE_2"))
        self.start(unit_section("AFC_ACE2 ACE_1", ace_uid="1,2,3")
                   + unit_section("AFC_ACE2 ACE_2", ace_uid="4,5,6"))


    def test_a_lane_finds_its_unit_by_the_whole_name(self):
        space = load("AFC_lane.py", "_get_steppers", INVALID_UNIT_NAMES=["hub", "extruder"])
        names = ["AFC_hub ACE_1_hub1", "AFC_ACE2 ACE_10", "AFC_ACE ACE_1", "AFC_ACE2 ACE_1b"]
        for unit, want in (("ACE_1", "AFC_ACE ACE_1"), ("ACE_10", "AFC_ACE2 ACE_10")):
            lane = mock.Mock(unit=unit)
            lane.printer.load_object = lambda config, name: types.SimpleNamespace(
                name=name, stepperless_drive=True)
            space["_get_steppers"](lane, types.SimpleNamespace(
                fileconfig=mock.Mock(sections=lambda: names),
                getsection=lambda s: types.SimpleNamespace(get_name=lambda: s)))
            self.assertEqual(lane.unit_obj.name, want)


class UsbTest(unittest.TestCase):
    def test_boxes_that_share_a_by_id_link_are_all_found(self):
        # two with the same serial number: udev keeps one link
        both = ["/dev/ttyACM0", "/dev/ttyACM1"]
        for file, name, pattern in (("AFC_ACE.py", "_ace_scan_candidates", "ACE_BYID_GLOB"),
                                    ("AFC_ACE2.py", "_ace2_scan_candidates", "ACE2_BYID_GLOB")):
            for links in ([both[1]], []):
                space = load(file, name, _sysfs_usb_ttys=lambda wanted: both,
                             _is_anycubic_usb=None, **{pattern: "x"})
                space["glob"] = types.SimpleNamespace(glob=lambda p, found=links: found)
                space["os"] = types.SimpleNamespace(path=types.SimpleNamespace(realpath=str))
                self.assertEqual(sorted(space[name]()), both)

    def test_cable_order_without_udev_goes_by_the_usb_port(self):
        ports = {"ttyACM0": "/sys/devices/usb1/1-1/1-1.10/1-1.10:1.0",
                 "ttyACM1": "/sys/devices/usb1/1-1/1-1.2/1-1.2:1.0"}
        space = load("AFC_ACE2.py", "_ace2_topology_key", VDS_PORT="/dev/ttyS3")
        space["glob"] = types.SimpleNamespace(glob=lambda p: [])
        space["os"] = types.SimpleNamespace(path=types.SimpleNamespace(
            join=lambda *a: "/".join(a), basename=os.path.basename,
            realpath=lambda p: ports[p.split("/")[4]]))
        self.assertEqual(sorted(["/dev/ttyACM0", "/dev/ttyACM1"], key=space["_ace2_topology_key"]),
                         ["/dev/ttyACM1", "/dev/ttyACM0"])

    def resolve(self, index, usb, answers, claimed=(), **kw):
        probed = []
        space = load("AFC_ACE2.py", "resolve_ace2_port", "_ace2_topology_key", VDS_PORT="/dev/ttyS3",
                     _ace2_scan_candidates=lambda: usb, _ACE_CLAIMED_PORTS=set(claimed),
                     probe_ace2_uid=lambda port, baud: probed.append(port) or answers.get(port))
        port = space["resolve_ace2_port"](index, 1, settle=0, vds_port="/dev/ttyS3", **kw)
        return port, "/dev/ttyS3" in probed

    def test_an_ace_2_on_the_vds_port(self):
        usb, vds = "/dev/ttyACM0", "/dev/ttyS3"
        both = {usb: (1, 1, 1), vds: (2, 2, 2)}
        self.assertEqual(self.resolve(1, [], both), (vds, True))
        self.assertEqual(self.resolve(1, [], {}), (None, True))
        # one on USB comes first, and leaves the port alone
        self.assertEqual(self.resolve(1, [usb], both), (usb, False))
        self.assertEqual(self.resolve(2, [usb], both), (vds, True))
        self.assertEqual(self.resolve(2, [usb], both, claimed=[usb]), (vds, True))
        self.assertEqual(self.resolve(1, [usb], both, ace_uid=(2, 2, 2)), (vds, True))
        self.assertEqual(self.resolve(1, [], both, claimed=[vds]), (None, False))

    def test_the_vds_port_is_only_asked_when_it_is_free(self):
        boards = "[mcu]\nserial: /dev/ttyS2\n[mcu eboard]\nserial: /dev/ttyS5\n"
        space = load("AFC_ACE2.py", "_vds_port", VDS_PORT="/dev/ttyS3")
        space["os"] = types.SimpleNamespace(path=types.SimpleNamespace(exists=lambda p: True))
        for text, want in ((boards, "/dev/ttyS3"),
                           (boards + "[creator5_dryer]\n", None),
                           (boards + "[AFC_ACE2 ACE_2]\nserial_port: /dev/ttyS3\n", None),
                           ("[mcu]\nserial: /dev/ttyGS0\n", None)):     # an SBC
            fileconfig = configparser.RawConfigParser()
            fileconfig.read_string(text)
            self.assertEqual(space["_vds_port"](fileconfig), want)

    def asked_for(self, **state):
        asked = []
        space = load("AFC_ACE2.py", "_resolve_connect_port", probe_ace2_uid=lambda *a: None,
                     resolve_ace2_port=lambda *a, ace_uid, **kw: asked.append(ace_uid) or "tty")
        conn = types.SimpleNamespace(_auto=True, _resolved_port="/dev/ttyACM0", _baud_rate=1,
                                     _ace_index=1, _ace_uid=None, _bound_uid=(1, 2, 3),
                                     _logger=None, shares_usb=False, vds_port=None)
        vars(conn).update(state)
        space["_resolve_connect_port"](conn)
        return asked[-1]

    def test_a_reconnect_keeps_to_its_box_only_beside_another(self):
        self.assertEqual(self.asked_for(shares_usb=True), (1, 2, 3))
        self.assertIsNone(self.asked_for())     # a swapped box is picked up
        self.assertEqual(self.asked_for(_ace_uid=(7, 8, 9)), (7, 8, 9))

    def test_a_unit_has_its_time_from_when_it_is_its_turn(self):
        class Completion(threading.Event):
            def complete(self, result):
                self.set()

            def wait(self, waketime):
                return True if super().wait(.01) else None
        reactor = types.SimpleNamespace(
            completion=Completion, monotonic=time.monotonic,
            register_async_callback=lambda callback: callback(0.))
        lock = threading.Lock()
        space = load("AFC_ACE.py", "run_off_reactor", _ACE_AUTODETECT_LOCK=lock,
                     AUTODETECT_WAIT_MAX=1., ACESerialError=Error)
        lock.acquire()                          # another unit is searching
        threading.Timer(.3, lock.release).start()
        self.assertEqual(space["run_off_reactor"](reactor, lambda: "port", timeout=.1), "port")
        with self.assertRaisesRegex(Error, "did not finish"):
            space["run_off_reactor"](reactor, lambda: time.sleep(.5), timeout=.1)


if __name__ == "__main__":
    unittest.main()
