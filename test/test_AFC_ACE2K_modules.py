"""The AFC_ACE2K unit on the real ace2k modules.

Only the ACE's microcontroller is pretended: it answers ace2k's commands and
sends its reports. So this shows that the driver fits the modules, and not only
what the fake says about them. The filament behind it is that of fake_ace2k.py.
"""

from __future__ import annotations

import logging
import struct
import types
import unittest
from typing import Any

import test_AFC_ACE2K as base  # first: it finds and prepares Kalico
from extras.ace2k_dryer import STATE_NAMES
from extras.ace2k_encoder_cal import EncoderCalibration
from extras.ace2k_feed_motion import CMD_MODES
from extras.ace2k_feed_proto import KIND_NAMES, MODE_NAMES, REFUSAL_NAMES
from extras.ace2k_link import FeedRefused
from extras.AFC_ACE2K_settings import TIP_FORM, TIP_PULL
from fake_ace2k import DRIVE_MM, FakeAce2k
from test_AFC_ACE2K import IN_HEAD, READY

MODES = {name: number for number, name in MODE_NAMES.items()}
KINDS = {name: number for number, name in KIND_NAMES.items()}
REFUSALS = {name: number for number, name in REFUSAL_NAMES.items()}
COMMANDS = {number: name for name, number in CMD_MODES.items()}
DRYER_STATES = {name: number for number, name in STATE_NAMES.items()}

# What the unit's firmware says about itself, for v0.17.1
CONSTANTS = {
    "ACE2K_KEYS_AS_INIT": 1,
    "ACE2K_LANE_SPEED_MIN_UM_S": 9000,
    "ACE2K_LANE_SPEED_MAX_UM_S": 80000,
    "ACE2K_LANE_MOVE_MAX_UM": 2000000,
    "ACE2K_LANE_DUTY_MIN_PCT": 20,
    "ACE2K_LANE_LANDING_UM": 10000,
    "ACE2K_FEED_ASSIST_BURST_UM": 100000,
    "ACE2K_FEED_UNLOAD_TAIL_UM": 100000,
    "ACE2K_FEED_SNAG_FWD_UM": 20000,
    "ACE2K_FEED_SNAG_LAG_UM": 5000,
    "ACE2K_FEED_SNAG_DUTY_PCT": 0,
    "ACE2K_FEED_SNAG_BACK_UM": 5000,
    "ACE2K_FEED_SNAG_REST_MS": 500,
    "ACE2K_FEED_SNAG_FREE_UM": 50000,
    "ACE2K_FEED_FOLLOW_FLIP_MS": 200,
    "ACE2K_FEED_FOLLOW_FLIP_MS_MIN": 50,
    "ACE2K_FEED_FOLLOW_FLIP_MS_MAX": 2000,
    "ACE2K_FEED_FOLLOW_TAKE_UM": 15000,
    "ACE2K_FEED_FOLLOW_TAKE_UM_MIN": 5000,
    "ACE2K_FEED_FOLLOW_TAKE_UM_MAX": 30000,
    "ACE2K_FEED_FOLLOW_TAIL_UM": 2000000,
    "ACE2K_FEED_FOLLOW_TAIL_UM_MIN": 200000,
    "ACE2K_FEED_FOLLOW_TAIL_UM_MAX": 2000000,
    "ACE2K_FEED_FF_CHUNK_UM": 3000,
    "ACE2K_FEED_FF_CHUNK_UM_MIN": 1000,
    "ACE2K_FEED_FF_CHUNK_UM_MAX": 10000,
    "ACE2K_FEED_FF_PULSE_UM_S": 15000,
    "ACE2K_FEED_FF_PULSE_UM_S_MIN": 9000,
    "ACE2K_FEED_FF_PULSE_UM_S_MAX": 80000,
    "ACE2K_FEED_FF_REVERSE": 1,
    "ACE2K_RFID_IN_USE_HOLD": 1,
    "ACE2K_FEED_FOLLOWING_REFUSAL": 1,
}
# Queries that ace2k sends, and that no test here is about
ANSWERS: dict[str, dict[str, Any]] = {
    "ace2k_version": {"version": b"0.17.1"},
    "ace2k_linkproof_state": {"proven": 1, "remaining_ms": 0},
    "ace2k_uid_query": {"uid": bytes(12)},
    "ace2k_health_query": dict(now=0, latched=0, post_ms=2010, reset_cause=1),
    "ace2k_link_gap_query": {"max_ms": 980, "lost_ms": 3000},
    "ace2k_feed_base_rejected_query": {"count": 0},
    "ace2k_dryer_log_query": dict.fromkeys(("index", *"abcdef"), 0),
    "ace2k_dryer_gain_query": {"gain": 0, "source": 0},
    "ace2k_dryer_total_query": {"total_min": 0},
    "ace2k_dryer_auto_mode": {"op": 0, "accepted": 1, "reason": 0},
    "ace2k_dryer_auto_limits": {"op": 1, "accepted": 1, "reason": 0},
    "ace2k_dryer_auto_profile": {"op": 2, "accepted": 1, "reason": 0},
    "ace2k_dryer_auto_timing": {"op": 3, "accepted": 1, "reason": 0},
    "get_config": dict(is_config=1, crc=7, is_shutdown=0, move_count=100),
}


def anycubic_tag() -> bytes:
    """Pages 4 to 39 of the tag, as in ace2k's decoder."""
    data = bytearray(36 * 4)
    data[0:4] = b"\x7b\x00\x65\x00"
    for at, text in ((4, b"AHPLBK-101"), (24, b"AC"), (44, b"PLA+")):
        data[at : at + len(text)] = text
    struct.pack_into("<I", data, 64, 0x1A2B3CFF)
    struct.pack_into("<HH", data, 80, 190, 230)
    struct.pack_into("<HH", data, 100, 50, 60)
    struct.pack_into("<H", data, 104, 175)
    struct.pack_into("<I", data, 108, 1000)
    return bytes(data)


class Command:
    """What Kalico gives out for a command or a query of the MCU."""

    def __init__(self, mcu: AceMcu, msgformat: str, query: bool) -> None:
        self.mcu = mcu
        self.name = msgformat.split()[0]
        self.query = query

    def send(self, data=(), minclock=0, reqclock=0) -> dict | None:
        mcu = self.mcu
        mcu.check_link()
        if self.query:
            mcu.reactor.pause(mcu.reactor.monotonic() + 0.01)
            mcu.check_link()
        mcu.sent.append(self.name)
        answer = getattr(mcu, f"on_{self.name}", None)
        return answer(*data) if answer else ANSWERS.get(self.name)


class AceMcu:
    """Kalico's non-critical [mcu ace2k], with the ACE behind it."""

    is_non_critical = True

    def __init__(self, printer: Any) -> None:
        self.printer = printer
        self.reactor = printer.get_reactor()
        self.non_critical_disconnected = False
        self._reconnecting = False
        self.handlers: dict[str, Any] = {}
        self.config_callbacks: list[Any] = []
        self.sent: list[str] = []
        self.unit = FakeAce2k(
            types.SimpleNamespace(
                get_reactor=lambda: self.reactor, send_event=self._unit_event
            )
        )
        self.fake_lanes = self.lanes = self.unit.fake_lanes
        self.unit.tag_read = self._tag_read
        self.tag_data: bytes | None = None  # of the tags, from page 4
        self.boot()
        printer.register_event_handler("klippy:connect", self._connect)
        self.reactor.register_timer(self._report_lanes, self.reactor.NOW)
        self.reactor.register_timer(self._report_slow, self.reactor.NOW)

    # The ACE

    def boot(self) -> None:
        self.configured = False
        for lane in self.lanes:
            if lane.run is not None:
                lane.run.ended = True
            lane.run, lane.mode, lane.error = None, "idle", None
            lane.last_event, lane.encoder_mm = None, 0.0
        self.dryer = {"state": 0, "target_c": 0, "remaining_min": 0}

    def report(self, name: str, **params: Any) -> None:
        if self.configured and not self.non_critical_disconnected:
            self.handlers[name](params)

    def _report_lanes(self, eventtime: float) -> float:
        lanes = self.lanes
        speeds = [80000 * (lane.run is not None) for lane in lanes]
        self.report(
            "ace2k_feed_state",
            mode=bytes(MODES[lane.mode] for lane in lanes),
            error=bytes(KINDS.get(lane.error, 0) for lane in lanes),
            speed_um_s=struct.pack("<4I", *speeds),
            duty_pct=bytes(4),
            bursts=bytes(8),
            seq=bytes(lane.run.move.seq if lane.run else 0 for lane in lanes),
        )
        encoder_um = [round(lane.encoder_mm * 1000.0) for lane in lanes]
        self.report(
            "ace2k_lane_counters",
            encoder_um=struct.pack("<4i", *encoder_um),
            fg=bytes(16),
            **{"#receive_time": eventtime},
        )
        self.report(
            "ace2k_sensors_state",
            switches=sum(lane.filled << i for i, lane in enumerate(lanes)),
            insert_mv=bytes(8),
            empty_mv=bytes(8),
            aux_mv=5,
            age_ms=1,
        )
        return eventtime + 1.0

    def _report_slow(self, eventtime: float) -> float:
        rest = ("drive_dc", "duty", "fans", "flaps", "fault", "notices")
        self.report(
            "ace2k_dryer_state",
            **self.dryer,
            **dict.fromkeys((*rest, "lost", "oldest"), 0),
        )
        self.report(
            "ace2k_env_state",
            ptc_left_mc=25000,
            ptc_right_mc=25000,
            chamber_mc=30000,
            chamber_rh_pct10=200,
            vdda_mv=3300,
            valid=15,
            **{"#sent_time": eventtime},
        )
        return eventtime + 5.0

    def _unit_event(self, name: str, lane: int, event: dict) -> None:
        assert name == "ace2k:feed_event"
        self.report("ace2k_feed_event", lane=lane, **self._packed(event))

    def _packed(self, event: dict | None) -> dict[str, int]:
        if event is None:
            return dict.fromkeys(
                ("kind", "mode", "seq", "motor_um", "filament_um"), 0
            )
        return {
            "kind": KINDS[event["kind"]],
            "mode": MODES[event["mode"]],
            "seq": event["seq"],
            "motor_um": round((event["motor_mm"] or 0.0) * 1000.0),
            "filament_um": round((event["filament_mm"] or 0.0) * 1000.0),
        }

    def end_unheard(self, kind: str, answers: bool) -> None:
        """What runs on the first lane ends, but the event gets lost. The unit
        answers when asked for it, or not."""
        self.configured = False
        self.unit.end_run(0, kind)
        self.configured = True
        if not answers:
            self.lanes[0].last_event = None

    def spool_out(self, lane: int) -> None:
        self.lanes[lane].spool_out()
        self.report("ace2k_sensors_event", lane=lane, kind=0, level=0)
        self.report("ace2k_rfid_event", lane=lane, kind=0, session=0)

    def _tag_read(self, lane: int, uid: str) -> None:
        """Without data it's a chip of a kind that ace2k doesn't know: its
        UID is all it has."""
        self.lanes[lane].uid = uid
        self.report(
            "ace2k_rfid_tag",
            lane=lane,
            session=1,
            uid=bytes.fromhex(uid),
            atqa=0,
            sak=0 if self.tag_data else 0x20,
        )

    def on_ace2k_rfid_step(self, lane, session, op, page, reads, key) -> None:
        """Read four pages at a time."""
        for first in range(page, page + 4 * reads, 4):
            self.report(
                "ace2k_rfid_data",
                lane=lane,
                session=session,
                block=first,
                status=0,
                data=self.tag_data[4 * (first - 4) :][:16],
            )

    def on_ace2k_rfid_forget(self, lane: int) -> None:
        self.unit.forget_tag(lane)

    def on_ace2k_health_run(self) -> None:
        self.unit.reset_readers()

    def on_ace2k_feed_start(self, lane, mode, length, speed, seq, free) -> dict:
        try:
            move = self.unit.feed.start_move(
                lane, COMMANDS[mode], length / 1e3, speed / 1e3, bool(free)
            )
        except FeedRefused as e:
            return {"lane": lane, "accepted": 0, "reason": REFUSALS[e.reason]}
        move.seq = seq
        return {"lane": lane, "accepted": 1, "reason": 0}

    def on_ace2k_feed_stop(self, lane: int) -> None:
        self.unit.feed.stop(lane)

    def on_ace2k_feed_clear(self, lane: int) -> None:
        self.unit.feed.clear(lane)

    def on_ace2k_feed_last_query(self, lane: int) -> dict:
        return dict(self._packed(self.lanes[lane].last_event), lane=lane)

    def on_ace2k_rfid_lane_query(self, lane: int, *args: int) -> dict:
        return {"lane": lane, "state": 0, "uid": b""}

    def on_ace2k_dryer_start(self, target: int, minutes: int) -> dict:
        self.dryer = {
            "state": DRYER_STATES["heating"],
            "target_c": target,
            "remaining_min": minutes - 1,
        }
        return {"op": 0, "accepted": 1, "reason": 0}

    def on_ace2k_dryer_stop(self) -> dict:
        self.dryer = {"state": 0, "target_c": 0, "remaining_min": 0}
        return {"op": 1, "accepted": 1, "reason": 0}

    # The cable

    def check_link(self) -> None:
        if self.non_critical_disconnected:
            raise self.printer.command_error("mcu 'ace2k' is not connected")

    def unplug(self, silence_s: float = 0.0) -> None:
        """Pull the cable. Kalico notices it only after some silence, and
        the ACE stops after 3 s without its host."""
        self.configured = False  # no report gets through
        self.reactor.register_callback(
            self._stop_all, self.reactor.monotonic() + 3.0
        )
        self.reactor.register_callback(
            self._lose, self.reactor.monotonic() + silence_s
        )

    def _stop_all(self, eventtime: float) -> None:
        for lane in range(4):
            if self.lanes[lane].run is not None:
                self.unit.end_run(lane, "stopped_link")

    def _lose(self, eventtime: float) -> None:
        self.non_critical_disconnected = True
        self.printer.send_event("ace2k:lost")

    def plug_in(self, switched_off: bool = False) -> None:
        """Kalico finds it again. After a power cycle it configures it anew."""
        if switched_off:
            self.boot()
        self._reconnecting = True
        self.non_critical_disconnected = False
        if switched_off:
            self._configure()
        self.configured = True
        self._reconnecting = False
        self.printer.send_event("ace2k:back")

    # Kalico's side

    def _connect(self) -> None:
        if not self.non_critical_disconnected:
            self._configure()

    def _configure(self) -> None:
        self.configured = True
        for callback in self.config_callbacks:
            callback()

    def lookup_command(self, msgformat, cq=None) -> Command:
        return Command(self, msgformat, query=False)

    try_lookup_command = lookup_command

    def lookup_query_command(
        self, msgformat, respformat, oid=None, cq=None, is_async=False
    ) -> Command:
        return Command(self, msgformat, query=True)

    def register_serial_response(self, handler, msgformat, oid=None) -> None:
        self.handlers[msgformat.split()[0]] = handler

    def register_config_callback(self, callback) -> None:
        self.config_callbacks.append(callback)

    def add_config_cmd(self, cmd, **kwargs) -> None:
        pass

    def check_valid_response(self, msgformat) -> bool:
        return True

    def seconds_to_clock(self, seconds: float) -> int:
        return int(seconds * 1.2e8)

    def estimated_print_time(self, eventtime: float) -> float:
        return eventtime

    def get_constant_float(self, name: str) -> float:
        return float(CONSTANTS[name])

    def get_constants(self) -> dict[str, int]:
        return CONSTANTS

    def get_name(self) -> str:
        return "ace2k"

    def get_non_critical_disconnect_event_name(self) -> str:
        return "ace2k:lost"

    def get_non_critical_reconnect_event_name(self) -> str:
        return "ace2k:back"


class Machine(base.Machine):
    """The printer of the other tests, with the real ace2k."""

    ace2k_options = "auto_load: False\nfollow_default: False"

    def _add_ace(self) -> None:
        self.mcu = self.objects["mcu ace2k"] = AceMcu(self)
        self.tubes = self.mcu.unit
        # The planned moves aren't there, so nor is what ace2k makes of them
        for slot, head in enumerate(self.extruders):
            self.tubes.feed.set_lane_extruder(slot, head.name)
            head.get_name = lambda name=head.name: name
        self.ace_setup(self.mcu)
        self.objects["heaters"].add_sensor_factory = lambda *args: None

    def _read_config(self) -> None:
        super()._read_config()
        self.ace = self.objects["ace2k"]


class ModulesTest(base.Ace2kTest):
    machine = Machine

    def start(self, *args, **kwargs) -> Machine:
        m = super().start(*args, **kwargs)
        self.assertEqual(m.state_message, READY)
        self.assertIsInstance(m.ace, base.ace2k.Ace2k)
        return m

    def starts(self) -> int:
        return self.m.mcu.sent.count("ace2k_feed_start")

    def clears(self) -> int:
        return self.m.mcu.sent.count("ace2k_feed_clear")

    def past(self, tip_mm: float):
        return lambda: self.fake.tip_mm > tip_mm

    def spool_out(self) -> None:
        self.m.mcu.spool_out(0)
        self.run_for(3.0)

    def test_every_loaded_lane_follows(self):
        def setup(mcu: AceMcu) -> None:
            for lane in mcu.lanes:
                lane.spool_in()

        m = self.start({f"lane{n}": IN_HEAD for n in range(1, 5)}, setup)
        self.assertFollows(1, 2, 3, 4)
        self.assertEqual(
            [m.ace.feed.ff.extruder_of(i) for i in range(4)],
            ["extruder", "extruder1", "extruder2", "extruder3"],
        )
        self.run_for(60.0)
        self.assertCounts(starts=4, pauses=0)

    def test_tangle(self):
        for printing in (True, False):
            with self.subTest(printing=printing):
                self.in_head(printing=printing)
                self.end("tangled")
                self.run_for(30.0)
                self.assertCounts(pauses=int(printing), clears=0)
                self.assertSaid("lane1: the spool is tangled")
                self.resume()
                self.run_for(8.0)
                self.assertCounts(pauses=int(printing), clears=1)
                self.assertFollows(1)

    def test_moves_by_hand(self):
        """ace2k holds the follow back until its own move has ended."""
        self.in_head()
        for command in ("ACEK_STOP", "ACEK_FEED LENGTH=20 SPEED=20 WAIT=0"):
            with self.subTest(command):
                self.do(f"{command} LANE=1", 1.0)
                started = self.starts()
                self.run_for(15.0)
                self.assertFollows(1)
                self.assertLessEqual(self.starts(), started + 1)

    def test_link_lost_in_a_print(self):
        for switched_off in (True, False):
            with self.subTest(switched_off=switched_off):
                m = self.in_head(printing=True)
                self.run_to_check()
                m.mcu.unplug()
                self.run_for(0.6)
                self.assertCounts(pauses=1)
                self.run_for(10.0)
                m.mcu.plug_in(switched_off)
                self.run_for(5.0)
                self.resume()
                self.run_for(8.0)
                self.assertCounts(pauses=1)
                self.assertFollows(1)

    def test_the_spool_ends_in_a_print(self):
        """Only an end that has left the ACE costs no pause. If the event of
        it gets lost, ace2k asks the unit again."""

        def unheard(answers: bool):
            return lambda: self.m.mcu.end_unheard("tail_out", answers)

        for name, end, pauses in (
            ("fed out", lambda: self.end("tail_out"), 0),
            ("event lost", unheard(True), 0),
            ("event and answer lost", unheard(False), 1),
            ("stopped", lambda: self.end("stopped"), 1),
            ("stuck", lambda: self.end("stuck"), 1),
            ("link", lambda: self.m.mcu.unplug(), 1),
        ):
            with self.subTest(name):
                m = self.in_head(printing=True)
                self.spool_out()
                self.run_for(20.0)
                self.assertFollows(1)
                end()
                self.run_for(20.0)
                self.assertCounts(pauses=pauses, starts=1)
                self.assertSaid("load another spool", pauses)
                self.assertTrue(self.lane().tool_loaded)
                self.assertEqual(self.lane().loaded_to_hub, bool(pauses))
                if not pauses:  # the ACE isn't needed any more
                    m.mcu.unplug()
                    self.run_for(20.0)
                    self.assertCounts(pauses=0)

    def test_new_spools(self):
        """Two at once at one reader. Then a load, and a tag read again."""
        m = self.start()
        spools = {"04AAAAAA": 7, "04BBBBBB": 8, "04CCCCCC": 9, "04DDDDDD": 10}
        self.spoolman.spools = spools
        tubes = m.mcu.lanes
        for n, uid in zip((1, 2, 3), spools):
            self.put_in(n, uid)
        self.run_for(8.0)
        self.assertSaid("lane2: the ACE holds")
        self.assertEqual(tubes[1].tip_mm, 40.0)
        self.run_for(40.0)
        for n in (1, 2, 3):
            self.assertEqual(self.lane(n).spool_id, n + 6)
            self.assertAlmostEqual(tubes[n - 1].tip_mm, 920.0, delta=8.0)
        self.load()
        self.assertLoaded()

        tubes[1].tag = "04DDDDDD"
        m.mcu.unit.stuck_readers.add(0)
        self.do("ACE_READ_TAG LANE=2")
        self.assertEqual(self.lane(2).spool_id, 10)

        m.mcu.spool_out(2)
        m.set_switch(2, False)
        self.run_for(5.0)
        self.assertIsNone(self.lane(3).spool_id)
        self.put_in(3, tag=None)
        self.run_for(30.0)
        self.assertSaid("lane3: no tag was read")
        self.assertIsNone(self.lane(3).spool_id)
        self.assertCounts(pauses=0)

    def test_an_anycubic_spool_that_is_not_linked(self):
        """ace2k reads its tag page by page, and decodes it."""
        tags = "[ace2k_tag anycubic]\n"
        m = self.start(config=base.CONFIG + tags + "".join(base.LANES))
        self.spoolman.spools = {}
        m.mcu.tag_data = anycubic_tag()
        self.put_in()
        self.run_for(30.0)
        self.assertSaid(
            "lane1: taken from its tag: AC, PLA+, #1a2b3c, nozzle 210 C, bed "
            "55 C. No spool is set: its tag isn't linked"
        )
        lane = self.lane()
        self.assertEqual((lane.material, lane.color), ("PLA+", "#1a2b3c"))
        self.assertEqual((lane.extruder_temp, lane.bed_temp), (210, 55))

    def test_link_lost_with_a_new_spool_on_its_way(self):
        m = self.start()
        self.put_in(tag=None)
        self.run_for(6.0)
        m.mcu.unplug()
        self.run_for(20.0)
        self.assertSaid("the spool wasn't pulled in")
        m.mcu.plug_in()
        self.run_for(20.0)
        self.load()
        self.assertLoaded()

    def test_load_unload_and_eject(self):
        m = self.parked()
        for _ in range(2):  # from an unknown place, and from the park
            self.load()
            self.assertLoaded()
            m.turned.clear()
            self.unload()
            self.assertParked()
            self.assertEqual(m.turned, [*TIP_FORM, TIP_PULL])
        self.do("LANE_UNLOAD LANE=lane1")
        self.assertFalse(self.fake.filled)
        self.assertFalse(self.lane().prep_state or self.lane().loaded_to_hub)
        self.assertCounts(clears=0, pauses=0)

    def test_the_ace_feeds_ahead_all_the_way(self):
        """By ace2k's default, and after its link was lost."""
        for switched_off in (None, False, True):
            with self.subTest(switched_off=switched_off):
                m = self.parked()
                if switched_off is not None:
                    m.mcu.unplug()
                    self.run_for(5.0)
                    m.mcu.plug_in(switched_off)
                    self.run_for(5.0)
                ahead = m.ace.feed.ff
                seen = []

                def see(ahead=ahead, seen=seen) -> None:
                    followers = ahead._followers("extruder")
                    seen.append((followers, ahead.on[0], ahead.held))

                self.load(when=self.past(self.fake.gears_mm + 60.0), then=see)
                self.assertLoaded()
                self.assertEqual(seen, [([0], True, set())])

    def test_load_with_the_link_lost(self):
        m = self.parked()
        for tip_mm in (600.0, 1200.0, 1650.0):
            with self.subTest(tip_mm):
                m.console.clear()
                self.load(
                    when=self.past(tip_mm),
                    then=lambda: m.mcu.unplug(silence_s=5.0),
                )
                self.assertFailed("!! lane1: the ACE ", False)
                m.mcu.plug_in()
                starts = self.starts()
                self.run_for(30.0)
                self.assertCounts(starts=starts)
                self.load()
                self.assertLoaded()
                self.unload()

    def test_unload_with_the_link_lost(self):
        for name, when, stays in (
            ("forming", lambda: TIP_FORM[0] in self.m.turned, True),
            ("rewind", lambda: self.fake.mode == "rolling_back", False),
        ):
            with self.subTest(name):
                m = self.in_head()
                self.unload(
                    when=when, then=lambda m=m: m.mcu.unplug(silence_s=5.0)
                )
                self.assertFailed("!! lane1: the ACE ", stays)
                m.mcu.plug_in()
                self.run_for(5.0)
                if stays:
                    self.do("UNSET_LANE_LOADED", 10.0)
                self.load()
                self.assertLoaded()

    def test_load_with_an_end_lost(self):
        for answers in (True, False):
            with self.subTest(answers=answers):
                m = self.parked()
                self.load(
                    when=self.past(1505.0),
                    then=lambda m=m, a=answers: m.mcu.end_unheard("done", a),
                )
                self.assertEqual(self.lane().tool_loaded, answers)
                self.assertSaid(
                    "did not say how its move ended", int(not answers)
                )
                self.load()
                self.assertLoaded()

    def test_unload_with_an_empty_slot(self):
        """The ACE holds the end, or its gear turns on nothing."""
        for end_mm, held in ((20.0, True), (DRIVE_MM + 100.0, False)):
            with self.subTest(held=held):
                m = self.in_head()
                m.mcu.spool_out(0)
                self.fake.end_mm = end_mm
                self.end("stopped")
                self.run_for(3.0)
                self.unload()
                lane = self.lane()
                self.assertFalse(lane.tool_loaded or lane.loaded_to_hub)
                self.assertFalse(lane.prep_state)
                self.assertSaid("pull it out by hand", int(not held))
                self.assertEqual(self.fake.tip_mm <= 0.0, held)
                self.assertSaid("!! lane1", 0)

    def test_an_error_is_cleared_once(self):
        self.parked()
        self.fake.mode, self.fake.error = "error", "stuck"
        self.load()
        self.assertLoaded()
        self.assertCounts(clears=1)

    def test_calibrate(self):
        """ace2k takes the lane as the driver hands it over. Only its measuring
        is replaced."""
        m = self.in_head()
        self.assertSaid("Not calibrated yet")
        m.objects["gcode"].register_command(
            "_ACE_AUTOLOAD_DOCK", lambda gcmd: None
        )

        def extrude(cal, run, length: float, speed: float) -> None:
            run.marks += [(10.0 * i, 9.6 * i) for i in range(20)]

        with base.patch(EncoderCalibration, "_extrude", extrude):
            self.do("ACE_CALIBRATE LANE=1 CONFIRM=1")
        lane = m.ace.get_status(0.0)["lanes"][0]
        self.assertEqual(lane["scale_source"], "calibrated")
        self.assertAlmostEqual(lane["encoder_scale"], 1.2856, places=3)
        self.assertSaid("Run SAVE_CONFIG to keep it")
        self.assertFollows(1)

    def test_drying(self):
        m = self.start()
        idle = {"temperature": 30.0, "humidity": 20.0}
        self.assertEqual(self.row(), {**idle, "target": 0, "speed": 0.0})
        self.dry(50)
        self.assertEqual(m.ace.dryer.status()["state"], "idle")  # not yet
        self.assertEqual(self.row()["target"], 50)
        m.mcu.unplug()
        self.run_for(60.0)
        self.assertSaid("was drying at 50 C")
        unknown = {"temperature": None, "humidity": None}
        self.assertEqual(self.row(), {**unknown, "target": 50, "speed": 1.0})
        m.mcu.plug_in(switched_off=True)  # that ended the cycle
        self.run_for(10.0)
        self.assertEqual(self.row()["target"], 0)

    def test_cable_pulled_soon_after_the_start_of_drying(self):
        """The old "idle" stays in ace2k until Kalico notices the silence."""
        for after_s in (0.5, 1.5, 3.0, 4.5):
            with self.subTest(after_s=after_s):
                m = self.start()
                self.dry(50, after_s)
                m.mcu.unplug(silence_s=5.0)
                for _ in range(20):
                    self.run_for(1.0)
                    self.assertEqual(self.row()["target"], 50)
                self.assertSaid("was drying at 50 C")

    def test_absent_at_the_start_and_back_later(self):
        def setup(mcu: AceMcu) -> None:
            mcu.non_critical_disconnected = True

        m = self.start({"lane1": IN_HEAD}, setup)
        self.assertTrue(self.unit.absent)
        self.assertIsNone(self.unit.get_status()["dryer"]["target"])
        self.fake.spool_in()
        m.mcu.plug_in(switched_off=True)
        self.run_for(10.0)
        self.assertTrue(m.ace.link.online)
        self.assertSaid("Restart Klipper to use its lanes")
        self.assertCounts(starts=0)


if __name__ == "__main__":
    logging.disable(logging.CRITICAL)
    unittest.main(warnings="ignore")
