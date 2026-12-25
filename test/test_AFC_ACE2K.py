"""The AFC_ACE2K unit: start, restart, follow, pausing, link, drying.

Kalico's config, reactor and G-code are real, and so is AFC. The ACE is
fake_ace2k.py, and time is virtual, so hours pass in no time.

Runs under pytest, and as a script where Kalico's C code can't be built.
"""

from __future__ import annotations

import inspect
import json
import logging
import os
import pathlib
import sys
import tempfile
import types
import unittest
from unittest import mock

HERE = pathlib.Path(__file__).resolve().parent
sys.path[:0] = [str(HERE.parent), str(HERE)]

if sys.platform != "linux":  # Kalico's C code doesn't build there
    sys.modules["klippy.chelper"] = mock.MagicMock()

import klippy.compat  # noqa: E402

klippy.compat.install()

import fake_ace2k  # noqa: E402
from extras.AFC import State  # noqa: E402
from extras.AFC_ACE2K_moves import TEXT  # noqa: E402
from extras.AFC_lane import AFCLane, AFCLaneState  # noqa: E402
from fake_ace2k import (  # noqa: E402
    NO_ANSWER,
    End,
    FakeAce2k,
    FakeSpoolman,
)

import klippy.printer  # noqa: E402
from extras import (  # noqa: E402
    ace2k,
    ace2k_dryer,
    ace2k_feed,
    ace2k_feed_proto,
    ace2k_link,
)
from klippy import configfile, reactor  # noqa: E402

patch = mock.patch.object
READY = klippy.printer.message_ready
PARK_MM = 313.0
TAG, OTHER_TAG = "04AAAAAAAAAAAA", "04BBBBBBBBBBBB"
NO_TAG = "no tag was read"
SET_TARGET = "SET_TEMPERATURE_FAN_TARGET TEMPERATURE_FAN=ACE_1 TARGET="

CONFIG = """
[AFC]
VarFile: {vars}
track_filament_weight: False
[AFC_prep]
enable: True
[ace2k]
{ace2k}
[AFC_ACE2K ACE_1]
{unit}
"""
LANE = """
[AFC_lane lane{n}]
unit: ACE_1:{n}
extruder: extruder{i}
hub: ACE_1_hub{n}
map: T{i}
[AFC_hub ACE_1_hub{n}]
switch_pin: virtual
[AFC_extruder extruder{i}]
extruder_name: extruder{suffix}
creator5_tool_index: {i}
pin_tool_start: PA{i}
[filament_motion_sensor fm_ex{i}]
switch_pin: PB{i}
extruder: extruder{suffix}
detection_length: 50
pause_on_runout: False
runout_gcode: C5_WHEEL_CLOG TOOL={i}
"""
LEAD_S = 0.25  # how far ahead Kalico queues what follows a pause
LANES = [LANE.format(n=i + 1, i=i, suffix=i if i else "") for i in range(4)]


class VirtualReactor(reactor.SelectReactor):
    """Kalico's reactor, on a clock that jumps to the next thing to do."""

    def __init__(self, uptime: float) -> None:
        super().__init__()
        self.now = uptime
        self.monotonic = lambda: self.now

    def _dispatch_loop(self) -> None:
        while self._process:
            self._got_pipe_signal(self.now)
            if self._check_timers(self.now, False) > 0.0:
                self.now = max(self.now, self._next_timer)

    def run_for(self, seconds: float) -> None:
        self.register_callback(lambda e: self.end(), self.now + seconds)
        self.run()


class FakeHeater:
    """It heats by 5 C a second, and cools by 2 as the real one does."""

    # The printer's config lets a cold head turn
    min_extrude_temp, can_extrude = -200.0, True

    def __init__(self, reactor) -> None:
        self.reactor = reactor
        self.temp, self.target_temp, self.since = 25.0, 0.0, 0.0

    def set(self, temp: float) -> None:
        self.temp = self.now()
        self.target_temp, self.since = temp, self.reactor.monotonic()

    def now(self) -> float:
        seconds = self.reactor.monotonic() - self.since
        target = max(self.target_temp, 25.0)
        if target > self.temp:
            return min(target, self.temp + 5.0 * seconds)
        return max(target, self.temp - 2.0 * seconds)

    def get_temp(self, eventtime: float) -> tuple[float, float]:
        return self.now(), self.target_temp

    def get_name(self) -> str:
        return "extruder"


class FakeExtruder:
    def __init__(self, name: str, reactor) -> None:
        self.name = name
        self.heater = FakeHeater(reactor)
        self.e_mm = 0.0

    def find_past_position(self, print_time: float) -> float:
        return self.e_mm

    def get_heater(self) -> FakeHeater:
        return self.heater


class Machine(klippy.printer.Printer):
    """A printer with four heads and the pretend ACE."""

    ace2k_options = ""

    def __init__(self, config: str, ace_setup, uptime: float) -> None:
        self.dir = tempfile.TemporaryDirectory()
        self.vars = pathlib.Path(self.dir.name) / "AFC.var"
        path = pathlib.Path(self.dir.name) / "printer.cfg"
        config = config.replace("{vars}", str(self.vars))
        path.write_text(config.replace("{ace2k}", self.ace2k_options))
        self.gcode_fd = os.open(os.devnull, os.O_RDWR)
        start_args = {
            "config_file": str(path),
            "gcode_fd": self.gcode_fd,
            "apiserver": None,
        }
        super().__init__(VirtualReactor(uptime), None, start_args)
        self.ace_setup = ace_setup
        self.extruders = [
            FakeExtruder(f"extruder{i or ''}", self.reactor) for i in range(4)
        ]
        self.mounted = 0  # the head, from 0
        self.at_bucket = False
        self.wipe_s = 7.0
        self.print_state = "standby"
        self.fan_speed = 0.3
        self.pause_error: str | None = None
        self.e_mm = 0.0
        self.moves: list[tuple[float, float]] = []  # that wait
        self.queue_end = 0.0  # of the wipe's moves and the fan's changes
        # What happened: the extruder's moves with the temperature at each, the
        # fan's speeds with the heater's target at each
        self.turned: list[tuple[float, float]] = []
        self.temps: list[float] = []
        self.fan_speeds: list[float] = []
        self.fan_targets: list[float] = []
        # For each wipe: when, the heater's target, and the moves before it
        self.wipes: list[tuple[float, float, int]] = []
        self.most_hot = 0  # heads at a time
        self.pauses = 0
        self.clogs: list[int] = []  # the wheel alarms that ran
        self.console: list[str] = []
        self.objects["gcode"].register_output_handler(self.console.append)

    def _read_config(self) -> None:
        pconfig = self.objects["configfile"] = configfile.PrinterConfig(self)
        config = pconfig.read_main_config()
        self._load_modules(config)
        self.load_object(config, "danger_options")
        self._add_fakes()
        self._add_commands()
        self._add_ace()
        self.tubes.head_switch = self.set_switch
        for section in config.get_prefix_sections(""):
            self.load_object(config, section.get_name(), None)
        for i, lane in enumerate(self.tubes.fake_lanes):
            if f"AFC_lane lane{i + 1}" in self.objects:
                lane.on_pulse = lambda w=self.wheel(i): w.encoder_event(
                    self.reactor.monotonic(), 1
                )
                self.tubes.show_switch(i)
        pconfig.check_unused_options(config, True)
        self.afc = self.objects["AFC"]
        self.afc.handle_moonraker_connect = lambda: None
        self.afc.logger.send_callback = self.console.append
        self.afc.function.log_toolhead_pos = lambda *args: None
        self.afc.restore_pos = lambda *args, **kwargs: None
        self.afc.moonraker = mock.MagicMock()
        self.afc.print_data_metadata = mock.MagicMock()

    def _add_fakes(self) -> None:
        names = "mcu pins buttons query_endstops homing stepper_enable"
        for name in f"{names} toolhead idle_timeout gcode_move".split():
            self.objects[name] = mock.MagicMock()
        for head in self.extruders:
            self.objects[head.name] = head
        self.objects["mcu"].estimated_print_time = lambda eventtime: eventtime
        toolhead = self.objects["toolhead"]
        toolhead.get_extruder = lambda: self.extruders[self.mounted]
        toolhead.get_status.return_value = {
            "homed_axes": "xyz",
            "axis_maximum": (220.0, 220.0, 220.0, 0.0),
        }
        toolhead.get_kinematics.return_value = toolhead
        toolhead.wait_moves = self._wait_moves
        gcode_move = self.objects["gcode_move"]
        gcode_move.last_position = [0.0] * 4
        gcode_move.move_with_transform = self._move
        idle = self.objects["idle_timeout"]
        idle.idle_timeout = 600.0
        idle.get_status.return_value = {"state": "Printing"}
        fake = types.SimpleNamespace
        self.objects["heaters"] = fake(
            available_sensors=[], set_temperature=self._set_temperature
        )
        self.objects["fan_generic fanM106"] = fake(
            get_status=lambda e: {"speed": self.fan_speed}
        )
        self.objects["creator5_toolchanger"] = fake(
            attached_tool_from_pins=lambda: self.mounted
        )
        self.objects["print_stats"] = fake(
            get_status=lambda e: {"state": self.print_state, "filename": "x"}
        )
        self.objects["pause_resume"] = fake(
            # The file stops, and the state changes, after the running G-code
            send_pause_command=lambda: self.reactor.pause(
                self.reactor.now + 0.2
            ),
            get_status=lambda e: {"is_paused": self.print_state == "paused"},
        )

    def _add_commands(self) -> None:
        for name, command in {
            "PAUSE": self._cmd_pause,
            "RESUME": self._cmd_resume,
            "SET_FAN_SPEED": self._cmd_fan,
            "C5_MOVE_TO_PURGE_BUCKET": self._cmd_bucket,
            "C5_PURGE_WIPE_NOW": self._cmd_wipe,
            "C5_WHEEL_CLOG": lambda gcmd: self.clogs.append(
                gcmd.get_int("TOOL")
            ),
            "ACTIVATE_EXTRUDER": lambda gcmd: None,
            "SET_IDLE_TIMEOUT": lambda gcmd: None,
            "M104": lambda gcmd: None,
        }.items():
            self.objects["gcode"].register_command(name, command)

    def _add_ace(self) -> None:
        """``tubes`` is where the heads find the filament."""
        ace = self.ace = self.tubes = self.objects["ace2k"] = FakeAce2k(self)
        self.ace_setup(ace)
        gcode = self.objects["gcode"]
        gcode.register_command(
            "ACEK_RFID_FORGET",
            lambda gcmd: ace.forget_tag(gcmd.get_int("LANE") - 1),
        )
        gcode.register_command("ACEK_HEALTH", lambda gcmd: ace.reset_readers())

    def _cmd_pause(self, gcmd) -> None:
        """As the printer's own macro: the heads cool until RESUME."""
        self.pauses += 1
        self.print_state = "paused"
        self.paused_at = [head.heater.target_temp for head in self.extruders]
        for head in self.extruders:
            if head.heater.target_temp > 40.0:
                head.heater.set(40.0)
        if self.pause_error:
            raise gcmd.error(self.pause_error)

    def _cmd_resume(self, gcmd) -> None:
        """As the printer's: heat, purge 20 mm, and only then print."""
        for head, temp in zip(self.extruders, self.paused_at):
            head.heater.set(temp)
        heater = self.extruders[self.mounted].heater
        while heater.now() < heater.target_temp - 2.0:
            self.reactor.pause(self.reactor.now + 1.0)
        self.moves.append((20.0, 5.0))
        self._wait_moves()
        self.print_state = "printing"

    def _cmd_fan(self, gcmd) -> None:
        self.fan_speeds.append(gcmd.get_float("SPEED"))
        self._queue_fan(self.fan_speeds[-1])
        heater = self.extruders[self.mounted].heater
        self.fan_targets.append(heater.target_temp)

    def _queue_fan(self, speed: float) -> None:
        """It changes after the moves before it. Until then its status shows
        the old speed."""
        self.queue_end = max(self.queue_end, self.reactor.now + LEAD_S)
        self.reactor.register_callback(
            lambda eventtime: setattr(self, "fan_speed", speed),
            self.queue_end - 0.01,
        )

    def _cmd_bucket(self, gcmd) -> None:
        self.at_bucket = True

    def _cmd_wipe(self, gcmd) -> None:
        """As the real one: it only queues, and puts the fan back."""
        assert self.at_bucket
        heater = self.extruders[self.mounted].heater
        self.wipes.append(
            (self.reactor.now, heater.target_temp, len(self.turned))
        )
        if self.wipe_s:
            before = self.fan_speed
            self._queue_fan(1.0)
            self.queue_end += self.wipe_s
            self._queue_fan(before)

    def _set_temperature(self, heater, temp, wait=False) -> None:
        heater.set(temp)
        hot = sum(e.heater.target_temp > 0.0 for e in self.extruders)
        self.most_hot = max(self.most_hot, hot)

    def _move(self, newpos, speed: float) -> None:
        mm, self.e_mm = newpos[3] - self.e_mm, newpos[3]
        if mm:
            assert self.at_bucket and speed > 0.0
            self.moves.append((mm, speed))

    def _wait_moves(self) -> None:
        if self.queue_end > self.reactor.now:
            self.reactor.pause(self.queue_end)
        while self.moves:
            mm, speed = self.moves.pop(0)
            self.turned.append((mm, speed))
            slot, feed = self.mounted, self.tubes.feed
            head = self.extruders[slot]
            self.temps.append(head.heater.now())
            feed.head_starts(slot, mm)
            seconds = abs(mm) / speed
            steps = max(1, round(seconds / fake_ace2k.STEP_S))
            for _ in range(steps):
                self.reactor.pause(self.reactor.monotonic() + seconds / steps)
                head.e_mm += mm / steps
                feed.head_turns(slot, mm / steps, mm)
            feed.head_stops(slot, mm)

    def set_switch(self, slot: int, on: bool) -> None:
        self.head(slot).tool_start_state = on

    def head(self, slot: int):
        return self.objects[f"AFC_extruder extruder{slot}"]

    def wheel(self, slot: int):
        return self.objects[f"filament_motion_sensor fm_ex{slot}"]

    def saved(self) -> dict:
        """The lanes in AFC's file, once its thread has written it."""
        self.afc._var_write_queue.put(self.afc.sentinel)
        self.afc._var_write_thread.join()
        saved = json.loads(pathlib.Path(f"{self.vars}.unit").read_text())
        return saved["ACE_1"]

    def close(self) -> None:
        self.send_event("klippy:disconnect")
        self.reactor.finalize()
        os.close(self.gcode_fd)
        self.dir.cleanup()


def saved_lane(**values) -> dict:
    """What AFC saves of a lane with a spool that the ACE took in."""
    return {
        "spool_id": None,
        "material": "PLA",
        "color": "#112233",
        "weight": 500,
        "loaded_to_hub": True,
        "tool_loaded": False,
        **values,
    }


IN_HEAD = saved_lane(tool_loaded=True)


def refusal(reason: str) -> Exception:
    return ace2k_link.FeedRefused(0, "feed", reason)


class Ace2kTest(unittest.TestCase):
    """What every test here needs. ``n`` is a lane as the user counts, 1 to 4,
    and ``self.fake`` is the filament of lane 1."""

    machine = Machine
    may_fault = False  # an "unexpected error" fails a test

    def start(
        self,
        lanes=None,
        setup=lambda ace: None,
        heads=None,
        unit="",
        config=CONFIG + "".join(LANES),
        uptime=1000.0,
        prep=True,
    ) -> Machine:
        """Start Klipper. ``lanes`` is what AFC saved: {"lane1": {...}}.

        ``heads`` is what it saved of the heads, by default what fits."""
        lanes = lanes or {}
        config = config.replace("{unit}", unit)
        m = self.m = self.machine(config, setup, uptime)
        self.addCleanup(m.close)
        self.addCleanup(self._check_machine, m)
        if heads is None:
            heads = {
                f"extruder{int(name[-1]) - 1}": name
                for name, lane in lanes.items()
                if lane["tool_loaded"]
            }
        heads = {head: {"lane_loaded": lane} for head, lane in heads.items()}
        saved = {"ACE_1": lanes, "system": {"extruders": heads}}
        pathlib.Path(f"{m.vars}.unit").write_text(json.dumps(saved))
        self.run_for(30.0)
        if m.state_message == READY:
            self.unit = m.objects["AFC_ACE2K ACE_1"]
            self.fake = m.tubes.fake_lanes[0]
            self.spoolman = FakeSpoolman(m.afc, {TAG: 7, OTHER_TAG: 8})
            if prep:
                self.do("PREP", 20.0)
        return m

    def _check_machine(self, m: Machine) -> None:
        if not self.may_fault:
            faults = [line for line in m.console if "unexpected error" in line]
            self.assertEqual(faults, [])
        # Kalico turns a cold head here. The last pull of a tip is at 185 C
        self.assertGreaterEqual(min(m.temps, default=210.0), 180.0)

    def parked(self, tip_mm: float = PARK_MM, lane=None, **kwargs) -> Machine:
        """Lane 1 has a spool, with its tip there. After a start the driver
        doesn't know where."""

        def setup(ace) -> None:
            ace.fake_lanes[0].spool_in()
            ace.fake_lanes[0].tip_mm = tip_mm

        return self.start({"lane1": lane or saved_lane()}, setup, **kwargs)

    def in_head(self, material="PLA", printing=False, **kwargs) -> Machine:
        """Lane 1 is in the mounted head, and follows."""
        lane = dict(IN_HEAD, material=material)
        m = self.parked(912.0 + 705.0 + 72.0, lane, **kwargs)
        self.assertTrue(m.ace.feed.in_follow(0))
        if printing:
            m.print_state = "printing"
        return m

    def lane(self, n: int = 1) -> AFCLane:
        return self.m.afc.lanes[f"lane{n}"]

    # What happens

    def run_for(self, seconds: float) -> None:
        self.m.reactor.run_for(seconds)

    def run_to_check(self) -> None:
        """Until just after the check. The next one is a second away."""
        wake = self.unit._check_timer.waketime
        self.run_for(wake - self.m.reactor.now + 0.001)

    def background(self, job, *args) -> None:
        self.m.reactor.register_callback(lambda eventtime: job(*args))

    def do(
        self, command: str, seconds=400.0, error=None, when=None, then=None
    ) -> None:
        """Type a command and let it end, with this error or none.

        ``then`` runs once, as soon as ``when`` is true."""
        r, errors, done = self.m.reactor, [], []

        def run() -> None:
            try:
                self.m.objects["gcode"].run_script(command)
            except self.m.command_error as e:
                errors.append(str(e))
            done.append(True)

        def watch(eventtime: float) -> float:
            if not when():
                return eventtime + 0.02
            then()
            return r.NEVER

        if when is not None:
            r.register_timer(watch, r.NOW)
        self.background(run)
        self.run_for(seconds)
        self.assertTrue(done, "it still runs")
        self.assertEqual(len(errors), error is not None, errors)
        self.assertIn(error or "", "".join(errors))

    def load(self, **kwargs) -> None:
        self.do("TOOL_LOAD LANE=lane1", **kwargs)

    def unload(self, **kwargs) -> None:
        self.do("TOOL_UNLOAD LANE=lane1", **kwargs)

    def resume(self) -> None:
        self.m.print_state = "printing"
        self.run_for(1.5)

    def end(self, kind: str, **how) -> None:
        """End what the ACE runs for lane 1."""
        self.m.tubes.end_run(0, kind, **how)

    def run_out(self, fed_out: bool) -> None:
        """The spool of lane 1 ends. ``fed_out``: and has left the ACE."""
        self.fake.spool_out()
        self.run_for(3.0)
        if fed_out:
            self.end("tail_out")
            self.run_for(3.0)

    def put_in(self, n: int = 1, tag: str | None = TAG):
        fake = self.m.tubes.fake_lanes[n - 1]
        fake.spool_in()
        fake.encoder_mm, fake.tag = 0.0, tag
        return fake

    def dry(self, target: int, seconds: float = 1.0, **kwargs) -> None:
        """Set the target just after a report: the next one is 5 s away."""
        self.run_for(5.0 - self.m.reactor.now % 5.0 + 0.2)
        self.do(f"{SET_TARGET}{target}", seconds, **kwargs)

    def row(self) -> dict:
        """What Fluidd shows of the dryer."""
        return self.m.objects["temperature_fan ACE_1"].get_status(0.0)

    # What there is to see

    def said(self, text: str) -> int:
        return sum(text in line for line in self.m.console)

    def starts(self) -> int:
        return sum(call[0] == "start" for call in self.m.ace.feed.calls)

    def clears(self) -> int:
        return sum(call[0] == "clear" for call in self.m.ace.feed.calls)

    def fed(self) -> list[tuple]:
        """The moves of lane 1, not its follows: mode, length, speed."""
        return [
            call[2:]
            for call in self.m.ace.feed.calls
            if call[:2] == ("start", 0) and call[2] != "assist_both"
        ]

    def modes(self, n: int = 1) -> list[str]:
        calls = self.m.ace.feed.calls
        return [call[2] for call in calls if call[:2] == ("start", n - 1)]

    def mode(self) -> str | None:
        """What the ACE does for lane 1 now."""
        return self.fake.run and self.fake.run.move.mode

    def assertSaid(self, text: str, times: int = 1) -> None:
        self.assertEqual(self.said(text), times, (text, self.m.console[-5:]))

    def assertCounts(self, **want: int) -> None:
        """Of pauses, starts (of moves and follows) and clears (of errors)."""
        have = {"pauses": self.m.pauses}
        have.update(starts=self.starts(), clears=self.clears())
        self.assertEqual({name: have[name] for name in want}, want)

    def assertFollows(self, *lanes: int) -> None:
        follows = [n for n in range(1, 5) if self.m.ace.feed.in_follow(n - 1)]
        self.assertEqual(follows, list(lanes))

    def assertRefused(self, text: str, **kwargs) -> None:
        """Klipper doesn't start, and says why."""
        m = self.start(**kwargs)
        self.assertNotEqual(m.state_message, READY)
        self.assertIn(text, m.state_message)

    def assertLoaded(self) -> None:
        lane = self.lane()
        self.assertTrue(lane.tool_loaded and lane.loaded_to_hub)
        self.assertEqual(self.m.head(0).lane_loaded, "lane1")
        self.assertEqual(lane.status, AFCLaneState.TOOLED)
        self.assertEqual(self.fake.tip_mm, self.fake.nozzle_mm)
        self.assertTrue(self.m.ace.feed.in_follow(0))
        self.assertTrue(lane.raw_load_state)
        self.assertEqual(self.m.afc.current_state, State.IDLE)

    def assertParked(self, within: float = 30.0) -> None:
        lane = self.lane()
        self.assertFalse(lane.tool_loaded)
        self.assertTrue(lane.loaded_to_hub and lane.prep_state)
        self.assertIsNone(self.m.head(0).lane_loaded)
        self.assertEqual(lane.status, AFCLaneState.LOADED)
        self.assertEqual(lane.material, "PLA")
        self.assertAlmostEqual(self.fake.tip_mm, PARK_MM, delta=within)
        self.assertIsNone(self.fake.run)
        self.assertEqual(self.m.afc.current_state, State.IDLE)

    def assertFailed(self, text: str, tool_loaded: bool) -> None:
        """A load or an unload said this once, and nothing moves any more."""
        self.assertSaid(text)
        self.assertEqual(self.lane().tool_loaded, tool_loaded)
        self.assertNotIn(self.mode(), ("feed", "rollback", "unload"))
        self.assertEqual(self.m.afc.current_state, State.IDLE)
        self.assertEqual(self.m.state_message, READY)

    def assertHeadLeft(self) -> None:
        """No heat, and the fan as it was."""
        self.assertEqual(self.m.extruders[0].heater.target_temp, 0.0)
        self.assertEqual(self.m.fan_speed, 0.3)


class FakeTest(unittest.TestCase):
    """The fake must not drift away from ace2k."""

    def test_calls_match(self):
        def arguments(cls: type, name: str) -> list[tuple]:
            parameters = inspect.signature(getattr(cls, name)).parameters
            return [
                (p.name, p.kind, p.default is p.empty)
                for p in parameters.values()
            ]

        feed = "start_move stop clear move_wait_s in_follow is_following"
        for fake, real, names in (
            (
                fake_ace2k.FakeFeed,
                ace2k_feed.Ace2kFeed,
                f"{feed} follow_paused set_lane_extruder",
            ),
            (fake_ace2k.FakeDryer, ace2k_dryer.Ace2kDryer, "start stop status"),
            (fake_ace2k.FakeLink, ace2k_link.Link, "check"),
        ):
            for name in names.split():
                with self.subTest(name):
                    self.assertEqual(
                        arguments(fake, name), arguments(real, name)
                    )
        for name in ("online", "absent"):
            real = inspect.getattr_static(ace2k_link.Link, name)
            self.assertIsInstance(real, property)

    def test_words_match(self):
        """Those of the fake, and those that the driver has a text for."""
        kinds = set(ace2k_feed_proto.KIND_NAMES.values())
        ends = {*fake_ace2k.END_KIND.values(), "unloaded", "tail_out"}
        self.assertLessEqual(ends | {"stopped", "stopped_link"}, kinds)
        words = kinds | ace2k_feed_proto.ERROR_KIND_NAMES
        words |= set(ace2k_feed_proto.REFUSAL_NAMES.values())
        self.assertLessEqual(set(TEXT), words)
        states = set(ace2k_dryer.STATE_NAMES.values())
        self.assertLessEqual({"idle", "starting", "heating"}, states)

    def test_status_fields_match(self):
        modules = (ace2k, ace2k_feed, ace2k_dryer)
        source = "".join(inspect.getsource(module) for module in modules)
        fake = FakeAce2k(mock.MagicMock())
        status = fake.get_status(0.0)
        for key in [*status, *status["lanes"][0], *status["dryer"]]:
            with self.subTest(key):
                self.assertIn(f'"{key}"', source)


class ConfigTest(Ace2kTest):
    def test_start(self):
        m = self.start()
        # Fluidd looks for "AFC_" + type + " " + name
        self.assertIn(f"AFC_{self.unit.type} {self.unit.name}", m.objects)
        self.assertTrue(self.unit.stepperless_drive)
        lanes = ["lane1", "lane2", "lane3", "lane4"]
        self.assertEqual(self.unit.get_status()["lanes"], lanes)
        self.assertEqual(
            m.ace.feed.extruders,
            {0: "extruder", 1: "extruder1", 2: "extruder2", 3: "extruder3"},
        )

    def test_lanes_that_do_not_fit(self):
        one, two = CONFIG + LANES[0], LANES[1]
        slot = "needs its slot, 1 to 4"
        for text, config in (
            ("needs an [ace2k] section", one.replace("[ace2k]\n{ace2k}\n", "")),
            (slot, one.replace("ACE_1:1", "ACE_1")),
            (slot, one.replace("ACE_1:1", "ACE_1:0")),
            (slot, one.replace("ACE_1:1", "ACE_1:5")),
            (slot, one.replace("ACE_1:1", "ACE_1:x")),
            ("have the same slot", one + two.replace("ACE_1:2", "ACE_1:1")),
            (
                "not support multiplexing",
                one + two.replace("extruder: extruder1", "extruder: extruder0"),
            ),
            ("needs pin_tool_start", one.replace("pin_tool_start: PA0", "")),
        ):
            with self.subTest(text, config=config):
                self.assertRefused(text, config=config)

    def test_ace2k_must_not_start_moves_itself(self):
        for option in ("auto_load", "follow_default"):
            with self.subTest(option):
                self.assertRefused(
                    f"[ace2k] needs {option}: False",
                    setup=lambda ace, o=option: setattr(ace.feed, o, True),
                )

    def test_options(self):
        self.start(
            unit="speed: 70\ntube_length: 413\ntip_temps: PLA:205\n"
            "no_auto_unload: TPU\ndryer_duration: 60\n"
            "max_dryer_temperature: 55"
        )
        for option, value in (
            ("tube_length", 412),  # an unload would rewind less than nothing
            ("max_dryer_temperature", 66),
            ("multiplex", True),
            # These fit the printer and are not for users
            ("follow_grace", 5),
            ("gears_length", 5),
            ("park_depth", 5),
        ):
            with self.subTest(option):
                self.assertRefused(option, unit=f"{option}: {value}")


class AbsentTest(Ace2kTest):
    @staticmethod
    def away(ace) -> None:
        ace.link.absent = True

    @staticmethod
    def comes_soon(ace) -> None:
        """After 10 s, as USB does after power on."""
        ace.link.absent = True
        ace.reactor.register_callback(
            lambda e: setattr(ace.link, "absent", False), ace.reactor.now + 10.0
        )

    def test_heads_work_alone(self):
        m = self.start({"lane1": IN_HEAD}, self.away)
        self.assertEqual((m.afc.units, m.afc.lanes, m.afc.hubs), ({}, {}, {}))
        self.assertNotIn("AFC_hub ACE_1_hub1", m.objects)
        self.assertNotIn("AFC_lane lane1", m.objects)
        self.assertEqual(m.head(0).lanes, {})
        self.assertFalse(self.unit.get_status()["ace_connected"])
        self.assertSaid("the heads work without it")
        # AFC keeps what it saved of them
        self.assertEqual(m.afc.absent_unit_vars["ACE_1"]["lane1"], IN_HEAD)

    def test_it_comes_later(self):
        m = self.start(setup=self.away)
        m.ace.link_up()
        self.run_for(5.0)
        self.assertSaid("Restart Klipper to use its lanes")
        self.assertFalse(self.unit.get_status()["ace_connected"])
        self.assertEqual(m.ace.feed.calls, [])

    def test_only_a_cold_boot_waits_for_usb(self):
        for uptime, setup, absent in (
            (30.0, self.comes_soon, False),
            (30.0, self.away, True),
            (500.0, self.comes_soon, True),
        ):
            with self.subTest(uptime=uptime, absent=absent):
                self.start(setup=setup, uptime=uptime, prep=False)
                self.assertEqual(self.unit.absent, absent)
                self.assertEqual(len(self.unit.lanes), 0 if absent else 4)


class RestartTest(Ace2kTest):
    @staticmethod
    def fill(*lanes: int):
        def setup(ace) -> None:
            for n in lanes:
                ace.fake_lanes[n - 1].spool_in()

        return setup

    def test_every_kind_of_lane(self):
        lanes = {"lane1": IN_HEAD, "lane4": IN_HEAD}
        lanes |= {"lane2": saved_lane(), "lane3": saved_lane()}
        m = self.start(lanes, self.fill(1, 2, 4))
        states = [
            (
                *(lane.prep_state, lane.loaded_to_hub, lane.tool_loaded),
                *(lane.status, lane.material, lane.current_led_state),
            )
            for lane in m.afc.lanes.values()
        ]
        tooled, loaded, none = "Tooled", "Loaded", "None"
        self.assertEqual(
            states,
            [
                (True, True, True, tooled, "PLA", "tool_loaded"),
                (True, True, False, loaded, "PLA", "loaded"),
                (False, False, False, none, "", "not_ready"),  # taken out
                (True, True, True, loaded, "PLA", "tool_loaded_idle"),
            ],
        )
        self.assertEqual(
            m.afc.tool_cmds, {f"T{i}": f"lane{i + 1}" for i in range(4)}
        )
        self.assertFollows(1, 4)
        self.assertSaid("ACE_1 ready")
        self.assertSaid("mounted")
        self.assertSaid("parked")

    def test_what_afc_leaves_to_the_unit(self):
        lanes = {"lane1": dict(IN_HEAD, spool_id=7)}
        m = self.start(lanes, self.fill(1), prep=False)
        m.afc.spoolman = None
        with (
            patch(m.afc.spool, "set_active_spool") as active,
            patch(AFCLane, "send_lane_data") as send,
            patch(AFCLane, "enable_buffer") as weight,
            patch(AFCLane, "set_afc_prep_done") as done,
        ):
            self.do("PREP", 10.0)
        active.assert_called_with(7)
        weight.assert_called_once()
        self.assertEqual((send.call_count, done.call_count), (4, 4))
        for n in range(4):
            self.assertIn(f"T{n}", m.objects["gcode"].ready_gcode_handlers)

    def test_filament_in_the_head_only(self):
        """The slot is empty, or has a new spool. A follow would push that
        into the old piece."""
        out = dict(IN_HEAD, loaded_to_hub=False)
        for saved, filled in ((IN_HEAD, False), (out, True)):
            with self.subTest(filled=filled):
                self.start({"lane1": saved}, self.fill(*[1] * filled))
                lane = self.lane()
                self.assertTrue(lane.tool_loaded)
                self.assertEqual(lane.prep_state, filled)
                self.assertEqual(lane.material, "PLA")
                self.assertFalse(lane.raw_load_state)
                self.assertCounts(starts=0)

    def test_the_switch_settles_a_half_saved_lane(self):
        """Or one that was loaded before the head had an ACE."""
        old = {"extruder0": "extruder0"}
        for lanes, heads, on, loaded in (
            ({"lane1": IN_HEAD}, {}, True, True),
            ({"lane1": IN_HEAD}, {}, False, False),
            ({}, old, True, False),
        ):
            with self.subTest(heads=heads, on=on):
                m = self.start(lanes, self.fill(1), heads=heads, prep=False)
                m.set_switch(0, on)
                self.do("PREP", 10.0)
                self.assertEqual(self.lane().tool_loaded, loaded)
                name = "lane1" if loaded else None
                self.assertEqual(m.head(0).lane_loaded, name)

    def test_filament_in_a_head_without_a_lane(self):
        """That is worth a word, but not for a lane that waits there."""
        lanes = {"lane1": IN_HEAD, "lane3": saved_lane()}
        m = self.start(lanes, self.fill(1, 3), prep=False)
        for slot in range(3):
            m.set_switch(slot, True)
        self.do("PREP", 10.0)
        self.assertSaid("no lane is loaded")
        self.assertSaid("extruder1's switch sees")

    def test_no_contact_keeps_what_was_saved(self):
        def setup(ace) -> None:
            self.fill(1, 2)(ace)
            ace.link.proven = False

        waits = saved_lane(loaded_to_hub=False)
        lanes = {"lane1": IN_HEAD, "lane2": saved_lane(), "lane3": waits}
        m = self.start(lanes, setup)
        self.assertTrue(self.lane(1).tool_loaded)
        self.assertTrue(self.lane(2).prep_state)
        self.assertFalse(self.lane(3).prep_state)
        self.assertEqual(self.lane(3).material, "PLA")
        self.assertEqual(
            [lane.raw_load_state for lane in m.afc.lanes.values()],
            [True, False, False, False],
        )
        self.assertTrue(self.said("the ACE is not connected"))
        self.assertSaid("ACE_1 not ready")
        m.ace.link_up()
        self.run_for(2.0)
        self.assertFollows(1)
        self.assertEqual(self.lane(2).material, "PLA")

    def test_late_contact(self):
        m = self.start({"lane1": IN_HEAD}, self.fill(1), prep=False)
        m.ace.link.proven = False
        m.reactor.register_callback(
            lambda e: m.ace.link_up(), m.reactor.now + 3.0
        )
        self.do("PREP", 10.0)
        self.assertSaid("ACE_1 ready")


class SlotTest(Ace2kTest):
    def test_spool_in_and_out(self):
        m = self.start()
        m.ace.fake_lanes[1].spool_in()
        self.run_for(1.5)
        lane = self.lane(2)
        self.assertTrue(lane.prep_state)
        self.assertEqual(lane.status, AFCLaneState.LOADED)
        self.assertEqual(lane.current_led_state, "loaded")
        self.assertTrue(lane.load_state)  # it can be loaded from the slot
        lane.material = "PETG"
        m.ace.fake_lanes[1].spool_out()
        self.run_for(5.0)
        self.assertFalse(lane.prep_state)
        self.assertEqual(lane.status, AFCLaneState.NONE)
        self.assertEqual(lane.material, "")
        self.assertEqual(lane.current_led_state, "not_ready")

    def test_remember_spool(self):
        self.parked(unit="remember_spool: True")
        self.run_out(fed_out=False)
        self.assertFalse(self.lane().prep_state)
        self.assertEqual(self.lane().material, "PLA")

    def test_change_is_saved(self):
        m = self.start()
        with (
            patch(m.afc, "save_vars") as save,
            patch(self.lane(), "send_lane_data") as send,
        ):
            self.run_for(3.0)
            save.assert_not_called()
            self.fake.spool_in()
            self.run_for(3.0)
            save.assert_called()
            send.assert_called()

    def test_nothing_before_prep(self):
        """Until PREP, AFC hasn't read what it saved."""
        self.start(prep=False)
        self.fake.spool_in()
        self.run_for(5.0)
        self.assertEqual(self.lane().status, AFCLaneState.NONE)

    def test_ordinary_runout(self):
        """The spool ends in a print: AFC must see a runout, not a jam, and
        nothing pauses before the filament has left the head's switch."""
        m = self.in_head(printing=True)
        lane = self.lane()
        self.assertTrue(lane.raw_load_state and lane.hub_obj.state)
        self.fake.spool_out()
        self.run_for(20.0)
        self.assertFollows(1)  # the ACE feeds its end out
        self.end("tail_out")
        self.run_for(10.0)
        self.assertTrue(lane.tool_loaded)
        self.assertEqual(lane.status, AFCLaneState.TOOLED)
        self.assertEqual(lane.material, "PLA")
        self.assertFalse(lane.raw_load_state or lane.hub_obj.state)
        self.assertSaid("the slot is empty")
        self.assertFalse(lane.loaded_to_hub)
        # A new spool waits, and the ACE isn't needed any more
        self.fake.filled = True
        self.run_for(10.0)
        self.assertFalse(lane.raw_load_state)
        self.assertSaid("the head still has the old filament")
        m.ace.link_down()
        self.run_for(10.0)
        m.ace.link_up()
        self.run_for(10.0)
        self.assertCounts(pauses=0, starts=1)

    def test_end_fed_out_with_the_event_lost(self):
        """ace2k asks the unit again. If that fails too, nobody knows."""
        for how, pauses in (("found", 0), ("lost", 1)):
            with self.subTest(how):
                self.in_head(printing=True)
                self.run_out(fed_out=False)
                self.end("tail_out", **{how: True})
                self.run_for(10.0)
                self.assertCounts(pauses=pauses, starts=1)

    def test_a_false_empty_reading(self):
        """2 m later ace2k says "tail_out", but the ACE holds a good spool."""
        self.in_head(printing=True)
        self.fake.spool_out()
        self.run_for(1.5)
        self.fake.filled = True
        self.run_for(60.0)
        self.assertCounts(pauses=0)
        self.assertSaid("behind the rest of the old filament")
        self.end("tail_out")
        self.run_for(1.0)
        self.assertCounts(pauses=1)
        self.assertSaid("Take the new spool out, then unload", 2)

    def test_a_blink_of_the_slot_sensor(self):
        """Over before the check has seen it."""
        self.in_head()
        self.run_to_check()
        self.fake.filled = False
        self.run_for(0.3)
        self.fake.filled = True
        self.run_for(5.0)
        self.end("stopped")
        self.run_for(3.0)
        self.assertFollows(1)

    def test_only_its_own_end_is_fed_out(self):
        m = self.in_head()
        lane, other = self.lane(), self.lane(3)
        other.tool_loaded = other.loaded_to_hub = True
        self.run_out(fed_out=False)
        event = {"unit": "two", "kind": "tail_out"}
        m.send_event("ace2k:feed_event", 0, event)
        self.assertTrue(lane.loaded_to_hub)
        self.end("tail_out")
        self.assertFalse(lane.loaded_to_hub)
        self.assertTrue(other.loaded_to_hub)

    def test_change_while_away(self):
        m = self.parked()
        m.ace.link_down()
        self.run_for(5.0)
        self.assertTrue(self.lane().prep_state)  # not known is not empty
        self.fake.spool_out()
        m.ace.link_up()
        self.run_for(1.5)
        self.assertFalse(self.lane().prep_state)

    def test_not_during_a_move(self):
        m = self.start()

        def move() -> None:
            with self.unit.moves.hold(self.lane()):
                m.reactor.pause(m.reactor.now + 5.0)

        self.background(move)
        self.fake.spool_in()
        self.run_for(4.0)
        self.assertFalse(self.lane().prep_state)
        self.run_for(4.0)
        self.assertTrue(self.lane().prep_state)


class FollowTest(Ace2kTest):
    def heat(self, temp: float, head: int = 0) -> None:
        self.m.extruders[head].heater.set(temp)
        self.run_for(3.0)

    def test_a_running_follow_is_left_alone(self):
        m = self.in_head(unit="speed: 70")
        self.run_for(60.0)
        follow = ("start", 0, "assist_both", 0.0, 70.0)
        self.assertEqual(m.ace.feed.calls, [follow])

    def test_every_error_pauses_once(self):
        for kind in sorted(ace2k_feed_proto.ERROR_KIND_NAMES):
            with self.subTest(kind):
                m = self.in_head(printing=True)
                self.end(kind)
                self.run_for(60.0)
                self.assertSaid("lane1: ")
                self.assertTrue(m.afc.error_state)
                # AFC ignores a runout of a lane in "Error"
                self.assertEqual(self.lane().status, AFCLaneState.TOOLED)
                # Nothing is cleared while the user looks at it. The second
                # start came before the report, and the ACE refused it
                self.assertCounts(pauses=1, clears=0, starts=2)

    def test_one_pause_while_a_long_command_runs(self):
        m = self.in_head(printing=True)

        def stop_late() -> None:
            m.reactor.pause(m.reactor.now + 20.0)

        with patch(m.objects["pause_resume"], "send_pause_command", stop_late):
            self.end("tangled")
            self.run_for(60.0)
        self.assertSaid("The print is paused")

    def test_error_pauses_with_the_next_report(self):
        self.in_head(printing=True)
        self.run_to_check()
        self.end("tangled")
        self.run_for(1.5)
        self.assertCounts(pauses=1)
        self.assertSaid("lane1: the spool is tangled")

    def test_resume_clears_once(self):
        """Also if the report shows the old error for a while after that."""
        for late_s in (0.0, 1.7):
            with self.subTest(late_s=late_s):
                m = self.in_head(printing=True)
                self.end("tangled")
                self.run_for(5.0)
                if late_s:
                    report = m.reactor.now + late_s
                    m.reactor.update_timer(m.ace.lanes_timer, report)
                self.resume()
                self.run_for(60.0)
                self.assertCounts(pauses=1, clears=1)
                self.assertFollows(1)

    def test_resume_feeds_before_it_purges(self):
        """RESUME heats and purges while the print still counts as paused."""
        m = self.in_head(printing=True)
        self.heat(210.0)
        self.end("tangled")
        self.run_for(60.0)
        self.assertCounts(pauses=1, clears=0)
        self.assertEqual(m.extruders[0].heater.target_temp, 40.0)
        self.do("RESUME")
        self.assertEqual(m.turned, [(20.0, 5.0)])
        self.assertEqual(self.fake.max_strain_mm, 0.0)
        self.assertCounts(pauses=1, clears=1)
        self.assertFollows(1)

    def test_a_head_that_heats_clears_once(self):
        """The user is about to use it. It may still tangle."""
        m = self.in_head()
        self.end("tangled")
        self.run_for(5.0)
        self.heat(149.0)
        self.heat(210.0, head=1)
        m.mounted = 1  # hot, but docked
        self.heat(210.0)
        self.heat(0.0)
        m.mounted = 0
        self.assertCounts(clears=0)
        for clears in (1, 2):
            self.fake.next_end = End("tangled")
            self.heat(210.0)
            self.run_for(60.0)
            self.assertCounts(clears=clears)
            self.heat(0.0)
            self.assertCounts(clears=clears, pauses=0)

    def test_no_clear_left_over_from_a_head_that_was_hot(self):
        """It was hot only while the ACE was away."""
        m = self.in_head()
        self.end("tangled")
        self.run_for(3.0)
        m.ace.link_down()
        self.heat(210.0)
        self.heat(0.0)
        self.fake.reported = {"mode": "error", "error": self.fake.error}
        m.ace.link_up()
        self.run_for(10.0)
        self.assertCounts(clears=0)

    def test_an_error_from_before_the_start(self):
        """Nobody has looked at it yet, so it stays."""

        def setup(ace) -> None:
            lane = ace.fake_lanes[0]
            lane.spool_in()
            lane.mode, lane.error = "error", "tangled"

        self.start({"lane1": IN_HEAD}, setup)
        self.run_for(10.0)
        self.assertCounts(clears=0)
        self.assertSaid("lane1: the spool is tangled")

    def test_a_tangle_that_stays_pauses_again(self):
        self.in_head(printing=True)
        self.end("tangled")
        self.run_for(5.0)
        for pauses in (2, 3):
            self.fake.next_end = End("tangled")
            self.resume()
            self.run_for(10.0)
            self.assertCounts(pauses=pauses, clears=pauses - 1)

    def test_every_quiet_end_starts_again(self):
        for kind in ("stopped", "stopped_sensors", "stopped_link", "done"):
            with self.subTest(kind):
                self.in_head(printing=True)
                self.end(kind)
                self.run_for(1.5)
                self.assertFollows(1)
                self.run_for(10.0)
                self.assertCounts(pauses=0)

    def test_event_lost_or_twice(self):
        for how in ("lost", "twice"):
            with self.subTest(how):
                self.in_head(printing=True)
                self.end("stopped")
                self.fake.next_end = End("tangled", 80.0, **{how: True})
                self.run_for(20.0)
                self.assertCounts(pauses=1)

    def test_a_start_refused_once(self):
        """That is no reason to pause."""
        for refused in (refusal("busy"), refusal("sensors_stale"), NO_ANSWER):
            with self.subTest(refused):
                self.in_head(printing=True)
                self.fake.next_start = refused
                self.end("stopped")
                self.run_for(2.5)
                self.assertCounts(pauses=0)
                self.assertFollows(1)

    def test_refused_for_good(self):
        m = self.in_head(printing=True)
        stale = refusal("sensors_stale")
        with patch(m.ace.feed, "start_move", side_effect=stale):
            self.end("stopped")
            self.run_for(2.0)
            self.assertCounts(pauses=0)
            self.run_for(3.0)
            self.assertCounts(pauses=1)
        self.assertSaid("slot sensors have stopped")

    def test_accepted_but_nothing_happens(self):
        m = self.in_head(printing=True)
        with patch(m.ace.feed, "in_follow", return_value=False):
            self.run_for(6.0)
        self.assertCounts(pauses=1)
        self.assertSaid("did not start to feed")

    def test_accepted_and_ends_every_time(self):
        """An accepted start is no proof, or a print would go on for ever.
        There is one start a second, also on a lane that doesn't print."""
        for printing in (True, False):
            with self.subTest(printing=printing):
                m = self.in_head(printing=printing)
                start = m.ace.feed.start_move

                def start_move(*args, start=start) -> object:
                    self.fake.next_end = End("stopped")
                    return start(*args)

                with patch(m.ace.feed, "start_move", start_move):
                    self.end("stopped")
                    self.run_for(6.0 if printing else 60.0)
                if printing:
                    self.assertGreaterEqual(m.pauses, 1)
                else:
                    self.assertIn(self.starts(), range(22, 63))

    def test_grace_counts_only_the_print(self):
        m = self.in_head()
        with patch(m.ace.feed, "start_move", side_effect=refusal("busy")):
            self.end("stopped")
            self.run_for(30.0)
            self.resume()
        self.run_for(5.0)
        self.assertCounts(pauses=0)

    def test_error_without_a_print(self):
        """It stays: starting again on its own could grind all night."""
        self.in_head()
        self.end("stuck")
        self.run_for(60.0)
        self.assertCounts(pauses=0, clears=0)
        self.assertSaid("the filament is stuck")
        self.resume()
        self.run_for(10.0)
        self.assertCounts(pauses=0, clears=1)
        self.assertFollows(1)

    def test_another_head_prints(self):
        m = self.in_head(printing=True)
        m.mounted = 2
        self.end("tangled")
        self.run_for(10.0)
        self.assertCounts(pauses=0, clears=0)
        self.assertSaid("the spool is tangled")
        # Its turn: tried once, and it still tangles
        self.fake.next_end = End("tangled")
        m.mounted = 0
        self.run_for(10.0)
        self.assertCounts(pauses=1, clears=1)

    def test_spool_end_held_by_the_ace(self):
        """The slot is empty, and the follow ended before it had fed the end
        of the filament out: the gear holds it, and the head prints air."""
        for kind in ("stopped", "stopped_sensors", "stuck", "timeout", "link"):
            with self.subTest(kind):
                m = self.in_head(printing=True)
                self.run_out(fed_out=False)
                self.run_to_check()
                if kind == "link":
                    m.ace.link_down()
                else:
                    self.end(kind)
                self.run_for(0.5)
                self.assertCounts(pauses=1)
                self.assertSaid("load another spool")
                self.assertSaid(ace2k_link.OFFLINE, int(kind == "link"))
                # Resume doesn't help, also not with a new spool in the slot:
                # a follow would push that into the old end
                m.ace.link_up()
                self.fake.spool_in()
                self.run_for(5.0)
                # The head running empty is a runout, not a jam
                self.assertFalse(self.lane().raw_load_state)
                self.resume()
                self.assertCounts(pauses=2, starts=1, clears=0)

    def test_spool_ends_as_the_follow_stops(self):
        self.in_head(printing=True)
        self.run_to_check()
        self.fake.spool_out()
        self.end("stopped")
        self.run_for(0.5)
        self.assertCounts(pauses=1, starts=1)

    def test_empty_slot_after_a_restart(self):
        """Nobody knows whether the ACE still holds the end."""
        self.start({"lane1": IN_HEAD})
        self.run_for(10.0)
        self.assertCounts(pauses=0)
        self.assertSaid("A print with this lane will pause")
        self.resume()
        self.assertCounts(pauses=1)
        # The way out: the lane is no longer in the head
        self.do("UNSET_LANE_LOADED", 10.0)
        self.resume()
        self.assertCounts(pauses=1)

    def test_restart_after_the_end_was_fed_out(self):
        """The head prints the rest by itself, with or without a new spool
        waiting behind it, and with or without the ACE."""
        m = self.in_head()
        self.run_out(fed_out=True)
        flag = m.saved()["lane1"]["loaded_to_hub"]
        lanes = {"lane1": dict(IN_HEAD, loaded_to_hub=flag)}
        for filled, online in ((False, True), (True, True), (False, False)):

            def setup(ace, filled=filled, online=online) -> None:
                ace.fake_lanes[0].filled = filled
                ace.link.proven = online

            with self.subTest(filled=filled, online=online):
                self.start(lanes, setup)
                self.assertSaid("will pause", 0)
                self.resume()
                self.run_for(30.0)
                self.assertCounts(pauses=0, starts=0)

    def test_the_next_spool_follows_again(self):
        self.in_head(printing=True)
        lane = self.lane()
        self.run_out(fed_out=True)
        lane.set_tool_unloaded(gcmd="callback")  # by AFC's own runout
        self.run_for(1.5)
        self.fake.spool_in()
        lane.loaded_to_hub = True
        lane.set_tool_loaded(gcmd="callback")
        self.run_for(3.0)
        self.assertFollows(1)

    def test_loaded_by_hand(self):
        """SET_LANE_LOADED: the filament goes from the slot to the head, so
        the ACE has to follow, also after a restart."""
        m = self.parked(1689.0, saved_lane(loaded_to_hub=False))
        self.assertFalse(self.lane().loaded_to_hub)  # nothing was pulled in
        self.do("SET_LANE_LOADED LANE=lane1", 10.0)
        self.resume()
        self.run_for(10.0)
        self.assertFollows(1)
        self.assertCounts(pauses=0)
        self.assertTrue(self.lane().raw_load_state)
        self.assertTrue(m.saved()["lane1"]["loaded_to_hub"])

    def test_loaded_by_hand_after_a_runout(self):
        m = self.in_head(printing=True)
        self.run_out(fed_out=True)
        self.fake.spool_in()
        self.run_for(3.0)
        m.print_state = "paused"
        self.do("SET_LANE_LOADED LANE=lane1", 10.0)
        self.resume()
        self.run_for(3.0)
        self.assertFollows(1)
        self.assertCounts(pauses=0)

    def test_a_move_by_hand_does_not_count(self):
        """A refused start, then a long move by hand, then all is well."""
        m = self.in_head(printing=True)
        self.fake.next_start = refusal("busy")
        self.end("stopped")
        self.run_for(0.1)
        m.ace.feed.paused_lanes.add(0)
        starts = self.starts()
        self.run_for(10.0)
        self.assertCounts(starts=starts)  # none beside a move
        m.ace.feed.paused_lanes.clear()
        self.run_for(5.0)
        self.assertFollows(1)
        self.assertCounts(pauses=0)

    def test_nothing_starts_after_a_shutdown(self):
        m = self.in_head(printing=True)
        self.end("stopped")
        m.invoke_shutdown("test")
        self.run_for(10.0)
        self.assertCounts(starts=1)

    def test_pause_that_fails_is_tried_again(self):
        self.may_fault = True
        m = self.in_head(printing=True)
        stop = m.objects["pause_resume"]
        with patch(stop, "send_pause_command", side_effect=ValueError("no")):
            self.end("tangled")
            self.run_for(5.0)
        self.assertCounts(pauses=0)
        self.assertSaid("unexpected error")
        self.run_for(2.0)
        self.assertCounts(pauses=1)

    def test_an_unexpected_error_pauses_its_print(self):
        """Nobody knows whether the lane is fed then. It is told once, and
        again when it is back."""
        self.may_fault = True
        for mounted, pauses in ((0, 1), (2, 0)):
            with self.subTest(mounted=mounted):
                m = self.in_head(printing=True)
                m.mounted = mounted
                for times in (1, 2):
                    error = ValueError("x")
                    with patch(m.ace.feed, "start_move", side_effect=error):
                        self.end("stopped")
                        self.run_for(10.0)
                    self.assertSaid("unexpected error: ", times)
                    self.assertSaid(
                        "Look whether the filament moves, then", pauses * times
                    )
                    self.assertCounts(pauses=pauses * times)
                    self.run_for(5.0)  # it works again
                    self.assertFollows(1)
                    m.print_state = "printing"

    def test_an_unexpected_error_stops_nothing(self):
        self.may_fault = True
        m = self.in_head()
        check = self.unit._check_slot

        def fail(lane) -> None:
            if lane.index == 1:
                raise KeyError("x")
            check(lane)

        with patch(self.unit, "_check_slot", fail):
            m.ace.fake_lanes[1].spool_in()
            self.run_for(10.0)
        self.assertSaid("unexpected error")
        self.assertTrue(self.lane(2).prep_state)

    def test_unset_lane_loaded_stops_the_follow(self):
        m = self.in_head()
        self.fake.ignore_stop_s = 2.0
        self.do("UNSET_LANE_LOADED", 10.0)
        self.assertFalse(m.ace.feed.is_following(0))
        self.assertFalse(self.lane().tool_loaded)
        self.run_for(10.0)
        self.assertCounts(starts=1)

    def test_a_stop_that_is_ignored(self):
        m = self.in_head()
        self.fake.ignore_stop_s = 60.0
        self.do("UNSET_LANE_LOADED", 10.0, error="did not stop feeding")
        self.assertEqual(m.state_message, READY)
        self.assertTrue(self.lane().tool_loaded)

    def test_stop_while_offline(self):
        m = self.in_head()
        offline = ace2k_link.UnitOffline()
        with patch(m.ace.feed, "stop", side_effect=offline):
            self.do("UNSET_LANE_LOADED", 10.0)
        self.assertFalse(self.lane().tool_loaded)

    def test_stop_catches_a_start_on_its_way(self):
        m = self.in_head()
        m.ace.answer_s = 2.0
        self.end("stopped")
        self.run_for(1.0)  # the check waits for the answer
        self.assertFalse(m.ace.feed.is_following(0))
        self.do("UNSET_LANE_LOADED", 10.0)
        self.assertFalse(m.ace.feed.is_following(0))

    def test_one_move_at_a_time(self):
        """For the two slots of a tag reader. The others don't wait."""
        m = self.start()
        order = []
        moves = self.unit.moves

        def move(n: int, beside: int) -> None:
            with moves.hold(self.lane(n)):
                order.append(n)
                self.assertTrue(moves.busy(self.lane(n)))
                self.assertFalse(moves.busy(self.lane(beside)))
                m.reactor.pause(m.reactor.now + 5.0)
                order.append(n)

        for first, second, one_by_one in (
            (1, 2, True),
            (3, 4, True),
            (2, 3, False),
        ):
            with self.subTest(first=first, second=second):
                order.clear()
                self.background(move, first, second if one_by_one else 1)
                self.background(move, second, first if one_by_one else 1)
                self.run_for(20.0)
                self.assertEqual(order[0] == order[1], one_by_one)
                self.assertEqual(len(order), 4)
                self.assertFalse(moves.busy(self.lane(first)))


class LinkTest(Ace2kTest):
    def test_lost_in_a_print(self):
        m = self.in_head(printing=True)
        self.run_to_check()
        m.ace.link_down()
        self.run_for(0.6)  # the event starts a check
        self.assertCounts(pauses=1)
        self.assertSaid("lane1: the ACE is not connected")
        # Resume without it pauses again
        self.resume()
        self.assertCounts(pauses=2)
        m.ace.link_up()
        self.resume()
        self.run_for(10.0)
        self.assertCounts(pauses=2)
        self.assertFollows(1)

    def test_lost_with_another_lane_printing(self):
        m = self.in_head(printing=True)
        m.mounted = 2
        m.ace.link_down()
        self.run_for(10.0)
        self.assertCounts(pauses=0)
        m.mounted = 0  # its head's turn, and still away
        self.run_for(2.0)
        self.assertCounts(pauses=1)

    def test_lost_and_back_without_a_print(self):
        m = self.in_head()
        m.ace.link_down()
        self.run_for(10.0)
        status = self.unit.get_status()
        self.assertFalse(status["ace_connected"])
        self.assertIsNone(status["temperature"])
        self.assertTrue(self.lane().tool_loaded)
        self.assertEqual(self.lane().material, "PLA")
        m.ace.link_up()
        self.run_for(1.5)
        self.assertTrue(self.unit.get_status()["ace_connected"])
        self.assertFollows(1)
        self.assertCounts(pauses=0)

    def test_lost_during_the_start_of_a_follow(self):
        m = self.in_head(printing=True)
        m.ace.answer_s = 1.0
        self.end("stopped")
        self.run_for(0.5)
        m.ace.link_down()
        self.run_for(3.0)
        self.assertCounts(pauses=1)

    def test_another_ace(self):
        m = self.start()
        self.dry(50)
        event = {"unit": "two", "online": False}
        m.send_event("ace2k:link", event)
        self.assertSaid("was drying", 0)


class DryerTest(Ace2kTest):
    """The dryer reports every five seconds."""

    def assertTarget(self, target: int | None, minutes=None) -> None:
        self.assertEqual(self.row()["target"], target)
        speed = None if target is None else float(target > 0)
        self.assertEqual(self.row()["speed"], speed)
        dryer = self.unit.get_status()["dryer"]
        self.assertEqual(dryer["target"], target)
        if minutes is not None:
            self.assertEqual(dryer["minutes_left"], minutes)

    def test_row(self):
        m = self.start()
        sensors = m.objects["heaters"].available_sensors
        self.assertIn("temperature_fan ACE_1", sensors)
        self.assertEqual(
            self.row(),
            {"temperature": 24.5, "humidity": 31.0, "target": 0, "speed": 0.0},
        )
        # Fluidd reads the limits of the target here
        settings = m.objects["configfile"].get_status(0.0)["settings"]
        limits = {"min_temp": 0, "max_temp": 65}
        self.assertEqual(settings["temperature_fan ace_1"], limits)
        status = self.unit.get_status()
        self.assertEqual(status["temperature"], 24.5)
        self.assertEqual(status["humidity"], 31.0)
        self.assertEqual(status["dryer"], {"target": 0, "minutes_left": 0})
        # Without a valid reading
        m.ace.env.update(env_valid=[], humidity=None)
        self.assertIsNone(self.row()["humidity"])
        self.assertIsNone(self.row()["temperature"])

    def test_start_and_stop(self):
        m = self.start(unit="dryer_duration: 90")
        self.dry(55)
        self.assertEqual(m.ace.dryer.reported["state"], "idle")  # not yet
        for _ in range(10):
            self.assertTarget(55, minutes=90)
            self.run_for(1.0)
        self.assertEqual(m.ace.dryer.reported["state"], "starting")
        self.run_for(60.0)
        self.assertTarget(55, minutes=89)
        self.assertSaid("even without USB")
        self.dry(0)
        for _ in range(10):
            self.assertTarget(0)
            self.run_for(1.0)
        self.assertEqual(m.ace.dryer.reported["state"], "cooldown")

    def test_no_off_while_the_report_may_be_old(self):
        """5 s between reports, and up to 5 more until a dead link shows."""
        m = self.start()
        self.dry(55)
        m.reactor.update_timer(m.ace.dryer_timer, m.reactor.NEVER)
        self.run_for(10.5)
        self.assertEqual(m.ace.dryer.reported["state"], "idle")
        self.assertTarget(55)

    def test_started_by_another_command(self):
        m = self.start()
        m.ace.dryer.start(45, 60)
        self.run_for(7.0)  # nobody looks at the row meanwhile
        m.ace.link_down()
        self.assertSaid("was drying at 45 C")

    def test_refused(self):
        m = self.start(unit="max_dryer_temperature: 55")
        self.dry(56, error="55 C at most")
        self.dry(10, error="15 to 65")
        for target in (50, 0):
            m.ace.dryer.refuse(5)
            self.dry(target, error="mains is absent")
            self.assertTarget(0)
        self.dry(55)  # the limit itself is allowed
        self.dry(0)
        self.assertEqual(m.state_message, READY)

    def test_no_answer(self):
        """The start may have arrived, and the stop may not have."""
        m = self.start()
        m.ace.dryer.next_answer = NO_ANSWER
        self.dry(50, error="no answer")
        self.assertTarget(50)
        self.run_for(12.0)  # the report knows: it had not arrived
        self.assertTarget(0)
        self.dry(50)
        m.ace.dryer.next_answer = NO_ANSWER
        self.dry(0, error="no answer")
        self.assertTarget(50)

    def test_link_lost_while_drying(self):
        m = self.start()
        self.dry(50)
        self.run_for(30 * 60.0 + 10.0)
        m.ace.link_down()
        self.assertSaid("for up to 90 more minutes")
        self.assertSaid("switch the ACE off at its power")
        self.do(f"{SET_TARGET}0", 10.0, error="off at its power")
        self.run_for(10 * 60.0)
        self.assertTarget(50, minutes=80)
        self.assertIsNone(self.row()["temperature"])
        m.ace.link_up()
        self.assertTarget(50)  # it went on
        self.run_for(10.0)
        self.assertTarget(50)
        self.dry(0)
        self.assertTarget(0)

    def test_link_lost_before_the_first_report(self):
        m = self.start()
        self.dry(50)
        m.ace.link_down()
        self.assertSaid("was drying at 50 C")
        self.assertTarget(50)

    def test_never_off_while_not_known(self):
        m = self.start()
        self.dry(50)
        m.ace.link_down()
        self.run_for(119 * 60.0)
        self.assertTarget(50)
        self.run_for(5 * 60.0)  # it should be over, but nobody has seen it
        self.assertTarget(None)
        m.ace.link_up()
        self.assertTarget(None)
        self.run_for(6.0)
        self.assertTarget(0)

    def test_not_known_after_a_start_without_the_ace(self):
        self.start(setup=AbsentTest.away)
        self.assertTarget(None)

    def test_the_ace_was_switched_off(self):
        m = self.start()
        self.dry(50)
        m.ace.link_down()
        m.ace.dryer.until = 0.0
        self.run_for(20.0)
        m.ace.link_up()
        self.run_for(6.0)
        self.assertTarget(0)

    def test_link_lost_after_drying(self):
        m = self.start()
        self.dry(50)
        self.dry(0)
        m.ace.link_down()
        self.assertSaid("was drying", 0)
        self.assertTarget(None)


if __name__ == "__main__":
    logging.disable(logging.CRITICAL)
    unittest.main(warnings="ignore")
