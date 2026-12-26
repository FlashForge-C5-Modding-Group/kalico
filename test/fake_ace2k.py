"""A pretend ACE 2 Pro behind ace2k's host interface, for the driver's tests.

Every lane has a filament on its way from the slot through the tube to the
head. So a feed takes its time, moves the encoder, trips the head's switch and
stops at the head's gears, unless they turn. Reports are as slow as the unit's.

Its names are those of the real modules, and FakeTest compares them.
"""

from __future__ import annotations

import json
from dataclasses import dataclass, replace
from typing import Any, Callable

from extras.ace2k_dryer import REPORT_S, DryerRefused
from extras.ace2k_feed_motion import CMD_MODES, STARTED_MODES
from extras.ace2k_feed_proto import ERROR_KIND_NAMES, Move, lost_event
from extras.ace2k_link import LANES, FeedRefused, NoAnswerError, UnitOffline
from extras.ace2k_tags.base import SpoolRecord

STEP_S = 0.05  # how finely a move runs
LANES_REPORT_S = 1.0
ASK_AGAIN_S = 2.0  # until ace2k asks the unit for an end that never came
HEAT_UP_S = 60.0  # the dryer's "starting"
COOLDOWN_S = 60.0
TO_HEAD = ("feed", "load")
END_KIND = {"feed": "done", "rollback": "done", "load": "loaded"}
DRIVE_MM = 35.0  # from the slot's sensor to past the drive gear
STILL_MM = 20.0  # so much motor without filament ends a move
TAKE_MM = 0.01
TURN_MM = 628.0  # of filament, for one turn of a full spool
WHEEL_MM = 3.0  # of filament, for each count of a head's wheel
RESET_S = 2.0  # until a self-test resets the readers


@dataclass
class End:
    """How the next move of a lane ends, instead of as asked for."""

    kind: str
    after_mm: float = 0.0
    late_s: float = 0.0  # the event comes this much later
    lost: bool = False  # the event never comes, and the unit forgets it
    found: bool = False  # it gets lost, but the unit knows it when asked again
    twice: bool = False


class FakeLane:
    """One slot, and the filament from it to the head.

    Positions are mm from the slot's sensor."""

    def __init__(self) -> None:
        self.filled = False
        self.switch_mm = 912.0
        self.gears_mm = self.switch_mm + 705.0
        self.nozzle_mm = self.gears_mm + 72.0
        self.tip_mm = 0.0
        self.end_mm: float | None = None  # None: it goes on, on the spool
        self.encoder_mm = 0.0
        # The filament wheel, at the head's switch
        self.wheel_mm = 0.0
        self.wheel_turns = True
        self.pulses = 0
        self.on_pulse: Callable[[], None] = lambda: None
        self.slack_mm = 10.0  # the head takes it up before the wheel turns
        self.squeeze_mm = 15.0  # the ACE pushes it on against a stuck tip
        self.slack_left = self.squeezed = 0.0
        self.scale_source = "config"  # calibrated, and saved
        self.mode = "idle"
        self.error: str | None = None
        self.last_event: dict | None = None
        self.tag: str | None = None  # the UID of the tag on the spool
        self.tag_at_mm = 300.0  # it passes the reader there, and every turn
        self.proof_s = 0.0  # how long the ACE stops the pull, to prove it
        self.unread = 0  # so many times it passes without a read
        self.uid: str | None = None  # what the reader has read
        # What ace2k makes of the tag. Of one it can't decode, only the UID
        self.record = SpoolRecord("uid", "").as_dict()
        self.by_hand = False  # restored: read again only after a forget
        # What the next start and the next move do
        self.next_start: Exception | None = None
        self.next_end: End | None = None
        self.ignore_stop_s = 0.0
        self.block_at_mm = float("inf")  # a tip gets stuck there,
        self.blocks = 0  # so many times
        self.misses = 0  # so many times the head's gears don't take the tip
        self.missed = False
        self.gripped = False  # as the running move of the head began
        self.holds = 0  # so many times the nozzle holds the tip in a pull
        self.leftover = False  # another piece is at the head's switch
        self.turned_at = -1.0  # when the head's gears last moved the filament
        # What the head moved without the ACE's help
        self.strain_mm = 0.0
        self.max_strain_mm = 0.0
        self.run: Run | None = None
        self.host_run: Run | None = None  # as the host knows it
        self.reported: dict[str, Any] = {}  # what the host has heard

    def spool_in(self) -> None:
        self.filled, self.tip_mm, self.end_mm = True, 0.0, None

    def spool_out(self) -> None:
        """The spool ends here, or a hand takes it out."""
        self.filled, self.end_mm = False, TAKE_MM

    def turn_wheel(self, mm: float) -> None:
        if self.wheel_turns:
            self.wheel_mm += mm
            while self.wheel_mm >= (self.pulses + 1) * WHEEL_MM:
                self.pulses += 1
                self.on_pulse()

    @property
    def in_drive(self) -> bool:
        return self.end_mm is None or self.end_mm < DRIVE_MM

    def shift(self, mm: float) -> None:
        if self.in_drive:
            self.encoder_mm += mm
        if self.tip_mm >= self.switch_mm:
            self.turn_wheel(abs(mm))
        self.tip_mm = min(self.tip_mm + mm, self.nozzle_mm)
        if self.end_mm is not None:
            self.end_mm += mm
            self.filled = self.end_mm <= 0.0 < self.tip_mm
        elif self.tip_mm <= 0.0:
            self.filled = False

    def push(self, mm: float) -> None:
        """The ACE pushes, but the head's gears don't take the filament."""
        free = max(0.0, min(mm, self.gears_mm - self.tip_mm))
        self.shift(free)
        squeezed = min(mm - free, self.squeeze_mm - self.squeezed)
        self.squeezed += squeezed
        self.encoder_mm += squeezed
        self.turn_wheel(squeezed)


class Run:
    """A move or a follow that runs."""

    def __init__(self, move: Move, length: float, speed: float) -> None:
        self.move = move
        self.length = length
        self.speed = speed
        self.done_mm = 0.0  # of the motor
        self.filament_mm = 0.0
        self.still_mm = 0.0
        self.end: End | None = None
        self.ended = False
        self.tail = False  # a follow that feeds the end of the spool out


class FakeLink:
    def __init__(self, unit: FakeAce2k) -> None:
        self.unit = unit
        self.absent = False
        self.proven = True

    @property
    def online(self) -> bool:
        return self.proven and not self.absent

    def check(self) -> None:
        if not self.online:
            raise UnitOffline()


class FakeFeed:
    def __init__(self, unit: FakeAce2k) -> None:
        self.unit = unit
        self.auto_load = False
        self.follow_default = False
        self.extruders: dict[int, str] = {}
        self.paused_lanes: set[int] = set()  # a move typed by hand has them
        self.calls: list[tuple] = []
        self.free_tips: list[tuple[str, bool]] = []
        self._seq = 0

    def start_move(
        self,
        lane_index: int,
        mode: str,
        length_mm: float,
        speed_mm_s: float,
        free_tip: bool = False,
        *,
        stop_when: Any = (),
        held_ms: int | None = None,
    ) -> Move:
        unit, lane = self.unit, self.unit.fake_lanes[lane_index]
        self.calls.append(("start", lane_index, mode, length_mm, speed_mm_s))
        self.free_tips.append((mode, free_tip))
        unit.link.check()
        if mode not in CMD_MODES:
            raise ValueError(mode)
        unit.wait(unit.answer_s)
        unit.link.check()
        refusal, lane.next_start = lane.next_start, None
        if refusal is not None:
            raise refusal
        for bad, reason in (
            (lane.mode == "error", "in_error"),
            (lane.run is not None, "busy"),
            (not lane.filled and mode != "rollback", "no_filament"),
            (not 9.0 <= speed_mm_s <= 80.0, "bounds"),
            (length_mm > 2000.0, "bounds"),
        ):
            if bad:
                raise FeedRefused(lane_index, mode, reason)
        self._seq += 1
        completion = unit.reactor.completion()
        move = Move(lane_index, mode, self._seq, completion, unit.reactor)
        run = lane.run = lane.host_run = Run(move, length_mm, speed_mm_s)
        run.end, lane.next_end = lane.next_end, None
        lane.mode = STARTED_MODES[mode]
        unit.later(0.0, lambda: self._drive(lane, run))
        return move

    def move_wait_s(
        self,
        lane_index: int,
        length_mm: float,
        speed_mm_s: float,
        *,
        reverse: bool = False,
    ) -> float:
        self.unit.link.check()
        return 1.5 * (length_mm + 200.0 * reverse) / speed_mm_s + 5.0

    def _drive(self, lane: FakeLane, run: Run) -> None:
        mode = run.move.mode
        while not run.ended:
            end = run.end
            limit = run.length if end is None else end.after_mm
            if mode == "assist_both" and end is None:
                limit = float("inf")  # the head moves the filament
            elif mode == "unload" and not limit:
                limit = 2000.0  # its own budget
            step = min(run.speed * STEP_S, limit - run.done_mm)
            if step > 0.0:
                self.unit.wait(step / run.speed)
                if run.ended:
                    return
                run.done_mm += step
                if mode != "assist_both":
                    kind = self._travel(lane, run, step)
                    if kind is not None:
                        self.finish(lane, run, End(kind))
                continue
            self.finish(lane, run, end or End(END_KIND.get(mode, "timeout")))

    def _travel(self, lane: FakeLane, run: Run, step: float) -> str | None:
        """Move the filament. Returns how the move ends, if it does."""
        unit, forward = self.unit, run.move.mode in TO_HEAD
        turns = unit.reactor.monotonic() - lane.turned_at < 3 * STEP_S
        moved = 0.0
        if not forward:
            lane.missed = False
            lane.squeezed = 0.0
        if lane.in_drive and (turns or lane.tip_mm > lane.gears_mm + TAKE_MM):
            # The head has it: it moves only if the gears turn
            if turns:
                moved = TAKE_MM
        elif lane.in_drive:
            moved = step if forward else -step
            if forward:
                stop_mm = lane.gears_mm
                if lane.blocks and lane.tip_mm <= lane.block_at_mm:
                    stop_mm = lane.block_at_mm
                moved = min(moved, stop_mm - lane.tip_mm)
            before = lane.encoder_mm
            lane.shift(moved)
            if (before - lane.tag_at_mm) // TURN_MM != (
                lane.encoder_mm - lane.tag_at_mm
            ) // TURN_MM:
                unit.tag_passes(run.move.lane)
            run.filament_mm += moved
            unit.show_switch(run.move.lane)
            if not forward and lane.tip_mm <= 0.0:
                return "unloaded" if run.move.mode == "unload" else "runout"
        run.still_mm = 0.0 if moved else run.still_mm + step
        if run.still_mm < STILL_MM:
            return None
        if forward:
            if lane.tip_mm == lane.block_at_mm:
                lane.blocks -= 1
            return "blocked"
        return "stuck" if lane.in_drive else "unload_incomplete"

    def head_turns(self, lane_index: int, mm: float, whole_mm: float) -> None:
        """The head's extruder turns by ``mm``, as a part of ``whole_mm``."""
        lane = self.unit.fake_lanes[lane_index]
        run = lane.run
        follows = run is not None and run.move.mode == "assist_both"
        ahead = follows and lane_index in self.extruders
        pulled = mm < 0.0 and lane.gripped  # the buffer takes the last bit
        above = not pulled and lane.tip_mm < lane.gears_mm - TAKE_MM
        if above or lane.missed:
            if ahead and mm > 0.0:
                lane.push(mm)
            return
        if whole_mm < -50.0 and lane.holds:
            return
        if follows and not ahead and mm > 0.0:
            return  # the gears slip, as the printer has shown
        lane.turned_at = self.unit.reactor.monotonic()
        lane.shift(mm)
        slack = max(0.0, min(mm, lane.slack_left))
        lane.slack_left -= slack
        lane.turn_wheel(-slack)
        self.unit.show_switch(lane_index)
        if run is not None and lane.in_drive and (mm > 0.0 or not run.tail):
            run.filament_mm += mm
            lane.strain_mm = 0.0  # it feeds, takes up or pulls along
        elif lane.in_drive:
            lane.strain_mm += mm
            lane.max_strain_mm = max(lane.max_strain_mm, abs(lane.strain_mm))
        elif run is not None and run.tail:
            self.finish(lane, run, End("tail_out"))

    def head_starts(self, lane_index: int, mm: float) -> None:
        lane = self.unit.fake_lanes[lane_index]
        lane.slack_left = lane.slack_mm
        lane.gripped = lane.tip_mm > lane.gears_mm - TAKE_MM
        if mm > 0.0 and lane.misses and not lane.gripped and not lane.missed:
            lane.misses -= 1
            lane.missed = True

    def head_stops(self, lane_index: int, mm: float) -> None:
        lane = self.unit.fake_lanes[lane_index]
        if mm < -50.0 and lane.holds:
            lane.holds -= 1

    def finish(self, lane: FakeLane, run: Run, end: End) -> None:
        """End the move on the unit, then tell the host."""
        run.ended = True
        failed = end.kind in ERROR_KIND_NAMES
        lane.error = end.kind if failed else None
        lane.mode = "error" if failed else "idle"
        event = lost_event(STARTED_MODES[run.move.mode], run.move.seq)
        if end.kind != "stopped_link":
            event.update(
                kind=end.kind,
                motor_mm=run.done_mm,
                filament_mm=run.filament_mm,
                link_lost=False,
            )
        if end.late_s:
            self.unit.wait(end.late_s)
        if lane.run is run:
            lane.run = None
        if end.lost or end.found:
            self.unit.later(
                ASK_AGAIN_S,
                lambda: self._ask_again(lane, run, event, end.found),
            )
            return
        self._tell(lane, run, event)
        if end.twice:
            self.unit.send_feed_event(run.move.lane, event)

    def _ask_again(
        self, lane: FakeLane, run: Run, event: dict, found: bool
    ) -> None:
        if found:
            self._tell(lane, run, event)
        elif lane.host_run is run:
            lane.host_run = None  # ace2k counts it over, its Move never ends

    def _tell(self, lane: FakeLane, run: Run, event: dict) -> None:
        if lane.host_run is run:
            lane.host_run = None
        lane.last_event = event
        run.move._completion.complete(event)
        self.unit.send_feed_event(run.move.lane, event)

    def stop(self, lane_index: int, by: str = "host") -> None:
        self.calls.append(("stop", lane_index))
        self.unit.link.check()
        lane = self.unit.fake_lanes[lane_index]
        run = lane.run

        def end() -> None:
            if not run.ended:  # late or lost, if the test wants that
                how = run.end or End("stopped")
                self.finish(lane, run, replace(how, kind="stopped"))

        if run is not None:
            self.unit.later(lane.ignore_stop_s, end)

    def clear(self, lane_index: int) -> None:
        self.calls.append(("clear", lane_index))
        self.unit.link.check()
        lane = self.unit.fake_lanes[lane_index]
        if lane.mode == "error":
            lane.mode, lane.error = "idle", None

    def in_follow(self, index: int) -> bool:
        lane = self.unit.fake_lanes[index]
        reported = lane.reported.get("mode")
        return reported == "following" and self.is_following(index)

    def is_following(self, index: int) -> bool:
        run = self.unit.fake_lanes[index].host_run
        return run is not None and run.move.mode == "assist_both"

    def follow_paused(self, lane_index: int) -> bool:
        return lane_index in self.paused_lanes

    def set_lane_extruder(
        self, lane_index: int, extruder_name: str | None
    ) -> None:
        if extruder_name:
            self.extruders[lane_index] = extruder_name
        else:
            self.extruders.pop(lane_index, None)


class FakeDryer:
    NOT_KNOWN = dict.fromkeys(("state", "target", "remaining"))

    def __init__(self, unit: FakeAce2k) -> None:
        self.unit = unit
        self.next_answer: Exception | None = None
        self.target = 0
        self.until = 0.0  # the cycle goes on without the host
        self.hot_at = 0.0
        self.cool_at = 0.0
        self.reported = self.NOT_KNOWN

    def refuse(self, code: int) -> None:
        self.next_answer = DryerRefused("start", code)

    def _answer(self) -> None:
        self.unit.link.check()
        answer, self.next_answer = self.next_answer, None
        if answer is not None:
            raise answer

    def start(self, target_c: int, minutes: int) -> None:
        if not 15 <= target_c <= 65:
            raise ValueError("ace2k: the target is 15 to 65 C")
        self._answer()
        self.target = target_c
        now = self.unit.reactor.monotonic()
        self.hot_at = now + HEAT_UP_S
        self.until = now + minutes * 60.0

    def stop(self) -> None:
        self._answer()
        if self.until:
            self.cool_at = self.unit.reactor.monotonic() + COOLDOWN_S
        self.until = 0.0

    def status(self) -> dict[str, Any]:
        return self.reported

    def state(self) -> dict[str, Any]:
        """What the unit does now."""
        now = self.unit.reactor.monotonic()
        left = self.until - now
        minutes = max(0, int(left / 60.0))
        if left > 0.0:
            state = "starting" if now < self.hot_at else "heating"
        elif now < self.cool_at:
            state = "cooldown"
        else:
            return dict(self.NOT_KNOWN, state="idle")
        return {"state": state, "target": self.target, "remaining": minutes}


class FakeAce2k:
    """printer.lookup_object("ace2k")"""

    name = None  # the plain [ace2k] section
    NO_ENV = {"chamber": None, "humidity": None, "env_valid": []}

    def __init__(self, printer: Any) -> None:
        self.printer = printer
        self.reactor = printer.get_reactor()
        self.fake_lanes = [FakeLane() for _ in range(LANES)]
        self.link = FakeLink(self)
        self.feed = FakeFeed(self)
        self.dryer = FakeDryer(self)
        self.stuck_readers: set[int] = set()
        self.tag_read: Callable[[int, str], None] = self._tag_read
        self.answer_s = 0.01
        self.env: dict[str, Any] = {
            "chamber": 24.5,
            "humidity": 31.0,
            "env_valid": ["chamber"],
        }
        # Set by the test: moves the head's switch
        self.head_switch: Callable[[int, bool], None] = lambda lane, on: None
        self.lanes_timer = self.reactor.register_timer(
            self._report_lanes, self.reactor.NOW
        )
        self.dryer_timer = self.reactor.register_timer(
            self._report_dryer, self.reactor.NOW
        )

    def wait(self, seconds: float) -> None:
        self.reactor.pause(self.reactor.monotonic() + seconds)

    def later(self, seconds: float, job: Callable[[], None]) -> None:
        when = self.reactor.monotonic() + seconds
        self.reactor.register_callback(lambda eventtime: job(), when)

    def get_status(self, _eventtime: float) -> dict[str, Any]:
        online = self.link.online
        return {
            "lanes": [self._lane_status(lane) for lane in self.fake_lanes],
            "dryer": self.dryer.status(),
            **(self.env if online else self.NO_ENV),
        }

    def _lane_status(self, lane: FakeLane) -> dict[str, Any]:
        if not lane.filled:
            lane.uid = None
        # A slot that changes is an event, it doesn't wait for the report
        return {
            "insert": lane.filled if lane.reported else None,
            "mode": lane.reported.get("mode"),
            "error": lane.reported.get("error"),
            "encoder_mm": lane.reported.get("encoder_mm"),
            "scale_source": lane.scale_source,
            "tag": {
                "uid": lane.uid,
                "record": lane.record if lane.uid else None,
            },
        }

    def _report_lanes(self, eventtime: float) -> float:
        for index, lane in enumerate(self.fake_lanes):
            if self.link.online:
                lane.reported = {
                    "mode": lane.mode,
                    "error": lane.error,
                    "encoder_mm": lane.encoder_mm,
                }
            follows = lane.run and lane.mode == "following"
            if follows and not lane.filled and not lane.run.tail:
                lane.run.tail = True
                lane.last_event = dict(lost_event("following", 0), kind="tail")
                self.send_feed_event(index, lane.last_event)
        return eventtime + LANES_REPORT_S

    def _report_dryer(self, eventtime: float) -> float:
        if self.link.online:
            self.dryer.reported = self.dryer.state()
        return eventtime + REPORT_S

    def show_switch(self, lane_index: int) -> None:
        lane = self.fake_lanes[lane_index]
        self.head_switch(
            lane_index, lane.leftover or lane.tip_mm >= lane.switch_mm
        )

    # What happens to the unit

    def end_run(self, lane_index: int, kind: str, **how: Any) -> None:
        """End what runs on the lane now, for example a follow."""
        lane = self.fake_lanes[lane_index]
        self.feed.finish(lane, lane.run, End(kind, **how))

    def link_down(self) -> None:
        self.link.proven = False
        self.dryer.reported = self.dryer.NOT_KNOWN
        for index, lane in enumerate(self.fake_lanes):
            lane.reported = {}
            if lane.run is not None:
                self.end_run(index, "stopped_link")
        self._send_link(False)

    def link_up(self) -> None:
        self.link.proven, self.link.absent = True, False
        self._send_link(True)

    def _send_link(self, online: bool) -> None:
        event = {"unit": self.name, "online": online}
        self.printer.send_event("ace2k:link", event)

    def send_feed_event(self, lane_index: int, event: dict) -> None:
        event = dict(event, unit=self.name)
        self.printer.send_event("ace2k:feed_event", lane_index, event)

    # The tag readers. Lanes 0 and 1 share one, and 2 and 3 the other

    def tag_passes(self, index: int) -> None:
        """A tag is read only in a "load", and only if the other lane of the
        reader doesn't load too."""
        lane, beside = self.fake_lanes[index], self.fake_lanes[index ^ 1]
        if (
            lane.tag is None
            or lane.by_hand
            or lane.run.move.mode != "load"
            or (beside.run and beside.run.move.mode == "load")
            or index // 2 in self.stuck_readers
        ):
            return
        self.wait(lane.proof_s)
        if lane.unread:
            lane.unread -= 1
            return
        self.tag_read(index, lane.tag)

    def _tag_read(self, index: int, uid: str) -> None:
        self.fake_lanes[index].uid = uid

    def forget_tag(self, index: int) -> None:
        self.fake_lanes[index].uid = None
        self.fake_lanes[index].by_hand = False

    def reset_readers(self) -> None:
        """The unit skips a reader that is in use, while a lane of it moves."""

        def reset() -> None:
            for reader in (0, 1):
                pair = self.fake_lanes[2 * reader : 2 * reader + 2]
                if not any(lane.run and not lane.uid for lane in pair):
                    self.stuck_readers.discard(reader)

        self.later(RESET_S, reset)


NO_ANSWER = NoAnswerError("ace2k: start: no answer from the unit")


class FakeSpoolman:
    """Moonraker, with Spoolman behind it."""

    def __init__(self, afc: Any, spools: dict[str, int]) -> None:
        self.reactor = afc.reactor
        self.spools = spools  # by the UID of their tag
        self.answer_s = 0.1
        self.answer: Any = None  # instead of the right one
        self.up = True
        self.asked: list[dict] = []
        afc.spoolman = "http://spoolman"
        afc.moonraker.host = "http://localhost"
        afc.moonraker._get_results = self._scan
        afc.moonraker.get_spool = self._get_spool

    def _wait(self) -> None:
        self.reactor.pause(self.reactor.monotonic() + self.answer_s)

    def _scan(self, request: Any, print_error: bool) -> Any:
        assert request.full_url == "http://localhost/server/spoolman/proxy"
        body = json.loads(request.data)
        self.asked.append(body)
        self._wait()
        if self.answer is not None or not self.up:
            return self.answer
        spool = self.spools.get(body["body"]["uid"])
        return {"response": {"matched_spool_id": spool}, "error": None}

    def _get_spool(self, spool_id: int) -> dict | None:
        self._wait()
        filament = {"material": "PETG", "color_hex": "112233"}
        filament |= {"density": 1.2, "diameter": 1.75}
        return self.up and {"filament": filament, "remaining_weight": 640.0}
