# Filament moves of an AFC_ACE2K unit.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

from contextlib import contextmanager
from typing import TYPE_CHECKING, Any, Callable, Iterator

from extras.ace2k_link import OFFLINE, FeedRefused, UnitOffline
from extras.AFC_ACE2K_settings import (
    TIP_BACK_MM,
    TIP_PULL,
    TIP_PURGE_MM,
    Settings,
)

from klippy.gcode import CommandError

if TYPE_CHECKING:
    from extras.AFC_ACE2K_head import Head
    from extras.AFC_lane import AFCLane

    from klippy.reactor import Reactor

STOP_WAIT_S = 5.0
FOLLOW_WAIT_S = 3.0  # the ACE reports once a second
REPORT_S = 1.2  # the encoder is part of that report
POLL_S = 0.05

# What the user reads for the words of ace2k
SENSORS_STOPPED = "the ACE's slot sensors have stopped"
TEXT = {
    # A move or a follow ended with
    "stuck": "the filament is stuck",
    "tangled": "the spool is tangled",
    "motor_stalled": "the ACE's motor is blocked",
    "timeout": "the filament did not get as far as it should",
    "blocked": "something in the tube blocks the filament",
    "runout": "the spool ran out",
    "unload_incomplete": "the ACE can't wind the last bit out. Pull it out of "
    "the slot by hand, and cut off its tip",
    "stopped": "the ACE was stopped",
    "stopped_link": OFFLINE,
    "stopped_sensors": SENSORS_STOPPED,
    # A move was refused
    "busy": "the ACE is busy with another move",
    "no_filament": "there is no filament in the slot",
    "sensors_stale": SENSORS_STOPPED,
}
NOT_FEEDING = (
    "the ACE did not start to feed. Look whether the spool can turn freely"
)
BY_HAND = (
    "heat the head, pull the filament out by hand and run UNSET_LANE_LOADED"
)


def text_of(word: str) -> str:
    return TEXT.get(word, f"the ACE reports {word}")


class MoveFailed(CommandError):
    """A move that did not do what it should. Its text is what the user sees.

    It is a G-code error, so it can leave a command without stopping Klipper."""

    def __init__(self, lane: AFCLane, problem: str) -> None:
        super().__init__(f"{lane.name}: {problem}")
        self.problem = problem


def slot_of(lane: AFCLane) -> int:
    """The lane's slot in ace2k, 0 to 3. The config counts from 1."""
    return lane.index - 1


def at_switch(lane: AFCLane) -> bool:
    """Whether the switch at the head's inlet sees filament."""
    return lane.extruder_obj.tool_start_state


class Moves:
    """Everything that turns a motor of the ACE.

    A move runs inside hold(), except hold_waiting(): one at a time for the two
    slots that share a tag reader, or a new spool's tag isn't read beside the
    neighbour's. A follow does not take the lock, because every loaded lane
    follows, also beside a move."""

    def __init__(self, reactor: Reactor, ace: Any, settings: Settings) -> None:
        self.reactor = reactor
        self.ace = ace
        self.feed = ace.feed  # see "Host interface" there
        self.settings = settings
        # How far a parked tip is before the head's switch, mm. Not there: not
        # known. Only in memory, because the switch can always tell
        self.gaps: dict[str, float] = {}
        self._locks = (reactor.mutex(), reactor.mutex())  # one per reader
        self._holders: set[str] = set()
        self._starting = reactor.mutex()  # held while a start is on its way

    @contextmanager
    def hold(self, lane: AFCLane) -> Iterator[None]:
        """Keep the lane's reader for its move. Waits for its turn."""
        with self._lock(lane):
            self._holders.add(lane.name)
            try:
                yield
            finally:
                self._holders.discard(lane.name)

    def _lock(self, lane: AFCLane) -> Any:
        return self._locks[slot_of(lane) // 2]

    def reader_busy(self, lane: AFCLane) -> bool:
        return self._lock(lane).test()

    def busy(self, lane: AFCLane) -> bool:
        """Whether a move has the lane: ours, or one typed by hand."""
        return lane.name in self._holders or self.feed.follow_paused(
            slot_of(lane)
        )

    def slot(self, lane: AFCLane) -> dict[str, Any]:
        """What the ACE reports of the lane's slot. None is "not known"."""
        return self.ace.get_status(0.0)["lanes"][slot_of(lane)]

    def error_text(self, lane: AFCLane) -> str:
        return text_of(self.slot(lane)["error"])

    # The follow

    def following(self, lane: AFCLane) -> bool:
        """Whether the ACE reports that the lane follows its head."""
        return self.feed.in_follow(slot_of(lane))

    def follow(self, lane: AFCLane, clear: bool) -> None:
        """Ask for the follow, unless it runs or is about to. ``clear`` says
        whether an error of the lane may be cleared for it."""
        with self._starting:
            if not self.feed.is_following(slot_of(lane)):
                self._start(
                    lane, "assist_both", 0.0, self.settings.speed, clear
                )

    def _follow_now(self, lane: AFCLane) -> None:
        """Start the follow, and wait until the ACE reports it."""
        self.follow(lane, clear=True)
        deadline = self.reactor.monotonic() + FOLLOW_WAIT_S
        while not self.following(lane):
            if self.reactor.monotonic() > deadline:
                raise MoveFailed(lane, NOT_FEEDING)
            self.reactor.pause(self.reactor.monotonic() + POLL_S)

    def stop(self, lane: AFCLane) -> None:
        """End the follow, and wait until it has ended.

        Call it inside hold(), or the unit's check starts the follow again."""
        slot = slot_of(lane)
        with self._starting:
            if not self.feed.is_following(slot):
                return
            try:
                self.feed.stop(slot)
            except UnitOffline:
                return  # the ACE stops by itself when its link ends
        deadline = self.reactor.monotonic() + STOP_WAIT_S
        while self.feed.is_following(slot):
            if self.reactor.monotonic() > deadline:
                raise MoveFailed(
                    lane,
                    "the ACE did not stop feeding. Switch it off at its "
                    "power, then on again",
                )
            self.reactor.pause(self.reactor.monotonic() + POLL_S)

    # Single moves

    def _start(
        self,
        lane: AFCLane,
        mode: str,
        mm: float,
        speed: float,
        clear: bool = True,
    ) -> tuple[Any, float]:
        """Start a move. Returns ace2k's Move, and how long to wait for it.

        From here on nobody knows where the tip is, until a move ends well."""
        self.gaps.pop(lane.name, None)
        slot = slot_of(lane)
        start = (slot, mode, mm, speed, mode in ("feed", "rollback"))
        try:
            seconds = self.feed.move_wait_s(
                slot, mm, speed, reverse=mode in ("rollback", "unload")
            )
            if mode == "load":
                seconds += self.settings.proof_wait
            try:
                return self.feed.start_move(*start), seconds
            except FeedRefused as e:
                if e.reason != "in_error" or not clear:
                    raise
                self.feed.clear(slot)
                return self.feed.start_move(*start), seconds
        except FeedRefused as e:
            raise MoveFailed(lane, text_of(e.reason))
        except UnitOffline:
            raise MoveFailed(lane, OFFLINE)
        except RuntimeError as e:  # the ACE did not answer
            raise MoveFailed(lane, str(e))

    def _end(
        self,
        lane: AFCLane,
        move: Any,
        seconds: float,
        *good: str,
        enough: Callable[[], bool] = lambda: False,
    ) -> dict[str, Any]:
        """Wait for the end of a move, and stop it if that takes too long, or
        if it has done ``enough``. Returns the final event if it is one of
        ``good``."""
        deadline = self.reactor.monotonic() + seconds
        event = None
        while event is None and self.reactor.monotonic() < deadline:
            if enough():
                good += ("stopped",)
                break
            event = move.wait(POLL_S)
        if event is None:
            try:
                self.feed.stop(slot_of(lane))
            except UnitOffline:
                pass  # its end is on its way, as "stopped_link"
            event = move.wait(STOP_WAIT_S)
            if event is None:
                raise MoveFailed(
                    lane, "the ACE did not say how its move ended. Try again"
                )
        if event["kind"] not in good:
            raise MoveFailed(lane, text_of(event["kind"]))
        return event

    def _run(
        self,
        lane: AFCLane,
        mode: str,
        mm: float,
        speed: float,
        *good: str,
        enough: Callable[[], bool] = lambda: False,
    ) -> dict[str, Any]:
        move, seconds = self._start(lane, mode, mm, speed)
        return self._end(lane, move, seconds, *good, enough=enough)

    def by_hand(self, lane: AFCLane, mm: float) -> None:
        """A small move that the user asked for."""
        mode = "feed" if mm > 0.0 else "rollback"
        self._run(lane, mode, abs(mm), self.settings.switch_speed, "done")

    def _push(
        self,
        lane: AFCLane,
        mode: str,
        mm: float,
        speed: float,
        near: float = 0.0,
        enough: Callable[[], bool] = lambda: False,
    ) -> None:
        """Feed ``mm``, or until it is ``enough``. A blocked tip often comes
        free, so the rest is sent again, unless less than ``near`` is left."""
        good = ("done", "loaded", "blocked")
        for _ in range(4):
            event = self._run(lane, mode, mm, speed, *good, enough=enough)
            mm -= event["filament_mm"]
            if event["kind"] != "blocked" or mm <= near:
                return
            mode = "feed"  # a short "load" winds back to look for the tag
        raise MoveFailed(
            lane,
            f"{TEXT['blocked']}, or the ACE doesn't grip it. Look at the tube "
            "and at the tip",
        )

    def _encoder(self, lane: AFCLane) -> float:
        """What the ACE's encoder has counted, once it has reported again."""
        self.reactor.pause(self.reactor.monotonic() + REPORT_S)
        mm = self.slot(lane)["encoder_mm"]
        if mm is None:
            raise MoveFailed(lane, OFFLINE)
        return mm

    # To and from the head's switch

    def to_switch(self, lane: AFCLane, mode: str = "feed") -> None:
        """Bring a tip that is anywhere in the tube to the head's switch, which
        stops the feed. In a "load" the ACE also looks for the tag."""
        s = self.settings
        if not at_switch(lane):
            most = self.gaps.get(lane.name, s.tube_length) + s.search_length
            self._push(
                lane, mode, most, s.pull_speed, enough=lambda: at_switch(lane)
            )
        if not at_switch(lane):
            raise MoveFailed(
                lane,
                "the filament did not get to the head's switch. Look whether "
                "the tube is in its place at both ends. If your tube is longer "
                "than the usual one, add the difference to tube_length, now "
                f"{s.tube_length:.0f}",
            )
        self.gaps[lane.name] = 0.0

    def _back_past_switch(self, lane: AFCLane) -> None:
        """Rewind until the head's switch doesn't see the filament any more."""
        s = self.settings
        if at_switch(lane):
            self._run(
                lane,
                "rollback",
                s.clear_length,
                s.switch_speed,
                "done",
                enough=lambda: not at_switch(lane),
            )
        if at_switch(lane):
            raise MoveFailed(
                lane,
                "the filament is rewound, but the head's switch still sees "
                "some. Take out what is left at the head",
            )
        # At most, so that the next feed ends long before the head's gears
        self.gaps[lane.name] = s.search_length

    # A new spool, and its tag

    def hold_waiting(self, lane: AFCLane) -> None:
        """Hold a spool that has to wait for the slot beside it, so nobody has
        to. Not inside hold(): a short feed leaves the reader to the neighbour."""
        s = self.settings
        self._run(lane, "feed", s.hold_length, s.hold_speed, "done")

    def insert(self, lane: AFCLane) -> None:
        """Bring a spool to the head's switch while its tag is read. It waits
        there: every insert and every ACE_READ_TAG ends here."""
        self.to_switch(lane, "load")

    def read_again(self, lane: AFCLane) -> None:
        """Take the filament back from the head's switch, and bring it there
        again while its tag is read."""
        s = self.settings
        if self._not_known_at_switch(lane):
            self._back_past_switch(lane)
        self.to_switch(lane)
        self._run(lane, "rollback", s.read_length, s.speed, "done")
        self.gaps[lane.name] = s.read_length
        self.insert(lane)

    def _not_known_at_switch(self, lane: AFCLane) -> bool:
        """The switch sees filament, but its tip can be anywhere behind it."""
        return at_switch(lane) and self.gaps.get(lane.name) != 0.0

    # Load

    def load(self, head: Head, to_gears: bool) -> None:
        """Bring the filament into the nozzle. The lane follows then.
        ``to_gears``: only to just before the head's gears."""
        lane, s = head.lane, self.settings
        for last in (False, True):
            if self._not_known_at_switch(lane):
                self._back_out(head)
            self.to_switch(lane)
            before = head.wheel.pulse_count if head.wheel else 0
            self._push(lane, "feed", s.gears_length, s.speed, s.near_gears)
            if to_gears:
                return
            # A stuck wheel can't tell whether the head takes the filament.
            # The way back from the first try can free it
            if (
                last
                and head.wheel
                and head.wheel.pulse_count - before < s.wheel_works_pulses
            ):
                head.wheel = None
                head.afc.logger.warning(
                    f"{lane.name}: the filament wheel of its head "
                    f"({lane.extruder_obj.name}) doesn't turn, so this load "
                    "isn't checked."
                )
            if self._catch(head):
                return
        self._back_out(head)
        raise MoveFailed(
            lane,
            "the head's gears did not take the filament, two times. It waits "
            "just before the head. Look at its tip and at the head, then load "
            "again",
        )

    def _catch(self, head: Head) -> bool:
        """Push the tip into the turning gears and on into the nozzle.
        Returns whether the head has really taken it."""
        lane, s = head.lane, self.settings
        head.warm_up()
        move, _ = self._start(lane, "feed", s.catch_length, s.catch_speed)
        try:
            head.extrude(s.catch_length, s.catch_speed)
        finally:
            event = self._end(
                lane, move, FOLLOW_WAIT_S, "done", "blocked", "stopped"
            )
        if event["filament_mm"] < s.catch_length - s.near_gears:
            return False  # blocked before the gears: the wheel can't tell that
        head.warm_up()
        return self._push_in(head, s.nozzle_length)

    def _push_in(self, head: Head, mm: float) -> bool:
        """Extrude, while the ACE pushes along. Without its push the gears
        slip. Returns whether the head has the filament: if not, the wheel at
        its inlet stops although the ACE pushes. No wheel, no check."""
        lane, s, wheel = head.lane, self.settings, head.wheel
        self._follow_now(lane)
        before = wheel.pulse_count if wheel else 0
        head.extrude(mm, s.nozzle_speed)
        if not self.ace.link.online:
            raise MoveFailed(lane, OFFLINE)
        if wheel is None:
            return True
        pulled = (wheel.pulse_count - before) * s.wheel_pulse
        return pulled >= mm * s.grip_share

    def _back_out(self, head: Head) -> None:
        """Bring a tip that is anywhere in the head to before its switch."""
        head.warm_up()
        self._follow_now(head.lane)
        head.extrude(TIP_PULL[0] - self.settings.nozzle_length, TIP_PULL[1])
        self.stop(head.lane)
        self._back_past_switch(head.lane)

    # Unload

    def pull_tip_out(self, head: Head) -> bool:
        """Form the tip and pull it out of the head's gears.

        Returns whether the ACE has the filament then. If not, it was the end
        of a spool that lies loose in the tube."""
        lane = head.lane
        temp = head.tip_temp
        if not lane.loaded_to_hub:
            head.heat(temp)
            with head.tip_formed():
                head.extrude(*TIP_PULL)
            return False
        if self.slot(lane)["insert"] is False:
            return self._free_old_end(head)
        if not self._try_tip(head, temp):
            temp += self.settings.tip_retry_hotter
            self._push_back(head, temp, TIP_BACK_MM + TIP_PURGE_MM)
            if not self._try_tip(head, temp):
                self._push_back(head, temp, TIP_BACK_MM)
                self._fail_held(lane)
        return True

    def _fail_held(self, lane: AFCLane) -> None:
        raise MoveFailed(
            lane,
            "the head holds the tip of the filament, so nothing was rewound. "
            f"The lane is still loaded. Unload it again, or {BY_HAND}",
        )

    def _push_back(self, head: Head, temp: float, mm: float) -> None:
        """Undo the pull. The lane still counts as loaded, so the head must
        have the filament."""
        head.heat(temp)
        if not self._push_in(head, mm):
            raise MoveFailed(
                head.lane,
                "the head let go of the filament and does not take it back "
                f"in. So {BY_HAND}",
            )

    def _try_tip(self, head: Head, temp: float) -> bool:
        """Returns whether the filament came back with the head's gears."""
        lane = head.lane
        head.heat(temp)
        self._follow_now(lane)
        before = self._encoder(lane)
        with head.tip_formed():
            follows = self.following(lane)
            if follows:
                head.extrude(*TIP_PULL)
        self.stop(lane)
        if not follows or not self.ace.link.online:
            raise MoveFailed(
                lane,
                "the ACE stopped while the head let go of the filament, so "
                "nothing was rewound. The lane still counts as loaded. When "
                "the ACE is back, run UNSET_LANE_LOADED and load the lane "
                "again: that finds the tip wherever it is",
            )
        back = before - self._encoder(lane)
        return back >= TIP_BACK_MM - self.settings.tip_held_margin

    def _free_old_end(self, head: Head) -> bool:
        """The slot is empty, but the ACE's gear may hold the end of the
        filament. There it can only rewind, so it pulls along at the end."""
        lane = head.lane
        mm, speed = -TIP_PULL[0], TIP_PULL[1]
        self.stop(lane)
        head.heat(head.tip_temp)
        with head.tip_formed():
            move, seconds = self._start(lane, "rollback", mm, speed)
            try:
                head.extrude(*TIP_PULL)
            finally:
                event = self._end(
                    lane,
                    move,
                    seconds,
                    "done",
                    "stuck",
                    "unload_incomplete",
                )
        if event["kind"] == "unload_incomplete":
            return False  # its gear turned on nothing
        if event["kind"] == "stuck":
            self._fail_held(lane)
        return True

    def rewind(self, lane: AFCLane) -> None:
        """Bring a tip that is out of the head's gears back to its park."""
        s = self.settings
        way_out = s.gears_length + s.past_gears
        self._run(lane, "rollback", way_out, s.speed, "done")
        self._back_past_switch(lane)
        gap = s.tube_length - s.park_depth
        self._run(lane, "rollback", gap, s.speed, "done")
        self.gaps[lane.name] = gap

    def eject(self, lane: AFCLane) -> None:
        """Rewind until the slot is empty."""
        s = self.settings
        problem = MoveFailed(lane, "there is still filament in the slot")
        for _ in range(2):
            if self.slot(lane)["insert"] is False:
                return
            try:
                self._run(lane, "unload", s.eject_length, s.speed, "unloaded")
            except MoveFailed as e:  # the slot can be empty all the same
                problem = e
            self.reactor.pause(self.reactor.monotonic() + REPORT_S)
        if self.slot(lane)["insert"] is not False:
            raise problem
