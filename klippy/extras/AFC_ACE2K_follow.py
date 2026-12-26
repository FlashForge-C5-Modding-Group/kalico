# Every loaded lane of an AFC_ACE2K unit follows its head, or its print pauses.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

from dataclasses import dataclass
from typing import TYPE_CHECKING

from extras.ace2k_link import OFFLINE
from extras.AFC_ACE2K_moves import NOT_FEEDING, MoveFailed, slot_of

if TYPE_CHECKING:
    from extras.AFC_ACE2K import afcACE2K
    from extras.AFC_lane import AFCLane

RETRY_S = 1.0  # between two starts of a follow

PRINTS, HEATED, IDLE = 2, 1, 0  # how soon a head needs its filament


@dataclass
class Trouble:
    """A loaded lane that should follow its head and does not."""

    since: float
    need: int  # of the head, at the last check
    # An error stays until the head needs the filament more than before: the
    # print goes on, or Resume heats the head for its purge. Then it is cleared
    # once.
    may_clear: bool = False
    tried: float = 0.0  # the last start of the follow
    told: bool = False


class FollowCheck:
    """Reads the state of the lanes, but never changes it."""

    def __init__(self, unit: afcACE2K) -> None:
        self.unit = unit
        self.afc = unit.afc
        self.ace = unit.ace
        self.moves = unit.moves
        self.logger = unit.logger
        self.reactor = unit.reactor
        self.grace = unit.settings.follow_grace
        self.heated_from = unit.settings.heated_from
        self._trouble: dict[str, Trouble] = {}
        self._pausing = False

    def check(self, lane: AFCLane) -> None:
        """Start the follow of a loaded lane that has none. If the lane that
        prints stays without one, pause."""
        if (
            not lane.tool_loaded
            or self.moves.busy(lane)
            or self.moves.following(lane)
            or self._fed_out(lane)
        ):
            self._trouble.pop(lane.name, None)
            return

        slot = self.moves.slot(lane)
        # After a clear, the report still shows the old error for a moment
        starting = self.ace.feed.is_following(slot_of(lane))
        in_error = slot["mode"] == "error" and not starting
        now = self.reactor.monotonic()
        need = self._need(lane)
        printing = need == PRINTS
        trouble = self._trouble.setdefault(lane.name, Trouble(now, need))
        if need != trouble.need:
            trouble.may_clear = need > trouble.need
            trouble.need = need
        if not printing:
            trouble.since = now

        wait = 0.0
        if lane.name in self.unit.old_piece:
            problem = self.unit.old_end_problem(lane)
            if not self.ace.link.online:
                problem = f"{OFFLINE}, and {problem}"
        elif not self.ace.link.online:
            problem = OFFLINE
        elif in_error and not trouble.may_clear:
            problem = self.moves.error_text(lane)
        elif now - trouble.tried < RETRY_S:
            return
        else:
            trouble.tried = now
            trouble.may_clear = False
            problem = self._try_follow(lane, clear=in_error)
            wait = self.grace

        if printing:
            if now - trouble.since >= wait:
                trouble.told = True
                self.pause(lane, problem)
        elif in_error and not trouble.told:
            trouble.told = True
            self.logger.warning(
                f"{lane.name}: {problem}. Fix it before you print with this "
                "lane."
            )

    def _fed_out(self, lane: AFCLane) -> bool:
        """Whether the end of an empty spool has left the ACE, or is still
        being fed out."""
        return lane.name in self.unit.old_piece and (
            not lane.loaded_to_hub or self.ace.feed.is_following(slot_of(lane))
        )

    def _try_follow(self, lane: AFCLane, clear: bool) -> str:
        """Start the follow. Returns why it may not be running."""
        try:
            self.moves.follow(lane, clear)
        except MoveFailed as e:
            return e.problem
        return NOT_FEEDING

    def _need(self, lane: AFCLane) -> int:
        head = lane.extruder_obj
        if not head.on_shuttle():
            return IDLE
        if self.afc.function.is_printing():
            return PRINTS
        heater = head.toolhead_extruder.get_heater()
        return HEATED if heater.target_temp >= self.heated_from else IDLE

    def pause(self, lane: AFCLane, problem: str, do: str = "Fix it") -> None:
        """Pause if the lane prints, in a job of its own: it waits for the
        running G-code."""
        if not self._pausing and self._need(lane) == PRINTS:
            self._pausing = True
            text = (
                f"{lane.name}: {problem}. The print is paused. {do}, then "
                "press Resume."
            )
            self.reactor.register_callback(
                lambda eventtime: self.unit.guarded(self._run_pause, text)
            )

    def _run_pause(self, text: str) -> None:
        try:
            self.afc.error.pause_resume.send_pause_command()
            self.afc.error.AFC_error(text, gcmd="callback")
        finally:
            self._pausing = False
