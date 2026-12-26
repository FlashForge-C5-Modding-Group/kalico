# A new spool in a slot of an AFC_ACE2K unit: pulled in to its head, and its
# tag read on the way.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

from contextlib import suppress
from typing import TYPE_CHECKING, Any, Callable

from extras.AFC_ACE2K_moves import MoveFailed
from extras.AFC_tag_spoolman import TagSpoolman

if TYPE_CHECKING:
    from extras.AFC_ACE2K import afcACE2K
    from extras.AFC_lane import AFCLane
    from extras.AFC_utils import AFCGcmd

HELD = (
    "the ACE holds the filament, and pulls it in when the slot beside it is "
    "done"
)


class Inserts:
    def __init__(self, unit: afcACE2K) -> None:
        self.unit = unit
        self.afc = unit.afc
        self.moves = unit.moves
        self.logger = unit.logger
        self.tags = TagSpoolman(unit.afc)
        self.running: set[str] = set()

    def start(self, lane: AFCLane) -> None:
        """Take in the spool of a lane, in a job of its own."""
        self.running.add(lane.name)
        lane.loaded_to_hub = True  # from now on it is the ACE's
        self.tags.new_spool(lane)
        self.afc.save_vars()
        self._in_background(self._take_in, lane)

    def check_tag(self, lane: AFCLane) -> None:
        """A tag that wasn't read in time can still come, with any move."""
        if self.tags.expects(lane) and self._tag(lane)["uid"]:
            self._in_background(self.set_spool, lane)

    def _in_background(
        self, job: Callable[[AFCLane], None], lane: AFCLane
    ) -> None:
        self.unit.reactor.register_callback(
            lambda eventtime: self.unit.guarded(job, lane)
        )

    def _take_in(self, lane: AFCLane) -> None:
        try:
            lane.set_loaded(gcmd="callback")  # with a spool chosen before
            if self.moves.reader_busy(lane):
                with suppress(MoveFailed):  # the way in will tell
                    self.moves.hold_waiting(lane)
                    self.logger.info(f"{lane.name}: {HELD}.")
            with self.moves.hold(lane):
                self.moves.insert(lane)
            self.set_spool(lane)
        except MoveFailed as e:
            if self.moves.slot(lane)["insert"] is not False:
                self.logger.error(
                    f"{lane.name}: the spool wasn't pulled in to its head, "
                    f"because {e.problem}. To try again, run "
                    f"ACE_READ_TAG LANE={lane.index}, or eject it and push "
                    "the filament in firmly again."
                )
            return
        finally:
            self.running.discard(lane.name)
        self.unit.on_filament_insert(lane, gcmd="callback")
        lane._post_prep_user_macro(gcmd="callback")

    def read_again(self, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """Reset the reader, and pull the spool's tag by once more."""
        with self.moves.hold(lane):
            self.afc.run_script(f"ACEK_RFID_FORGET LANE={lane.index}", gcmd)
            self.tags.expect(lane)  # not before, or the old tag is taken
            self.afc.run_script("ACEK_HEALTH RUN=1", gcmd)
            # The self-test only resets a reader while its lanes stand still
            reactor = self.unit.reactor
            reactor.pause(reactor.monotonic() + self.unit.settings.reader_wait)
            self.moves.read_again(lane)
        self.set_spool(lane)

    def set_spool(self, lane: AFCLane) -> None:
        """Set the spool from the tag, unless the user has set it."""
        if not self.tags.expects(lane):
            return
        if self._tag(lane)["uid"]:
            self.tags.set_spool(lane, lambda: self._tag(lane))
        else:
            self.logger.info(
                f"{lane.name}: no tag was read. Set the spool or its material "
                f"by hand, or run ACE_READ_TAG LANE={lane.index}."
            )

    def _tag(self, lane: AFCLane) -> dict[str, Any]:
        return self.moves.slot(lane)["tag"]
