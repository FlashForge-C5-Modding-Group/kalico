# Sets a lane's spool from the tag on it, with the tags of Spoolman 0.27.
#
# It only needs the tag's UID, so a unit with any kind of reader can use it.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import json
from typing import TYPE_CHECKING
from urllib.parse import urljoin
from urllib.request import Request

if TYPE_CHECKING:
    from extras.AFC import afc
    from extras.AFC_lane import AFCLane

NO_SPOOLMAN = "Spoolman doesn't answer, so its tag can't be looked up"
NOT_SET_UP = "AFC found no Spoolman, so its tag can't be used"
OLD_SPOOLMAN = "Spoolman can't look up its tag. It needs version 0.27 or newer"
NOT_LINKED = "its tag isn't linked to a spool in Spoolman"


class TagSpoolman:
    def __init__(self, afc: afc) -> None:
        self.afc = afc
        self.logger = afc.logger
        # The lanes that wait for their tag, and the generation of AFC's spool
        # data then. AFC counts it up when the user sets a spool or a material,
        # and when the spool is taken out: the tag is ignored after that
        self._expected: dict[str, int] = {}

    def new_spool(self, lane: AFCLane) -> None:
        """Nothing is known of this spool until its tag is read, unless the
        user has set it before."""
        if lane.spool_id or lane.material or lane.color:
            return
        lane.color, lane.weight = "#000000", 1000
        lane.send_lane_data()
        self.expect(lane)

    def expect(self, lane: AFCLane) -> None:
        self._expected[lane.name] = lane._spool_request_generation

    def expects(self, lane: AFCLane) -> bool:
        generation = self._expected.get(lane.name)
        return generation == lane._spool_request_generation

    def set_spool(self, lane: AFCLane, uid: str) -> None:
        """Give an expecting lane the spool of its tag. Waits for Spoolman."""
        generation = self._expected.pop(lane.name)
        spool_id, problem = self._look_up(uid)
        if generation != lane._spool_request_generation:
            return
        if spool_id is None:
            self.logger.warning(
                f"{lane.name}: {problem}. Set the spool or its material by "
                "hand."
            )
            return
        self.afc.spool.set_spoolID(lane, spool_id, gcmd="callback")
        if lane.spool_id != spool_id:
            return  # AFC has said why
        self.logger.info(f"{lane.name}: tag read, it is spool {spool_id}.")
        if self.afc.current == lane.name:
            self.afc.spool.set_active_spool(spool_id)

    def _look_up(self, uid: str) -> tuple[int | None, str]:
        """Returns the tag's spool, or None and why there is none."""
        if self.afc.spoolman is None:
            return None, NOT_SET_UP
        moonraker = self.afc.moonraker
        scan = {
            "request_method": "POST",
            "path": "/v1/tag/scan",
            "use_v2_response": True,
            "body": {"uid": uid, "reader_id": "afc", "name": "AFC"},
        }
        request = Request(
            urljoin(moonraker.host, "server/spoolman/proxy"),
            json.dumps(scan).encode(),
            {"Content-Type": "application/json"},
        )
        answer = moonraker._get_results(request, print_error=False) or {}
        error, found = answer.get("error"), answer.get("response")
        if error and error.get("status_code") in (404, 405):
            return None, OLD_SPOOLMAN
        if not found:
            return None, NO_SPOOLMAN
        return found.get("matched_spool_id"), NOT_LINKED
