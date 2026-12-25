# Sets a lane's spool from the tag on it, with the tags of Spoolman 0.27.
#
# It only needs the tag's UID, so a unit with any kind of reader can use it. If
# the reader can also tell what is written on the tag, that is the second choice.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import json
import re
from typing import TYPE_CHECKING, Any, Callable
from urllib.parse import urljoin
from urllib.request import Request

if TYPE_CHECKING:
    from extras.AFC import afc
    from extras.AFC_lane import AFCLane

NO_SPOOLMAN = "Spoolman doesn't answer, so its tag can't be looked up"
NOT_SET_UP = "AFC found no Spoolman, so its tag can't be used"
OLD_SPOOLMAN = "Spoolman can't look up its tag. It needs version 0.27 or newer"
NOT_LINKED = "its tag isn't linked to a spool in Spoolman"
# A temperature outside of these was read wrong
NOZZLE_C, BED_C = (150, 350), (1, 130)
NAMES = ("spool_vendor", "filament_name", "filament_id")


def clean(text: str | None) -> str:
    return "".join(c for c in text or "" if c.isprintable()).strip()


def middle(low: int | None, high: int | None, limits: tuple) -> int | None:
    """The temperature to use of a tag's range, if that makes sense."""
    low, high = low or 0, high or 0
    temp = (low + high) // 2 if low else high
    good = low <= high and limits[0] <= temp <= limits[1]
    return temp if good else None


class TagSpoolman:
    def __init__(self, afc: afc) -> None:
        self.afc = afc
        self.logger = afc.logger
        # The lanes that wait for their tag, and the generation of AFC's spool
        # data then. AFC counts it up when the user sets a spool or a material,
        # and when the spool is taken out: the tag is ignored after that
        self._expected: dict[str, int] = {}
        # Their NAMES then. AFC doesn't count it when the user sets those
        self._names: dict[str, list[str]] = {}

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
        self._names[lane.name] = [getattr(lane, name) for name in NAMES]

    def expects(self, lane: AFCLane) -> bool:
        generation = self._expected.get(lane.name)
        return generation == lane._spool_request_generation

    def set_spool(self, lane: AFCLane, read_tag: Callable) -> None:
        """Give an expecting lane the spool of its tag, or else what is written
        on it: the brand, material, colour and temperatures in its "record".
        Waits for Spoolman."""
        generation, tag = self._expected.pop(lane.name), read_tag()
        spool_id, problem = self._look_up(tag["uid"])
        if generation != lane._spool_request_generation:
            return
        if read_tag()["uid"] != tag["uid"]:
            # Taken out, or the ACE lost it for a moment: wait for a tag again
            self._expected.setdefault(lane.name, generation)
            return
        if spool_id is None:
            # A spool that is set stays: Spoolman may only be away for a moment
            if not lane.spool_id and self._fill(lane, tag["record"], problem):
                return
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

    def _fill(
        self, lane: AFCLane, record: dict[str, Any] | None, problem: str
    ) -> bool:
        get = (record or {}).get
        brand, material = clean(get("brand")), clean(get("material"))
        rgb = re.match("[0-9A-Fa-f]{6}", get("color_rgba") or "")
        color = f"#{rgb[0].lower()}" if rgb else ""
        if not material and not color:
            return False
        nozzle = middle(get("hotend_min_c"), get("hotend_max_c"), NOZZLE_C)
        bed = middle(get("bed_min_c"), get("bed_max_c"), BED_C)
        lane.material, lane.color = material, color or "#000000"
        lane.multi_color, lane.color_mode = [], ""
        lane.extruder_temp, lane.bed_temp = nozzle, bed
        for name, before, new in zip(
            NAMES, self._names[lane.name], (brand, "", "")
        ):
            if getattr(lane, name) == before:  # else the user has set it
                setattr(lane, name, new)
        if lane.spool_vendor != brand:
            brand = ""
        lane.send_lane_data()
        self.afc.save_vars()
        self.afc.spool.set_snapmaker_filament_params(lane)
        heat = nozzle and f"nozzle {nozzle} C", bed and f"bed {bed} C"
        taken = ", ".join(filter(None, (brand, material, color, *heat)))
        text = f"{lane.name}: taken from its tag: {taken}."
        if problem != NOT_SET_UP:
            text += f" No spool is set: {problem}."
        if not material:
            text += " Set the material by hand."
        self.logger.info(text)
        return True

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
