# ACE_CALIBRATE of an AFC_ACE2K unit: how much filament each lane really feeds,
# measured by ace2k against the extruder of its head.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

from typing import TYPE_CHECKING

from extras.AFC_ACE2K_head import Head
from extras.AFC_ACE2K_moves import MoveFailed
from extras.AFC_respond import AFCprompt

from klippy.gcode import CommandError

if TYPE_CHECKING:
    from extras.AFC_ACE2K import afcACE2K
    from extras.AFC_lane import AFCLane

    from klippy.gcode import GCodeCommand

HELP = (
    "Correct how much filament a lane feeds, about 5 minutes. LANE: its slot, "
    "1 to 4, or ALL"
)
ASK = (
    "The printer homes, heats the head and pushes 500 mm of filament into the "
    "purge bucket, for each lane. Only an emergency stop ends it early. Is the "
    "bed clear, and has the bucket room?"
)


class Calibration:
    def __init__(self, unit: afcACE2K) -> None:
        self.unit = unit
        self.afc = unit.afc
        unit.gcode.register_command("ACE_CALIBRATE", self.cmd, desc=HELP)

    def reminder(self, lane: AFCLane) -> str:
        """For a lane that feeds with ace2k's default. It prints all the same."""
        if self.unit.moves.slot(lane)["scale_source"] != "default":
            return ""
        return f" Not calibrated yet: ACE_CALIBRATE LANE={lane.index}"

    def cmd(self, gcmd: GCodeCommand) -> None:
        which = gcmd.get("LANE").upper()
        slots = "1234" if which == "ALL" else [which]
        lanes = [self.unit.find_lane(slot, gcmd) for slot in slots]
        for lane in lanes:
            self._check(lane)
        prompt = AFCprompt(gcmd, self.unit.logger)
        if not gcmd.get_int("CONFIRM", 0):
            start = f"ACE_CALIBRATE LANE={which} CONFIRM=1"
            prompt.create_custom_p(
                "Calibrate the feed", ASK, [("Start", start, "primary")], True
            )
            return
        prompt.p_end()
        for lane in lanes:
            self._calibrate(lane, gcmd)
        gcmd.respond_info(
            "Calibrated. Run SAVE_CONFIG to keep it. That restarts Klipper."
        )

    def _check(self, lane: AFCLane) -> None:
        unit = self.unit
        unit._check_not_pulled_in(lane)
        for refused, why in (
            (unit.function.in_print(), "not during a print"),
            (not lane.prep_state, "its slot is empty. Put a spool in"),
            (
                lane.name in unit.old_piece,
                "its head has the end of an old spool. Unload it first",
            ),
            (not lane.material, "set its spool or its material first"),
        ):
            if refused:
                raise MoveFailed(lane, why)

    def _calibrate(self, lane: AFCLane, gcmd: GCodeCommand) -> None:
        head = Head(self.afc, lane, self.unit.settings, gcmd)
        try:
            # Homes, and picks up the head. A loaded lane isn't loaded again
            loaded = self.afc.TOOL_LOAD(lane, gcmd=gcmd)
            if not loaded or not lane.tool_loaded:  # AFC has said why
                raise MoveFailed(lane, "it wasn't loaded into its head")
            head.to_bucket()
            head.heat(self.afc.lane_load_temp(lane))
            with head.wheel_quiet():
                self.afc.run_script(
                    f"ACEK_CALIBRATE_ENCODER LANE={lane.index} AUTO=1",
                    gcmd=gcmd,
                )
            self.afc.run_script("_ACE_AUTOLOAD_DOCK", gcmd=gcmd)
        except CommandError as e:
            raise gcmd.error(
                f"{e}. The heater is off. To try again, run ACE_CALIBRATE "
                f"LANE={lane.index}."
            )
        finally:
            head.off()
