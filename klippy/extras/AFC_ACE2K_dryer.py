# The dryer of an AFC_ACE2K unit, as a row in Fluidd.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import math
from typing import TYPE_CHECKING, Any, NamedTuple

from extras.ace2k_dryer import ACTIVE, REFUSAL_TEXT, REPORT_S, DryerRefused
from extras.ace2k_link import OFFLINE

if TYPE_CHECKING:
    from extras.AFC_ACE2K import afcACE2K

    from klippy.configfile import ConfigWrapper
    from klippy.gcode import GCodeCommand


# Kalico needs up to 5 s to notice that a link is dead. Until then ace2k still
# shows the last report from before
LINK_LOSS_S = 7.0


class Cycle(NamedTuple):
    """A drying cycle. It runs to its end, with or without the printer."""

    target: int
    end: float


class DryerRow:
    """Temperature, humidity and drying target of the ACE.

    Fluidd offers a target, and shows humidity, on a "temperature_fan".

    The ACE's dryer heats with mains power, so the row never says "off" on a
    guess. None in a field means "not known"."""

    def __init__(self, unit: afcACE2K, config: ConfigWrapper) -> None:
        self.name = unit.name
        self.ace = unit.ace
        self.settings = unit.settings
        self.logger = unit.logger
        self.reactor = unit.reactor
        # The cycle that runs as far as we know. ace2k forgets it when the
        # link drops, but the ACE goes on.
        self._cycle: Cycle | None = None
        self._trust_report_at = 0.0
        self.object_name = f"temperature_fan {self.name}"
        unit.printer.add_object(self.object_name, self)
        # Fluidd takes a target only within the limits of a config section
        limits = {
            "min_temp": 0.0,
            "max_temp": float(self.settings.max_dryer_temperature),
        }
        for option, value in limits.items():
            section = self.object_name.lower()
            config.access_tracking[(section, option)] = value
        unit.gcode.register_mux_command(
            "SET_TEMPERATURE_FAN_TARGET",
            "TEMPERATURE_FAN",
            self.name,
            self.cmd_SET_TARGET,
            desc=self.cmd_SET_TARGET_help,
        )

    def read(self) -> dict[str, Any]:
        """What is known now. Without a cycle, target and minutes are 0."""
        ace = self.ace.get_status(0.0)
        report = ace["dryer"]
        now = self.reactor.monotonic()
        if report["state"] is not None and now >= self._trust_report_at:
            self._cycle = None
            if report["state"] in ACTIVE:
                # The ACE counts whole minutes down, the one that runs is left out
                minutes = report["remaining"] + 1
                self._cycle = Cycle(report["target"], now + minutes * 60.0)
        elif self._cycle and now >= self._cycle.end:
            self._cycle = None

        if self._cycle:
            target = self._cycle.target
            minutes = math.ceil((self._cycle.end - now) / 60.0)
        else:
            target = minutes = None if report["state"] is None else 0
        valid = "chamber" in ace["env_valid"]
        return {
            "temperature": ace["chamber"] if valid else None,
            "humidity": ace["humidity"],
            "dryer": {"target": target, "minutes_left": minutes},
        }

    def get_status(self, eventtime: float | None = None) -> dict[str, Any]:
        now = self.read()
        target = now["dryer"]["target"]
        return {
            "temperature": now["temperature"],
            "humidity": now["humidity"],
            "target": target,
            "speed": None if target is None else float(target > 0),
        }

    def link_lost(self) -> None:
        dryer = self.read()["dryer"]
        if dryer["target"]:
            self.logger.warning(
                f"{self.name}: the ACE was drying at {dryer['target']} C. If "
                "it still has power, it goes on without the printer, for up "
                f"to {dryer['minutes_left']} more minutes. The printer can't "
                "see whether it does. To be sure that it stops, switch the "
                "ACE off at its power."
            )

    cmd_SET_TARGET_help = "Dry at TARGET degrees C. 0 stops the drying"

    def cmd_SET_TARGET(self, gcmd: GCodeCommand) -> None:
        target = round(gcmd.get_float("TARGET", 0.0, minval=0.0))
        limit = self.settings.max_dryer_temperature
        if target > limit:
            raise gcmd.error(f"{self.name}: dries at {limit} C at most")
        if not self.ace.link.online:
            raise gcmd.error(
                f"{self.name}: {OFFLINE}. If it is drying, only switching it "
                "off at its power stops it."
            )
        minutes = self.settings.dryer_duration
        try:
            if target:
                self.ace.dryer.start(target, minutes)
            else:
                self.ace.dryer.stop()
        except DryerRefused as e:
            reason = REFUSAL_TEXT.get(e.code, e.reason)
            raise gcmd.error(f"{self.name}: the dryer refused: {reason}")
        except ValueError as e:
            raise gcmd.error(f"{self.name}: {e}")
        except RuntimeError as e:
            if target:  # no answer: it may have started
                self._expect(target, minutes)
            raise gcmd.error(f"{self.name}: {e}")
        self._expect(target, minutes)
        if target:
            gcmd.respond_info(
                f"{self.name}: drying at {target} C for {minutes} minutes. "
                "It goes on to the end even without USB or with the printer "
                "off, so don't leave it alone."
            )

    def _expect(self, target: int, minutes: int) -> None:
        """Go by what was asked for until a report can show it."""
        now = self.reactor.monotonic()
        self._cycle = Cycle(target, now + minutes * 60.0) if target else None
        self._trust_report_at = now + REPORT_S + LINK_LOSS_S
