# Automatic drying for the ACE 2 Pro: it starts its own dryer once the air in the
# box has been humid for a while. Off until AFC_ACE_AUTO_DRY ENABLE=1 (or
# auto_dry: True in the unit's section), since it turns a heater on by itself.
#
# Copyright (C) 2026  OpenCreator
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

from typing import Any, List, Optional, Tuple

TICK = 30.0
HUMID_FOR = 600.0       # seconds above the limit before it starts: not for an open lid
STALE = 60.0            # a humidity older than this is not one to heat on
MOST_TRIES = 3          # cycles in a row that leave the box humid

# What a material is dried at by itself, and the most it takes when somebody chose
# a temperature, C. A spool in the box goes soft before its filament does, so these
# are lower than an oven's. By the start of its name, in this order: PLA-CF is PLA,
# and PA comes last as other names start with it.
UNKNOWN_C = 45.0
COOLEST_C = 35
MATERIALS = (("PLA", 50.0, 55.0), ("PVA", 50.0, 70.0), ("PVB", 50.0, 55.0), ("BVOH", 50.0, 70.0),
             ("TPU", 55.0, 70.0), ("TPE", 55.0, 70.0), ("PEBA", 55.0, 70.0),
             ("PET", 65.0, 70.0), ("PCTG", 65.0, 70.0), ("HIPS", 65.0, 70.0), ("PP", 55.0, 70.0),
             ("ABS", 70.0, 70.0), ("ASA", 70.0, 70.0), ("PC", 70.0, 70.0), ("PA", 70.0, 70.0),
             ("NYLON", 70.0, 70.0))


def drying_temp(material: Optional[str], chosen: Optional[float] = None) -> float:
    """Somebody who chose a temperature is believed about a material that isn't
    known here, but not about PLA at 70."""
    name = (material or "").strip().upper()
    for start, usual, most in MATERIALS:
        if name.startswith(start):
            return usual if chosen is None else min(chosen, most)
    return UNKNOWN_C if chosen is None else chosen


class ACE2AutoDry:
    cmd_help = "Dry by itself when the ACE 2 Pro's box is humid"

    def __init__(self, unit: Any, config: Any) -> None:
        self.unit = unit
        self.afc = unit.afc
        self.printer = unit.printer
        self.enabled = config.getboolean("auto_dry", False)
        self.humidity = config.getint("auto_dry_humidity", 40, minval=10, maxval=90)
        # None: by the most delicate material in the box
        self.temperature = config.getfloat("auto_dry_temperature", None, minval=35.0,
                                           maxval=unit.max_dryer_temperature)
        self.duration = config.getfloat("auto_dry_duration", 240.0, minval=30.0, maxval=1440.0)
        # Minutes before the next cycle: a box that is still warm reads too dry,
        # and a dryer stopped by hand is not to start again at once
        self.rest = config.getfloat("auto_dry_rest", 120.0, minval=30.0)
        self.while_printing = config.getboolean("auto_dry_while_printing", False)
        self.state = ""
        self._key = "auto_dry_" + unit.name.lower()
        self._was_drying = False
        self._humid_since: Optional[float] = None
        self._rest_until = 0.0
        self._tries = 0
        self._told = False
        unit.gcode.register_mux_command("AFC_ACE_AUTO_DRY", "UNIT", unit.name, self.cmd,
                                        desc=self.cmd_help)
        self.printer.register_event_handler("klippy:ready", self._ready)

    def _ready(self) -> None:
        saved = self.printer.lookup_object("save_variables", None)
        if saved is not None:
            value = saved.allVariables.get(self._key)
            # [0 or 1, humidity, temperature or 0], as cmd() saves it; without the
            # temperature it's from before that could be chosen
            if (isinstance(value, (list, tuple)) and len(value) in (2, 3)
                    and all(isinstance(v, int) for v in value)
                    and 10 <= value[1] <= 90):
                self.enabled, self.humidity = bool(value[0]), value[1]
                if len(value) == 3 and (value[2] == 0 or COOLEST_C <= value[2]):
                    self.temperature = value[2] or None
        reactor = self.afc.reactor
        reactor.register_timer(self._tick, reactor.monotonic() + TICK)

    def get_status(self) -> dict:
        return {"ace_auto_dry": self.enabled, "ace_auto_dry_humidity": self.humidity,
                "ace_auto_dry_temperature": self.temperature or 0,
                "ace_auto_dry_state": self.state if self.enabled else ""}

    def _filled(self) -> List[Tuple[int, str]]:
        """(slot, material) of every slot that has filament."""
        slots = (self.unit._cached_hw_status or {}).get("slots") or []
        found = []
        for name, slot in self.unit._slot_map.items():
            lane = self.unit.lanes.get(name)
            if (lane is not None and 0 <= slot < len(slots)
                    and (slots[slot] or {}).get("status") != "empty"):
                found.append((slot, lane.material or ""))
        return sorted(found)

    def target(self) -> float:
        """What the box may be dried at: never more than its most delicate
        spool takes, also at a chosen temperature."""
        temp = min(drying_temp(material, self.temperature) for _, material in self._filled())
        return min(temp, self.unit.max_dryer_temperature)

    def _tick(self, eventtime: float) -> float:
        try:
            self.state = self._look(eventtime)
        except Exception as e:
            self.state = "error"
            self.unit.logger.warning(f"ACE {self.unit.name}: automatic drying: {e}")
        return self.afc.reactor.monotonic() + TICK

    def _look(self, now: float) -> str:
        unit = self.unit
        seen = unit._hw_status_time
        if (unit._ace is None or not unit._ace.connected
                or seen is None or now - seen > STALE):
            self._humid_since = None
            return "no_reading"
        dryer = (unit._cached_hw_status or {}).get("dryer_status") or {}
        if str(dryer.get("status") or "").strip().lower() not in unit._DRYER_IDLE:
            self._was_drying, self._humid_since = True, None
            return "drying"
        if self._was_drying:
            self._was_drying = False
            self._rest_until = now + self.rest * 60.0
        if not self.enabled:
            self._humid_since = None
            return ""
        if now < self._rest_until:
            return "resting"
        humidity = unit._box_climate()[1]
        if not humidity:  # 0 is what it says without a sensor
            self._humid_since = None
            return "no_reading"
        if humidity < self.humidity:
            self._humid_since, self._tries, self._told = None, 0, False
            return "dry"
        if self._tries >= MOST_TRIES:
            if not self._told:
                self._told = True
                self.unit.logger.warning(
                    f"ACE {unit.name} is still at {humidity:.0f}% after {MOST_TRIES} "
                    "drying cycles, so automatic drying stopped. Check that its lid "
                    "closes and its desiccant is fresh, then run "
                    f"AFC_ACE_AUTO_DRY UNIT={unit.name} ENABLE=1.")
            return "gave_up"
        if self._humid_since is None:
            self._humid_since = now
        if now - self._humid_since < HUMID_FOR:
            return "humid"
        if not self._filled():
            return "empty"
        if not self.while_printing and (self.afc.function.is_printing()
                                        or self.afc.function.is_paused()):
            return "printing"
        if unit._operation_active or (unit._cached_hw_status or {}).get("status") != "ready":
            return "busy"
        temp = self.target()
        unit._ace.start_drying(temp, 7000, self.duration)
        self._tries += 1
        self._humid_since, self._was_drying = None, True
        unit.logger.info(f"ACE {unit.name} is at {humidity:.0f}%: drying at {temp:g}C for "
                         f"{self.duration:g} min")
        return "drying"

    def cmd(self, gcmd: Any) -> None:
        """
        Turns automatic drying on or off, and sets from what humidity and at what
        temperature: 0 is by material. Kept across restarts. Without parameters it
        says how things are.

        Usage
        -------
        `AFC_ACE_AUTO_DRY UNIT=<unit> [ENABLE=<0|1>] [HUMIDITY=<percent>] [TEMP=<C>]`
        """
        enabled = gcmd.get_int("ENABLE", None, minval=0, maxval=1)
        humidity = gcmd.get_int("HUMIDITY", None, minval=10, maxval=90)
        temp = gcmd.get_int("TEMP", None, minval=0, maxval=int(self.unit.max_dryer_temperature))
        if temp is not None and 0 < temp < COOLEST_C:
            raise gcmd.error(f"TEMP is {COOLEST_C} or more, or 0 to go by the material")
        if enabled is not None:
            self.enabled = bool(enabled)
            self._tries, self._told, self._humid_since = 0, False, None
        if humidity is not None:
            self.humidity = humidity
        if temp is not None:
            self.temperature = temp or None
        if ((enabled is not None or humidity is not None or temp is not None)
                and self.printer.lookup_object("save_variables", None) is not None):
            self.unit.gcode.run_script_from_command(
                f'SAVE_VARIABLE VARIABLE={self._key} '
                f'VALUE="[{int(self.enabled)}, {self.humidity}, {int(self.temperature or 0)}]"')
        if not self.enabled:
            gcmd.respond_info(f"ACE {self.unit.name}: automatic drying is off")
            return
        gcmd.respond_info(f"ACE {self.unit.name}: dries by itself from {self.humidity}% "
                          f"humidity, at {f'{self.temperature:g}C' if self.temperature else 'what the material takes'}"
                          f", for {self.duration:g} min"
                          + ("" if self.while_printing else ", not during a print"))
