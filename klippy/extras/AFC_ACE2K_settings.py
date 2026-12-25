# The settings of an AFC_ACE2K unit, read once from its config section, and
# the tip moves.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from klippy.configfile import ConfigWrapper

# The tip moves for the Creator 5's hotend, tested as a set: (mm, mm/s) of the
# extruder. The first list forms the tip. Then the heater goes off, the fan
# blows for TIP_COOL_S or as long as the wipe takes, and the last move pulls
# the tip out of the gears.
TIP_FORM = (
    (10.0, 7.0),
    (-30.0, 30.0),
    (-10.0, 1.0),
    (20.0, 1000 / 60),
    (-20.0, 30.0),
    (-5.0, 1.0),
)
TIP_COOL_S = 5.0
TIP_PULL = (-60.0, 10.0)
# How far the filament is back after both, and the purge before a second try
TIP_BACK_MM = -TIP_PULL[0] - sum(mm for mm, _ in TIP_FORM)
TIP_PURGE_MM = 30.0


class Settings:
    """The first part fits the Creator 5 and the ACE 2, and stays as it is. The
    rest can be set in the config."""

    # The way of a filament on from the switch at the head's inlet, mm: to just
    # before the head's gears, and from there with the extruder to the nozzle
    gears_length = 600.0
    near_gears = 40.0  # blocked in the last part before the gears: it's there
    catch_length, catch_speed = 130.0, 25.0
    nozzle_length, nozzle_speed = 72.0, 6.0
    # The head has the filament if this share of what the extruder turned went
    # past the filament wheel at the inlet. Slack in the tube takes some of it
    grip_share = 0.5
    wheel_pulse = 3.0  # mm of filament for each count of that wheel, measured
    wheel_works_pulses = 20  # of about 200 on gears_length. Fewer: it's stuck

    # To the switch and back, mm. The switch ends these moves
    park_depth = 313.0  # from the slot's sensor to a parked tip
    pull_speed, switch_speed = 60.0, 40.0  # to the switch, and back past it
    search_length = 150.0  # so much further than expected a tip is looked for
    clear_length = 800.0  # from the nozzle back past the switch
    # A new spool. Its tag is read in one long pull, which the ACE may stop for
    # up to proof_wait seconds, to turn the spool back and forth at the tag. A
    # full spool needs more than one turn, 628 mm, to bring its tag by
    proof_wait = 120.0
    read_length = 750.0
    hold_length, hold_speed = 40.0, 20.0  # to hold a spool that has to wait
    reader_wait = 4.0  # until a reset reader works again, s

    past_gears = 50.0  # a freed tip may be so much further than the gears
    eject_length = 2000.0  # the most that the ACE does in one move

    temp_within = 4.0  # C, from 2 below to 2 above
    # A tip that the head held is tried once more, this much hotter
    tip_retry_hotter = 10.0
    # The tip is free if at most this much of the pull didn't come back, mm
    tip_held_margin = 12.0

    # A mounted head with this target will soon turn: PAUSE cools to 40, and
    # RESUME heats before it purges
    heated_from = 150.0
    # How long a printing lane may be without its follow, s. The ACE reports
    # once a second, so less would pause on a good restart
    follow_grace = 3.0
    connect_wait = 20.0  # for the ACE's USB port after a cold boot, s

    def __init__(self, config: ConfigWrapper) -> None:
        # Feeding and following, mm/s. The ACE turns at 9 to 80
        self.speed = config.getfloat("speed", 80.0, minval=9.0, maxval=80.0)
        # From the slot's sensor to the switch at the head's inlet, mm. 100 mm
        # off does no harm: the switch ends the way in, and the ways back stay
        # that far from the slot
        self.tube_length = config.getfloat(
            "tube_length",
            912.0,
            minval=self.park_depth + 100.0,
            maxval=self.eject_length - self.search_length,
        )
        self.read_length = min(self.read_length, self.tube_length - 100.0)

        # Unloading. A material counts by the longest name that it starts
        # with. All others form their tip 20 C below their load temperature
        self.tip_temps = {
            name.upper(): float(temp)
            for name, temp in config.getlists(
                "tip_temps",
                (
                    ("PLA", "210"),
                    ("PETG", "230"),
                    ("ABS", "240"),
                    ("ASA", "245"),
                ),
                seps=(":", ","),
                count=2,
            )
        }
        self.no_auto_unload = tuple(
            name.upper()
            for name in config.getlist("no_auto_unload", ("TPU", "TPE", "PEBA"))
        )
        # Drying, C and minutes. The unit itself takes 15 to 65 C, up to 24 h
        self.max_dryer_temperature = config.getint(
            "max_dryer_temperature", 65, minval=15, maxval=65
        )
        self.dryer_duration = config.getint(
            "dryer_duration", 120, minval=1, maxval=1440
        )

    def tip_temp(self, material: str | None, load_temp: float) -> float:
        material = (material or "").upper()
        names = [name for name in self.tip_temps if material.startswith(name)]
        if names:
            return self.tip_temps[max(names, key=len)]
        return load_temp - 20.0

    def unloads(self, material: str | None) -> bool:
        return not (material or "").upper().startswith(self.no_auto_unload)
