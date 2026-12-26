# The printer's head while an AFC_ACE2K unit loads or unloads it.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

from contextlib import contextmanager
from typing import TYPE_CHECKING, Iterator

from extras.AFC import _material_temp
from extras.AFC_ACE2K_moves import MoveFailed
from extras.AFC_ACE2K_settings import TIP_COOL_S, TIP_FORM, Settings

if TYPE_CHECKING:
    from extras.AFC import afc
    from extras.AFC_lane import AFCLane
    from extras.AFC_utils import AFCGcmd

FAN = "fanM106"  # the part fan's [fan_generic]


class Head:
    """The mounted head, for one command: extruder, heater, wheel and part fan."""

    def __init__(
        self, afc: afc, lane: AFCLane, settings: Settings, gcmd: AFCGcmd
    ) -> None:
        self.afc = afc
        self.lane = lane
        self.gcmd = gcmd
        self.heater = lane.extruder_obj.toolhead_extruder.get_heater()
        # The filament wheel at its inlet, if it has one
        name = lane.extruder_obj.th_extruder_name
        wheels = afc.printer.lookup_objects("filament_motion_sensor")
        self.wheel = next(
            (w for _, w in wheels if w.extruder_name == name), None
        )
        # What a spool says can be too cold to push it in: at least the
        # temperature of its material
        usual = _material_temp(
            lane.material or "", tuple(afc.default_material_temps or ())
        )
        self.load_temp = max(afc.lane_load_temp(lane), usual or 0.0)
        self.tip_temp = settings.tip_temp(lane.material, self.load_temp)
        self.hot_from = self.load_temp - afc.temp_wait_tolerance
        # What a print has set stays, unless it is too cold for a load
        self.before = target = self.heater.target_temp
        self.temp = target if target >= self.hot_from else self.load_temp

    def to_bucket(self) -> None:
        """Bring the head over the purge bucket: every use of it can ooze."""
        mounted = self.afc.function.get_current_extruder_obj()
        if mounted is not self.lane.extruder_obj:
            raise MoveFailed(self.lane, "its head isn't picked up")
        self.afc.run_script("C5_MOVE_TO_PURGE_BUCKET", gcmd=self.gcmd)

    def extrude(self, mm: float, speed: float) -> None:
        self.afc.move_e_pos(mm, speed, "ACE2K", wait_tool=True)

    def warm_up(self) -> None:
        """Heat the head unless it is hot enough, and will not get too cold
        on the way. In a print AFC leaves that to the file, and Kalico turns a
        cold extruder on this printer."""
        now = self.afc.reactor.monotonic()
        if min(self.heater.get_temp(now)) < self.hot_from:  # or its target
            self.heat(self.temp)

    def heat(self, temp: float) -> None:
        """Set the temperature and wait for it, also when it has to fall."""
        self.set_heater(temp)
        self.afc._wait_for_temp_within_tolerance(
            self.heater, temp, Settings.temp_within
        )

    def restore_print_temp(self) -> None:
        """Give the print its own temperature back, if the load raised it."""
        if self.before > 0.0 and self.afc.function.in_print():
            self.set_heater(self.before)

    def off(self) -> None:
        self.set_heater(0.0)

    def set_heater(self, temp: float) -> None:
        heaters = self.afc.printer.lookup_object("heaters")
        heaters.set_temperature(self.heater, temp)

    @contextmanager
    def wheel_quiet(self) -> Iterator[None]:
        """Keep the wheel's clog alarm off while the driver moves filament. Its
        pause would come after the load, however that went."""
        wheel = self.wheel
        on = wheel is not None and wheel.runout_helper.sensor_enabled
        if on:
            wheel.runout_helper.sensor_enabled = False
        try:
            yield
        finally:
            if on:
                wheel.reset()  # or it alarms at once for these moves
                wheel.runout_helper.sensor_enabled = True

    @contextmanager
    def tip_formed(self) -> Iterator[None]:
        """Form the tip and let it set, and wipe the nozzle meanwhile. The fan
        blows until the block ends."""
        for mm, speed in TIP_FORM:
            self.extrude(mm, speed)
        self.off()
        fan = self.afc.printer.lookup_object(f"fan_generic {FAN}")
        reactor = self.afc.reactor
        before = fan.get_status(reactor.monotonic())["speed"]
        try:
            self._set_fan(1.0)
            set_at = reactor.monotonic() + TIP_COOL_S
            if not self.afc.function.in_print():
                # The wipe puts the fan back to what it finds: to full speed,
                # if the command above has run
                self.afc.toolhead.wait_moves()
                self.afc.run_script("C5_PURGE_WIPE_NOW", gcmd=self.gcmd)
                # It only queues its moves, and the ACE doesn't wait for them
                self.afc.toolhead.wait_moves()
            reactor.pause(set_at)
            yield
        finally:
            self._set_fan(before)

    def _set_fan(self, speed: float) -> None:
        self.afc.run_script(
            f"SET_FAN_SPEED FAN={FAN} SPEED={speed:.3f}", gcmd=self.gcmd
        )
