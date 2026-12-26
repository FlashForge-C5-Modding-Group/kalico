# AFC unit for an Anycubic ACE 2 Pro that runs the ace2k firmware.
#
# ace2k (see ace2k.py) owns everything about the ACE itself: slots, motors,
# errors, dryer, link. AFC owns the lanes. This unit connects the two, and
# keeps as little as possible of its own. Once a second it compares what is
# with what should be, so nothing depends on seeing every single event.
#
# This file may be distributed under the terms of the GNU GPLv3 license.
from __future__ import annotations

import traceback
from contextlib import contextmanager
from typing import TYPE_CHECKING, Any, Callable, Iterator

from extras.ace2k_link import OFFLINE
from extras.AFC import State
from extras.AFC_ACE2K_calibrate import Calibration
from extras.AFC_ACE2K_dryer import DryerRow
from extras.AFC_ACE2K_follow import FollowCheck
from extras.AFC_ACE2K_head import Head
from extras.AFC_ACE2K_insert import Inserts
from extras.AFC_ACE2K_moves import (
    BY_HAND,
    MoveFailed,
    Moves,
    at_switch,
    slot_of,
)
from extras.AFC_ACE2K_settings import Settings
from extras.AFC_lane import AFCLaneState
from extras.AFC_unit import afcUnit

from klippy.gcode import CommandError

if TYPE_CHECKING:
    from extras.AFC_extruder import AFCExtruder
    from extras.AFC_lane import AFCLane
    from extras.AFC_utils import AFCGcmd

    from klippy.configfile import ConfigWrapper
    from klippy.gcode import GCodeCommand

SLOTS = 4
CHECK_S = 1.0
FIRST_CONTACT_S = 5.0
COLD_BOOT_S = 120.0  # USB may still be coming up this long after power on

# The ACE's gear holds the end of a spool until a follow has fed it out
END_HELD = (
    "the spool ran out, and the ACE may still hold the end of its filament. "
    "Unload this head and load another spool"
)
SPOOL_BEHIND = (
    "there is a new spool in the slot, behind the rest of the old filament. "
    "Take the new spool out, then unload this head. If it doesn't come out, "
    f"{BY_HAND}. Then eject the lane and put the spool in again"
)
NEXT_SPOOL = (
    "there is a new spool in the slot, but the head still has the old "
    "filament. The new one is pulled in when the old one is out"
)
LEFT_OVER = (
    "its head is unloaded. The rest of the old filament is loose in the tube: "
    "pull it out by hand before you load another spool"
)


class afcACE2K(afcUnit):
    def __init__(self, config: ConfigWrapper) -> None:
        super().__init__(config)
        self.type = "ACE2K"  # Fluidd finds the lanes by "AFC_" + type
        self.stepperless_drive = True
        self.loads_from_slot = True
        self.absent = False  # no ACE at the start: the heads work alone
        self.inactive_lanes: list[AFCLane] = []
        self.logo = f"<span class=success--text>{self.name} ready</span>\n"
        self.logo_error = (
            f"<span class=error--text>{self.name} not ready</span>\n"
        )

        self.settings = Settings(config)
        self.ace = self._load_ace2k(config)
        self.moves = Moves(self.reactor, self.ace, self.settings)
        self.inserts = Inserts(self)
        self.calibration = Calibration(self)
        self.dryer_row = DryerRow(self, config)
        # Lanes whose slot was empty since they were loaded. The filament in
        # the head is not, or may not be, the filament in the slot. With AFC's
        # loaded_to_hub this says where the filament of a loaded lane is:
        #   loaded_to_hub  old_piece
        #   yes            no         it runs from the slot to the head
        #   yes            yes        the spool ran out, the ACE may hold the end
        #   no             yes        the ACE let go, the head prints the rest
        #   no             no         SET_LANE_LOADED, until the next check
        self.old_piece: set[str] = set()
        self.follow_check = FollowCheck(self)
        self._check_timer = None
        self._faults: set[tuple] = set()  # the jobs that fail now
        self.gcode.register_command(
            "ACE_READ_TAG",
            self.cmd_ACE_READ_TAG,
            desc=self.cmd_ACE_READ_TAG_help,
        )

    def _load_ace2k(self, config: ConfigWrapper) -> Any:
        if not config.has_section("ace2k"):
            raise config.error(
                f"[{config.get_name()}] needs an [ace2k] section"
            )
        ace = self.printer.load_object(config, "ace2k")
        for option in ("auto_load", "follow_default"):
            if getattr(ace.feed, option):
                raise config.error(
                    f"[ace2k] needs {option}: False, because "
                    f"[{config.get_name()}] starts every move itself"
                )
        return ace

    # Start

    def handle_connect(self) -> None:
        heaters = self.printer.lookup_object("heaters")
        heaters.available_sensors.append(self.dryer_row.object_name)
        self._wait_for_usb()
        if self.ace.link.absent:
            self._go_absent()
            return
        super().handle_connect()
        self._check_lanes()
        for lane in self.lanes.values():
            # The ACE feeds along with the planned moves of this extruder
            self.ace.feed.set_lane_extruder(
                slot_of(lane), lane.extruder_obj.th_extruder_name
            )

    def _wait_for_usb(self) -> None:
        """Give the ACE time to show up, only right after power on.

        Kalico looked for its port before this, and tries again by itself."""
        now = self.reactor.monotonic()  # seconds since power on
        if now < COLD_BOOT_S:
            deadline = now + self.settings.connect_wait
            while self.ace.link.absent and now < deadline:
                now = self.reactor.pause(now + 0.5)

    def _go_absent(self) -> None:
        """Keep this unit and its lanes out of AFC until the next start."""
        self.absent = True
        self.afc.absent_units[self.name] = self
        self.printer.send_event(f"AFC_unit_{self.name}:connect", self)
        for lane in self.inactive_lanes:
            hub = self.afc.hubs.get(lane.hub)
            if hub is not None and not hub.lanes:  # AFC would show it empty
                del self.afc.hubs[hub.name]
                self.printer.objects.pop(f"AFC_hub {hub.name}", None)
        self.logger.info(
            f"{self.name}: {OFFLINE}, so the heads work without it. "
            "To use it, switch it on and restart Klipper."
        )

    def _check_lanes(self) -> None:
        slots: dict[int, AFCLane] = {}
        heads: dict[str, AFCLane] = {}
        for lane in self.lanes.values():
            section = f"[{lane.fullname}]"
            if not 1 <= lane.index <= SLOTS:
                raise self.printer.config_error(
                    f"{section} needs its slot, 1 to {SLOTS}, for example "
                    f"unit: {self.name}:1"
                )
            head = lane.extruder_obj
            other = slots.setdefault(lane.index, lane)
            if other is not lane:
                raise self.printer.config_error(
                    f"{section} and [{other.fullname}] have the same slot"
                )
            other = heads.setdefault(head.name, lane)
            if other is not lane:
                raise self.printer.config_error(
                    f"{section} and [{other.fullname}] feed the same head. "
                    f"[AFC_{self.type}] needs a head for each lane, it does "
                    "not support multiplexing."
                )
            if not head.has_toolhead_sensor:
                raise self.printer.config_error(
                    f"[{head.fullname}] needs pin_tool_start: the ACE feeds "
                    "until that switch sees the filament"
                )

    def handle_ready(self) -> None:
        super().handle_ready()
        self._check_timer = self.reactor.register_timer(
            self._check, self.reactor.monotonic() + CHECK_S
        )
        self.printer.register_event_handler("ace2k:link", self._handle_link)
        self.printer.register_event_handler(
            "ace2k:feed_event", self._handle_feed_event
        )

    def system_Test(
        self,
        cur_lane: AFCLane,
        delay: float,
        assignTcmd: bool,
        enable_movement: bool,
        gcmd: AFCGcmd,
    ) -> bool:
        """Bring a lane up after a restart, from what AFC saved and what the
        ACE and the head's switch say now."""
        self._settle_head(cur_lane)
        filled = self._first_contact(cur_lane)
        self._tell_slot(cur_lane, filled, gcmd=gcmd)
        self._set_load_state(cur_lane)
        if cur_lane.tool_loaded:
            if self.afc.current == cur_lane.name:
                cur_lane.status = AFCLaneState.TOOLED
                self.lane_tool_loaded(cur_lane, gcmd=gcmd)
                self.afc.spool.set_active_spool(cur_lane.spool_id)
                cur_lane.enable_buffer()
            else:
                cur_lane.status = AFCLaneState.LOADED
                self.lane_tool_loaded_idle(cur_lane, gcmd=gcmd)
        if assignTcmd:
            self.afc.function.TcmdAssign(cur_lane)
        cur_lane.send_lane_data()
        cur_lane.set_afc_prep_done()
        self.logger.info(
            f"{cur_lane.name} tool cmd: {cur_lane.map_to_string():3} "
            + self._prep_text(cur_lane, filled, gcmd)
        )
        return filled is not None

    def _prep_text(
        self, lane: AFCLane, filled: bool | None, gcmd: AFCGcmd
    ) -> str:
        text = {
            None: f"<span class=error--text>{OFFLINE}</span>",
            True: "<span class=success--text>LOADED</span>",
            False: "<span class=success--text>EMPTY</span>",
        }[filled]
        if filled:
            text += self.calibration.reminder(lane)
        head = lane.extruder_obj
        if lane.tool_loaded:
            text += head.prep_on_shuttle_check(lane, gcmd=gcmd)
            if lane.name in self.old_piece and lane.loaded_to_hub:
                text += (
                    "<span class=warning--text> A print with this lane will "
                    f"pause: {self.old_end_problem(lane)}</span>"
                )
        elif (
            at_switch(lane) and not head.lane_loaded and not lane.loaded_to_hub
        ):
            text += (
                f"<span class=warning--text> {head.name}'s switch sees "
                "filament, but no lane is loaded</span>"
            )
        return text

    def old_end_problem(self, lane: AFCLane) -> str:
        """What to do about the end of a spool that the ACE may hold."""
        return SPOOL_BEHIND if self.moves.slot(lane)["insert"] else END_HELD

    def _first_contact(self, lane: AFCLane) -> bool | None:
        """Whether the slot holds filament, None if the ACE doesn't say.

        Waits for its first report, once for all lanes."""
        if lane is next(iter(self.lanes.values())):
            deadline = self.reactor.monotonic() + FIRST_CONTACT_S
            while (
                self.moves.slot(lane)["insert"] is None
                and self.reactor.monotonic() < deadline
            ):
                self.reactor.pause(self.reactor.monotonic() + 0.1)
        return self.moves.slot(lane)["insert"]

    def _settle_head(self, lane: AFCLane) -> None:
        """AFC saves "in the head" for the lane and for the extruder. If they
        differ, the head's switch decides. The extruder's can also be a name
        from before the ACE was set up."""
        head = lane.extruder_obj
        if head.lane_loaded != lane.name:
            lane.tool_loaded = lane.tool_loaded and head.tool_start_state
            head.lane_loaded = lane.name if lane.tool_loaded else None

    # What AFC asks for

    def get_status(self, eventtime: float | None = None) -> dict[str, Any]:
        status = super().get_status(eventtime)
        status["ace_connected"] = self.ace.link.online and not self.absent
        return status | self.dryer_row.read()

    def stop_feed_assist(self, lane: AFCLane) -> None:
        """AFC takes the lane out of the head by hand, only in its books."""
        with self.moves.hold(lane):
            self.moves.stop(lane)
        self._forget_old_piece(lane)

    def _forget_old_piece(self, lane: AFCLane) -> None:
        """The head is free of it. With all of it out of the ACE, what AFC
        knows is of a spool that is gone, and not of one in the slot now."""
        if lane.name in self.old_piece:
            self.old_piece.discard(lane.name)
            if not lane.loaded_to_hub and not lane.remember_spool:
                self.afc.spool.clear_values(lane)

    def unit_load_lane(
        self,
        cur_lane: AFCLane,
        cur_extruder: AFCExtruder,
        load_to_gears: bool = False,
        *,
        gcmd: AFCGcmd,
    ) -> bool:
        """Load a lane into its head, which AFC has picked up."""
        head = Head(self.afc, cur_lane, self.settings, gcmd)

        def load() -> None:
            self._check_not_pulled_in(cur_lane)
            with self.moves.hold(cur_lane):
                self._check_load(cur_lane)
                head.to_bucket()
                # From now on, filament at the head's switch is this lane's
                cur_lane.loaded_to_hub = True
                self.afc.save_vars()
                try:
                    self.moves.load(head, load_to_gears)
                except CommandError:
                    self.moves.stop(cur_lane)  # only a loaded lane follows
                    raise
                head.restore_print_temp()

        return self._run_job(head, load)

    def _check_not_pulled_in(self, lane: AFCLane) -> None:
        if lane.name in self.inserts.running:
            raise MoveFailed(
                lane,
                "its new spool is still being pulled in. Try again in a moment",
            )

    def _check_load(self, lane: AFCLane) -> None:
        if not self.ace.link.online:
            raise MoveFailed(lane, f"{OFFLINE}. Connect it, then load again")
        if self.moves.slot(lane)["insert"] is False:
            raise MoveFailed(lane, "its slot is empty. Put a spool in")
        if at_switch(lane) and not lane.loaded_to_hub:
            raise MoveFailed(
                lane,
                "its head still has filament that isn't from this spool. Take "
                "it out by hand, then load again",
            )

    def unit_unload_lane(
        self, cur_lane: AFCLane, cur_extruder: AFCExtruder, *, gcmd: AFCGcmd
    ) -> bool:
        """Unload a lane from its head, back to its place in the ACE."""
        head = Head(self.afc, cur_lane, self.settings, gcmd)

        def unload() -> None:
            with self.moves.hold(cur_lane):
                self._check_unload(cur_lane)
                head.to_bucket()
                in_ace = self.moves.pull_tip_out(head)
                cur_lane.set_tool_unloaded(normal_toolchange=True, gcmd=gcmd)
                self.afc.save_vars()
                if not in_ace:
                    self.logger.warning(f"{cur_lane.name}: {LEFT_OVER}.")
                    return
                self.moves.rewind(cur_lane)
                if cur_lane.name in self.old_piece:
                    self.moves.eject(cur_lane)  # the end of a spool

        if not self._run_job(head, unload):
            return False
        self._report_lane(cur_lane, gcmd)
        if self.afc.post_unload_macro is not None:
            self.afc.run_script(self.afc.post_unload_macro, gcmd=gcmd)
        return True

    def _check_unload(self, lane: AFCLane) -> None:
        if not self.settings.unloads(lane.material):
            raise MoveFailed(
                lane,
                f"{lane.material} is too soft for an automatic unload. So "
                f"{BY_HAND}",
            )
        if lane.loaded_to_hub and not self.ace.link.online:
            raise MoveFailed(lane, f"{OFFLINE}. Connect it, then unload again")
        if (
            lane.name in self.old_piece
            and lane.loaded_to_hub
            and self.moves.slot(lane)["insert"]
        ):
            # The ACE would wind the new spool back, not the old filament
            raise MoveFailed(lane, SPOOL_BEHIND)

    def _run_job(self, head: Head, job: Callable[[], None]) -> bool:
        """Run a load or an unload. A failure is shown, pauses a print, and
        leaves the head cold."""
        try:
            with head.wheel_quiet():
                job()
            return True
        except CommandError as e:
            lane, gcmd = head.lane, head.gcmd
            text = str(e) if isinstance(e, MoveFailed) else f"{lane.name}: {e}"
            self._report_lane(lane, gcmd)  # before a PAUSE that may fail
            in_print = self.function.in_print()
            if in_print:
                # RESUME heats to what PAUSE finds here: the print's own, if
                # the file had heated the head
                heated = head.before >= self.settings.heated_from
                head.set_heater(head.before if heated else head.temp)
            try:
                self.afc.error.AFC_error(f"{text}.", pause=in_print, gcmd=gcmd)
            finally:
                head.off()
            return False

    def _report_lane(self, lane: AFCLane, gcmd: AFCGcmd) -> None:
        """Tell AFC at once what the lane is after a load or an unload."""
        if lane.tool_loaded:
            # Not "Error": AFC ignores a runout of such a lane
            lane.status = AFCLaneState.TOOLED
        else:
            filled = self.moves.slot(lane)["insert"]
            self._tell_slot(lane, filled, gcmd=gcmd)
        self.afc.save_vars()

    def finish_unload(self, lane: AFCLane) -> None:
        """After every unload of AFC, also one by the user's own macro."""
        if not lane.tool_loaded:
            self.stop_feed_assist(lane)

    def eject_lane(self, lane: AFCLane, gcmd: AFCGcmd) -> None:
        if self.moves.reader_busy(lane):
            self.logger.info(
                f"{lane.name}: ejected as soon as the ACE has pulled in the "
                "new spool."
            )
        with self._put_back_on_error(lane), self.moves.hold(lane):
            self.moves.eject(lane)

    def lane_move(
        self, lane: AFCLane, distance: float, speed_mode: Any
    ) -> None:
        with self._put_back_on_error(lane), self.moves.hold(lane):
            if lane.tool_loaded:
                raise MoveFailed(lane, "it is loaded in its head. Unload it")
            self.moves.by_hand(lane, distance)

    def move_to_hub(self, lane: AFCLane, *args: Any, **kwargs: Any) -> None:
        with self._put_back_on_error(lane):
            raise MoveFailed(
                lane,
                "HUB_LOAD isn't needed. TOOL_LOAD brings the filament to its "
                "head",
            )

    @contextmanager
    def _put_back_on_error(self, lane: AFCLane) -> Iterator[None]:
        """Run a command that AFC takes for done unless an error leaves it.
        AFC has set its states before, and doesn't put them back then."""
        try:
            yield
        except CommandError:
            self.afc.current_state = State.IDLE
            if not lane.tool_loaded and lane.prep_state:
                lane.status = AFCLaneState.LOADED
            raise

    def get_lane_reset_command(self, lane: AFCLane, dis: float) -> None:
        """AFC_LANE_RESET isn't needed: a load finds the tip by itself."""
        return None

    cmd_ACE_READ_TAG_help = (
        "Read the tag of a spool again. LANE: its slot, 1 to 4, or its lane's "
        "name. It winds back and forward for that"
    )

    def find_lane(self, which: str, gcmd: GCodeCommand) -> AFCLane:
        """``which``: the number of its slot, or its name."""
        names = {x.name.lower(): x for x in self.lanes.values()}
        names |= {str(x.index): x for x in self.lanes.values()}
        lane = names.get(which.lower())
        if lane is None or not self.ace.link.online:
            raise gcmd.error(f"{self.name}: {OFFLINE}, or has no lane {which}")
        return lane

    def cmd_ACE_READ_TAG(self, gcmd: GCodeCommand) -> None:
        lane = self.find_lane(gcmd.get("LANE"), gcmd)
        self._check_not_pulled_in(lane)
        for refused, why in (
            (self.function.is_printing(), "not during a print"),
            (lane.tool_loaded, "it is loaded in its head. Unload it first"),
            (not lane.prep_state, "its slot is empty"),
            (not lane.loaded_to_hub, NEXT_SPOOL),
        ):
            if refused:
                raise MoveFailed(lane, why)
        self.inserts.read_again(lane, gcmd)

    # The check

    def _handle_link(self, event: dict[str, Any]) -> None:
        if event["unit"] != self.ace.name:
            return
        if not event["online"]:
            self.dryer_row.link_lost()
        elif self.absent:
            self.logger.info(
                f"{self.name}: the ACE is connected now. Restart Klipper to "
                "use its lanes."
            )
        self._check_now()

    def _handle_feed_event(self, lane_index: int, event: dict) -> None:
        if event["unit"] != self.ace.name:
            return
        if event["kind"] == "tail_out":
            for lane in self.lanes.values():
                if slot_of(lane) == lane_index:
                    self.guarded(self._take_tail_out, lane)
        self._check_now()

    def _take_tail_out(self, lane: AFCLane) -> None:
        """The ACE has let go of the end of an empty spool, and the head pulls
        the rest by itself.

        With filament in the slot, the event only says that the follow has
        turned for 2 m since the slot read empty. The ACE may still hold it."""
        if self.moves.slot(lane)["insert"] is False:
            lane.loaded_to_hub = False
            self.afc.save_vars()

    def _check_now(self) -> None:
        self.reactor.update_timer(self._check_timer, self.reactor.NOW)

    def _check(self, eventtime: float) -> float:
        if self.printer.is_shutdown():
            return self.reactor.NEVER
        self.guarded(self.dryer_row.read)  # it must know before a link drops
        if self.afc.prep_done:
            for lane in self.lanes.values():
                self.guarded(self._check_slot, lane)
                if not self.guarded(self.follow_check.check, lane):
                    self.guarded(
                        self.follow_check.pause,
                        lane,
                        "an unexpected error, see AFC.log",
                        "Look whether the filament moves",
                    )
        return self.reactor.monotonic() + CHECK_S

    def guarded(self, job: Callable[..., Any], *args: Any) -> bool:
        """Run a background job. An exception would stop Klipper, so it is
        logged and shown instead: once, until the job has worked again, or
        a lasting fault would fill the log. Returns whether it worked."""
        key = (job, args)
        try:
            job(*args)
        except Exception as e:
            if key not in self._faults:
                self._faults.add(key)
                self.logger.error(
                    f"{self.name}: unexpected error: {e!r}. See AFC.log",
                    traceback=traceback.format_exc(),
                )
            return False
        self._faults.discard(key)
        return True

    def _check_slot(self, lane: AFCLane) -> None:
        """Take over a spool put in or taken out, and SET_LANE_LOADED."""
        if self.moves.busy(lane):
            return
        if not lane.tool_loaded:
            self._forget_old_piece(lane)
        elif not lane.loaded_to_hub and lane.name not in self.old_piece:
            # SET_LANE_LOADED: the user has fed it from the slot by hand
            lane.loaded_to_hub = True
            self.afc.save_vars()
        filled = self.moves.slot(lane)["insert"]
        if filled is None:
            return
        if filled != lane.prep_state:
            self.moves.gaps.pop(lane.name, None)
            self._tell_slot(lane, filled, gcmd="callback")
            if filled:
                self._warn_old_filament(lane)
            lane.send_lane_data()
            self.afc.save_vars()
        self._set_load_state(lane)
        in_the_way = lane.tool_loaded or at_switch(lane)
        if filled and not lane.loaded_to_hub and not in_the_way:
            self.inserts.start(lane)
        else:
            self.inserts.check_tag(lane)

    def _warn_old_filament(self, lane: AFCLane) -> None:
        """A new spool can't go in while the old filament is in the way."""
        if lane.loaded_to_hub and lane.name in self.old_piece:
            self.logger.warning(f"{lane.name}: {SPOOL_BEHIND}.")
        elif at_switch(lane):
            self.logger.info(f"{lane.name}: {NEXT_SPOOL}.")

    def _tell_slot(
        self, lane: AFCLane, filled: bool | None, gcmd: AFCGcmd
    ) -> None:
        """Tell AFC what the slot holds. None, no answer, is not "empty"."""
        lane.prep_state = lane.loaded_to_hub if filled is None else filled
        if lane.tool_loaded:
            # It keeps its data: it prints on what is left in the tube
            if filled is False or not lane.loaded_to_hub:
                self.old_piece.add(lane.name)
            if filled is False:
                self.logger.info(
                    f"{lane.name}: the slot is empty. Its filament is still "
                    "in the head."
                )
        elif lane.prep_state:
            lane.status = AFCLaneState.LOADED
            self.lane_loaded(lane, gcmd=gcmd)
        elif filled is False:
            lane.set_unloaded(gcmd=gcmd)

    def _set_load_state(self, lane: AFCLane) -> None:
        """Tell AFC whether filament runs from the slot into the head. If it
        does and the head's switch clears, that's a jam, else a runout."""
        lane.load_callback(
            self.reactor.monotonic(),
            lane.prep_state
            and lane.loaded_to_hub
            and lane.tool_loaded
            and lane.name not in self.old_piece,
        )


def load_config_prefix(config: ConfigWrapper) -> afcACE2K:
    return afcACE2K(config)
