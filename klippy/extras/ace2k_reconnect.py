"""A unit that can be absent at the start, drop, and come back while Klipper runs.

Only a unit on an MCU that Klipper can run without (Kalico's ``is_non_critical: True``) has a
``Reconnect``. It turns the ``Link`` (ace2k_link.py) off and on, and tells the modules:

- The link drops (``_on_lost``). The unit is offline first, so nothing is sent from there on. Then
  every module drops what was under way (its ``link_lost``). A move that ran gets a last event of
  kind stopped_link, with ``link_lost`` True and no distance, so that whoever waits for it wakes.
- The link returns (``_bring_up``). The unit is proven first (its version, the link proof and its
  uid), and it is online only then. Then every module asks for its reports and its state again
  (its ``link_back``). No move and no follow is started again.

``ace2k:link`` is sent at each change, with a dict of ``unit`` (its name) and ``online``.

A unit that resets and is back within Kalico's silence limit of 4 to 5 s sends neither event, and it
has lost its configuration. Its ``starting`` message does not tell: Kalico's serial queue drops it
unless the sequence number of the host happens to fit. So the unit is asked every
``CONFIG_CHECK_S`` whether it is still configured, and one that is not counts as dropped.

The kernel can give the port of a returning unit another number. So with ``serial: /dev/ace2k`` in
the unit's ``[mcu]``, this module makes that link, to the port with the USB adapter of an ACE.

Kalico sends both of its events outside any try, so an exception from a handler here would shut
Klipper down. The handlers never raise, and the one of the return only arms a timer. That timer is
the only place that takes the unit up and checks it. The link can drop again at any moment of it:
the timer then stops where it is and starts over.
"""

from __future__ import annotations

import logging
from pathlib import Path
from typing import TYPE_CHECKING, Callable, cast

try:
    from .ace2k_link import LANES, OFFLINE, NoAnswerError, UnitOffline, ask
except ImportError:  # the host tests put klippy/extras on the path and import by bare name
    from ace2k_link import (  # type: ignore[import-not-found, no-redef]
        LANES,
        OFFLINE,
        NoAnswerError,
        UnitOffline,
        ask,
    )

if TYPE_CHECKING:
    from .ace2k import Ace2k
    from .ace2k_klipper_types import Config, OptionalMCU

# A unit that Kalico calls connected but that does not answer its proof is asked again this often.
PROVE_RETRY_S = 5.0
CONFIG_CHECK_S = 2.0
CONFIG_QUERY = "get_config"  # Klipper's own, in the format that Kalico asks it in
CONFIG_STATE = "config is_config=%c crc=%u is_shutdown=%c move_count=%hu"

PORT = Path("/dev/ace2k")
PORT_LOOK_S = 1.0
TTYS = Path("/sys/class/tty")
ADAPTER = "PRODUCT=1a86/55d3/"  # the one in the unit's cable, as its uevent file says it


class Reconnect:
    """Takes one unit off and up again as its link drops and returns."""

    def __init__(self, unit: Ace2k, mcu_config: Config) -> None:
        self.unit = unit
        self.link = unit.link
        self.printer = unit.printer
        self.reactor = unit.reactor
        self.timer: object | None = None  # runs _tend; there is none before klippy:ready
        self.announced = False  # the unit is known as connected: from the start, or by ace2k:link
        self.told: str | None = None  # why it was not taken up, as it was said last
        self.mcu: OptionalMCU = cast("OptionalMCU", unit.mcu)
        self.makes_port = mcu_config.get("serial", None) == str(PORT)
        self._point_port()  # Klipper opens it before the first timer runs
        self.link.config_failed = self._tell_config_failed
        for event, handler in (
            (self.mcu.get_non_critical_disconnect_event_name(), self._on_lost),
            (self.mcu.get_non_critical_reconnect_event_name(), self._wake),
            ("klippy:ready", self._on_ready),
        ):
            self.printer.register_event_handler(event, handler)

    def prove_at_start(self) -> None:
        """Prove the unit at the start of Klipper. An absent or silent one does not stop the start.

        The first is taken up when it appears, the second is asked again from klippy:ready on."""
        if self.link.absent:
            logging.info("%s %s; it is taken up when it appears", self.unit.head(), OFFLINE)
            return
        try:
            self.unit.prove_link()
        except (UnitOffline, self.printer.command_error) as e:
            self._tell_unanswered(e)
            return
        self.link.up()
        self.announced = True

    # --- the link drops ------------------------------------------------------------------------

    def _on_lost(self) -> None:
        """Kalico's disconnected event. Kalico tries the port again right after it."""
        self._point_port()
        self._wake()
        unit = self.unit
        line = self._lost_line()
        if not self.link.down():
            return  # it was not taken up
        for module in (unit, unit.feed, unit.rfid, unit.dryer, unit.dryer_mode):
            self._guarded(module.link_lost)
        if self.announced:
            self._announce(False, line)

    def _lost_line(self) -> str:
        """Return the console line of a drop, with the lanes that it cut off."""
        feed = self.unit.feed
        line = f"{self.unit.head()} the ACE is disconnected"
        running = [lane for lane in range(LANES) if feed.open_seq(lane) is not None]
        following = [lane for lane in running if feed.is_following(lane)]
        moving = [lane for lane in running if lane not in following]
        for what, lanes in (
            ("following until then", following),
            ("moving until then, how far is not known", moving),
        ):
            if lanes:
                line += f"; {what}: lane {', '.join(self.unit.lane_text(lane) for lane in lanes)}"
        return line

    # --- the link returns ----------------------------------------------------------------------

    def _on_ready(self) -> None:
        self.timer = self.reactor.register_timer(self._tend, self.reactor.NOW)

    def _point_port(self) -> float:
        """Point PORT at the one ACE adapter, or remove it. Return when to look again."""
        if not self.makes_port:
            return self.reactor.NEVER
        try:
            PORT.unlink(missing_ok=True)
            files = [f for f in TTYS.glob("ttyACM*/device/uevent") if ADAPTER in f.read_text()]
            if len(files) == 1:
                PORT.symlink_to(f"/dev/{files[0].parts[-3]}")
            elif files:
                text = "more than one ACE adapter, none is used; put a fixed port in serial:"
                self._tell_once(f"{self.unit.head()} {text}", logging.warning)
        except OSError as e:
            self._tell_once(f"{self.unit.head()} no {PORT}: {e}", logging.warning)
        return self.reactor.monotonic() + PORT_LOOK_S

    def _wake(self) -> None:
        """Kalico's reconnected event, and the end of a drop: run _tend now."""
        if self.timer is not None:
            self.reactor.update_timer(self.timer, self.reactor.NOW)

    def _tend(self, _eventtime: float) -> float:
        """Take the unit up, or check the one that is up. Return when to run again.

        This waits for the unit's answers. The link may drop and return meanwhile, and the reactor
        ignores a new time for a timer that runs. So a session that is over ends in NOW."""
        if self.link.absent:
            return self._point_port()
        session = self.link.session
        try:
            wake = self._check_config() if self.link.online else self._bring_up()
        except UnitOffline:
            return self.reactor.NOW
        return wake if session == self.link.session else self.reactor.NOW

    def _check_config(self) -> float:
        """Count a unit that has lost its configuration as dropped: it was reset."""
        query = self.mcu.lookup_query_command(CONFIG_QUERY, CONFIG_STATE)
        try:
            configured = ask(self.link, query, (), "configuration")["is_config"]
        except NoAnswerError:
            configured = True  # Kalico itself times a silent unit out
        if not configured:
            logging.warning("%s the unit was reset; it is set up again", self.unit.head())
            self.mcu.handle_non_critical_disconnect()
        return self.reactor.monotonic() + CONFIG_CHECK_S

    def _bring_up(self) -> float:
        """Prove the unit and take it up."""
        session = self.link.session
        try:
            problem = self._prove()
        except self.printer.command_error as e:
            self._tell_unanswered(e)
            return self.reactor.monotonic() + PROVE_RETRY_S
        if problem is not None:
            self._tell_once(problem, self.unit.say)
            return self.reactor.NEVER
        self.told = None
        self.link.up()
        for module in (self.unit, self.unit.feed, self.unit.rfid, self.unit.dryer):
            self._guarded(module.link_back)
            if session != self.link.session:
                raise UnitOffline()
        self._announce(True, f"{self.unit.head()} the ACE is connected")
        return self.reactor.monotonic() + CONFIG_CHECK_S

    def _prove(self) -> str | None:
        """Ask the unit for its proof and its uid. Return why it is not this section's unit.

        Raise the printer's command_error when it does not answer, or UnitOffline on a drop."""
        unit = self.unit
        try:
            unit.prove_link()
        except (UnitOffline, self.printer.command_error):
            raise
        except Exception:
            # A dictionary without the proof, for example: another device answers on this port.
            logging.exception("%s the unit was not taken up", unit.head())
            return f"{unit.head()} the ACE was not taken up; see klippy.log"
        if unit.uid_unread is not None and unit.expected_uid is not None:
            raise self.printer.command_error(unit.uid_unread)
        return unit.uid_problem()

    # --- what it says --------------------------------------------------------------------------

    def _announce(self, online: bool, line: str) -> None:
        self.announced = online
        self._guarded(lambda: self.unit.say(line))
        event = {"unit": self.unit.name, "online": online}
        self._guarded(lambda: self.printer.send_event("ace2k:link", event))

    def _tell_unanswered(self, why: Exception) -> None:
        self._tell_once(
            f"{self.unit.head()} the unit did not answer its proof: {why}", logging.warning
        )

    def _tell_config_failed(self, why: Exception) -> None:
        self._tell_once(f"{self.unit.head()} the ACE was not taken up: {why}", self.unit.say)

    def _tell_once(self, text: str, tell: Callable[[str], object]) -> None:
        """Say why the unit is not taken up, unless that was the last thing said about it."""
        if text != self.told:
            self.told = text
            self._guarded(lambda: tell(text))

    def _guarded(self, step: Callable[[], object]) -> None:
        """Run one step. Its exception is logged, and never reaches Klipper."""
        try:
            step()
        except UnitOffline:
            pass  # the link dropped meanwhile, and that drop deals with it
        except Exception:
            logging.exception("%s a step of a link change failed", self.unit.head())
