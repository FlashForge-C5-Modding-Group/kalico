"""The helpers that every ace2k host module shares.

They are the constants of the link to the unit (lane count and report periods) and the query
function that holds the unit's one mutex. They also include the dictionary probes that refuse a
firmware from another commit, and the refusal that a start can end in.

``Link`` says whether the unit is connected, and every command to the unit goes through it. On an
MCU that Klipper cannot run without, the unit is always connected and the link changes nothing.
On a Kalico MCU with ``is_non_critical: True`` the unit can be absent at the start, drop and come
back (see ``ace2k_reconnect.py``).

This module imports no other ace2k module, so every other module can import it. ``ace2k.py``
re-exports its names.
"""

from __future__ import annotations

import logging
from collections.abc import Sequence
from typing import TYPE_CHECKING, Callable, TypedDict

import msgproto  # klippy's own: the message parser's error class

if TYPE_CHECKING:
    from .ace2k_klipper_types import (
        MCU,
        Command,
        GCodeCommand,
        Mutex,
        Params,
        Printer,
        QueryCommand,
    )


class EnvState(TypedDict):
    """The last environment report of the unit (``ace2k.Ace2k.env``), as its listeners get it.

    Temperatures are in degrees C, the chamber humidity is in %, and VDDA is in volts. A value is
    None before the first report. The humidity is also None while the chamber reading is invalid.
    ``valid`` holds the names of the valid readings, and ``valid_mask`` the same as bits.
    Other code reads the keys by name, which vulture cannot see, so some keys carry a noqa."""

    ptc_left: float | None  # noqa: V107
    ptc_right: float | None  # noqa: V107
    chamber: float | None  # noqa: V107
    humidity: float | None
    vdda: float | None  # noqa: V107
    valid: list[str]
    valid_mask: int  # noqa: V107


LANES = 4
SENSORS_REPORT_S = 1.0  # the switches' safety net; the unit's sensor events carry the changes
SENSORS_REPORT_FAST_S = 0.1  # no stop on the plunger: the host makes its taut stops from reports
SLOW_REPORT_S = 5.0  # reports that no move waits on
ENV_REPORT_S = SLOW_REPORT_S
LANE_REPORT_S = 1.0
MAINS_REPORT_S = SLOW_REPORT_S
LANE_ALL = 255  # the lane index that means "every lane" in ace2k_lane_counters_reset
PAIR = 2  # a message says "both" for two lanes, and "all" for more
FORMAT_MISMATCH = "format mismatch"  # in the parser's text when a name has another format
FORMAT_HINT = (
    "the unit's firmware and this module are from different commits; update one to match the other"
)


NO_FEED = "firmware built without CONFIG_ACE2K_FEED"  # callers add a prefix
NO_LANE = "ace2k: no lane %s"  # the message that check_lane formats


def constant_or_none(mcu: MCU, name: str) -> float | None:
    """Return the firmware constant ``name``, or None when the image does not declare it.

    Klipper raises msgproto.error for a missing constant, and the test fake raises KeyError.
    Any other error is a real fault and is not hidden."""
    try:
        return mcu.get_constant_float(name)
    except (msgproto.error, KeyError):
        return None


def constants_or_none(mcu: MCU, names: Sequence[str]) -> dict[str, float] | None:
    """Return every constant in ``names``, or None when the image lacks any of them.

    The result is all of them or none, never a mix."""
    found: dict[str, float] = {}
    for name in names:
        value = constant_or_none(mcu, name)
        if value is None:
            return None
        found[name] = value
    return found


def bounded_constants(
    mcu: MCU, settings: Sequence[tuple[str, float]]
) -> dict[str, tuple[float, float, float]] | None:
    """Return, for each (name, scale) in ``settings``, the constant with its _MIN and _MAX.

    Each value is divided by the scale. The result is None when the image lacks any of the
    constants."""
    found = constants_or_none(
        mcu, [name + suffix for name, _scale in settings for suffix in ("", "_MIN", "_MAX")]
    )
    if found is None:
        return None
    return {
        name: (found[name] / scale, found[name + "_MIN"] / scale, found[name + "_MAX"] / scale)
        for name, scale in settings
    }


def check_lane(index: int, message: str) -> None:
    """Raise ValueError(message % (index,)) unless 0 <= index < LANES.

    A bool is not a lane. The index is passed in a tuple, so a tuple or another value that is not
    a number still gives the ValueError with its message."""
    if not whole(index) or not 0 <= index < LANES:
        raise ValueError(message % (index,))


class FeedRefused(Exception):  # noqa: N818 — the interface's name (API_VERSION 1)
    """The unit refused a start.

    ``reason`` is a name from REFUSAL_NAMES (busy, in_error, no_filament, no_link, bounds,
    other_lane). It can also be not_active, which the host raises itself, without sending
    anything, for a follow on a lane that is not the active lane of a shared extruder.
    A refused set_speed has ``mode`` "speed" and ``reason`` no_move, in_error, following or
    bounds. The host raises following itself, without sending anything, for an older image that
    would take the speed."""

    def __init__(self, lane: int, mode: str, reason: str) -> None:
        super().__init__(f"ace2k: lane {lane + 1} {mode} refused: {reason}")
        self.lane = lane
        self.mode = mode
        self.reason = reason


def whole(value: object) -> bool:
    """Return True if ``value`` is a whole number and not a bool.

    Host calls use it for lanes, and dryer calls use it for degrees and minutes."""
    return isinstance(value, int) and not isinstance(value, bool)


class NoAnswerError(RuntimeError):
    """A query that the unit did not answer within the retries of the transport."""


OFFLINE = "the ACE is not connected"


class UnitOffline(NoAnswerError):  # noqa: N818 — it names the state of the unit
    """The unit is not connected, or dropped before it answered. Nothing more is sent."""

    def __init__(self) -> None:
        super().__init__(f"ace2k: {OFFLINE}")


class Link:
    """Whether one unit is connected, and the one way to talk to it.

    ``optional`` is True for an MCU that Klipper can run without (Kalico's is_non_critical). For
    any other MCU ``online`` is always True, and nothing here changes what is sent or raised.

    An optional unit is online once it is proven (``up``), and not before: Kalico says that it is
    connected as soon as its port exists, before anyone knows which unit answers there.

    ``session`` grows at every loss of the link. Work that waited across one belongs to an older
    session, and ends there."""

    def __init__(self, printer: Printer, mcu: MCU) -> None:
        self.optional = bool(getattr(mcu, "is_non_critical", False))
        self.session = 0
        self._online = not self.optional
        self._mcu = mcu
        self._reactor = printer.get_reactor()
        # Every query to the unit, of any module, holds this while it is in flight.
        self.mutex: Mutex = self._reactor.mutex()
        self.command_error = printer.command_error
        # Hears of an error of a config callback (see configure).
        self.config_failed: Callable[[Exception], None] = lambda _error: None

    @property
    def absent(self) -> bool:
        """True while Kalico itself has no connection to the MCU, or is still setting one up.

        Kalico clears its disconnected flag before it has identified and configured the MCU."""
        return self.optional and bool(
            getattr(self._mcu, "non_critical_disconnected", False)
            or getattr(self._mcu, "_reconnecting", False)
        )

    @property
    def online(self) -> bool:
        return self._online and not self.absent

    def up(self) -> None:
        """Take the unit as proven. From here on commands go out and reports come in."""
        self._online = True

    def down(self) -> bool:
        """Take the unit as gone, and start a new session. Return True if it was proven."""
        was, self._online = self._online, False
        self.session += 1
        return was

    def check(self) -> None:
        """Raise UnitOffline if the unit is not connected."""
        if not self.online:
            raise UnitOffline()

    def tell(self, cmd: Command | None, data: Sequence[object] = ()) -> None:
        """Send a housekeeping command from a timer or a callback.

        To a unit that is offline, nothing is sent. On an optional unit this never raises."""
        if not self.online:
            return
        try:
            assert cmd is not None  # the connect built it, because the caller checked its subsystem
            cmd.send(list(data))
        except Exception:
            if not self.optional:
                raise
            logging.exception("ace2k: a command was not sent")

    def order(self, cmd: Command | None, data: Sequence[object] = ()) -> None:
        """Send a command that a caller asked for. Raise UnitOffline if the unit is offline."""
        self.check()
        assert cmd is not None  # as in tell
        try:
            cmd.send(list(data))
        except self.command_error as e:
            if not self.optional:
                raise
            raise UnitOffline() from e

    def prove(self, query: QueryCommand, session: int) -> Params:
        """Send a query that proves the link, before the unit counts as online. Only for that.

        No answer raises Klipper's own command_error. Raise UnitOffline once ``session`` is over."""
        return self._ask(query, (), lambda: not self.absent and session == self.session)

    def _ask(self, query: QueryCommand, data: Sequence[object], live: Callable[[], bool]) -> Params:
        """Send a query with no other in flight. Raise UnitOffline when the link is not ``live``."""
        with self.mutex:
            if not live():
                raise UnitOffline()
            try:
                reply: Params = query.send(list(data))
            except self.command_error as e:
                if live():
                    raise
                raise UnitOffline() from e
            if not live():
                raise UnitOffline()
            return reply

    def configure(self, build: Callable[[], None]) -> None:
        """Register ``build`` as a config callback of the MCU.

        When the unit returns, Kalico only logs its error and tries again and again."""

        def run() -> None:
            try:
                build()
            except Exception as e:
                self.config_failed(e)
                raise

        self._mcu.register_config_callback(run if self.optional else build)

    def later(self, cb: Callable[[float], object]) -> None:
        """Hand work of the serial thread to the reactor, unless the link drops before it runs."""
        session = self.session

        def run(eventtime: float) -> None:
            if self.online and session == self.session:
                cb(eventtime)

        self._reactor.register_async_callback(run)

    def subscribe(self, cb: Callable[[Params], object], msgformat: str) -> None:
        """Register ``cb`` for a report (see subscribe_response), but not while the unit is offline.

        A report can come before the unit is proven. It may then be of another unit."""

        def handle(params: Params) -> None:
            if self.online:
                cb(params)

        subscribe_response(self._mcu, handle, msgformat)

    def gate(self, func: Callable[[GCodeCommand], None]) -> Callable[[GCodeCommand], None]:
        """Return the handler of a G-code that needs the unit: offline, it is the G-code's error.

        A link that drops while the command runs is that error too. Klipper would shut down on any
        other exception."""
        if not self.optional:
            return func

        def run(gcmd: GCodeCommand) -> None:
            try:
                self.check()
                func(gcmd)
            except UnitOffline as e:
                raise gcmd.error(str(e)) from None

        return run


def ask(link: Link, query: QueryCommand, data: Sequence[object], what: str) -> Params:
    """Send a query and return its answer, with one query to the unit in flight at a time.

    Klipper keeps one handler per response name. Two overlapping queries with the same name, for
    example one from a timer and one from a G-code, would take each other's answer.
    If the transport fails (the printer's command_error, or the unit stays silent through the
    retries), this raises NoAnswerError. Its text names what was asked. The bare error is not
    raised, because it would take down the reactor when a timer raises it.

    To a unit that is offline, nothing is sent, and this raises UnitOffline. It also raises it when
    the link drops while the query waits for its turn or for its answer."""
    session = link.session
    try:
        return link._ask(query, data, lambda: link.online and session == link.session)
    except link.command_error as e:
        raise NoAnswerError(f"ace2k: {what}: no answer from the unit; check the link ({e})") from e


def probe_format(mcu: MCU, msgformat: str) -> tuple[str, str]:
    """Say how the unit's dictionary answers for ``msgformat``.

    Return ("ok", "") when the dictionary has exactly this format. Return ("differs", text) when
    it has the name with another format. Return ("absent", text) in every other case.

    Klipper's message parser (msgproto.lookup_command) raises msgproto.error. The text is
    "Command format mismatch: <asked> vs <have>" for a name with another format, and
    "Unknown command: <name>" for a missing name. mcu.check_valid_response() and
    try_lookup_command() swallow both, so this function reads the exception itself. It only
    builds the command from the format and never sends it. The parser treats response formats
    like command formats, so they are probed the same way.

    Only the wording of the mismatch is matched. Everything else counts as "absent", which is the
    harmless case: a firmware built without the subsystem, or an older one, and the callers
    handle it. A Klipper update that rewords the text must not turn a working connect into a
    failing one. The callers put the text in their log line, so a rewording shows up there.
    Any other exception is not an answer from the dictionary (for example a serial error or an
    API change), so it propagates.
    """
    try:
        mcu.lookup_command(msgformat)
    except msgproto.error as e:
        text = str(e)
        return ("differs" if FORMAT_MISMATCH in text else "absent"), text
    return "ok", ""


def subscribe_response(mcu: MCU, cb: Callable[[Params], object], msgformat: str) -> None:
    """Register ``cb`` for the report ``msgformat`` that the unit sends on its own.

    This works on every Klipper that this module runs on. The pinned Klipper has
    mcu.register_serial_response(cb, msgformat). It keeps the name before the first space and
    checks the whole format against the dictionary. Older Klipper trees, such as the Snapmaker
    U1 fork, have only mcu.register_response(cb, name, oid), which checks nothing. So this
    function first calls mcu.lookup_command. It raises msgproto.error when the dictionary lacks
    the format or has another one. A mismatch is therefore refused on both, and no report is
    dropped silently. Both paths end in the serial reader's register_response, so the callback
    runs in the same thread either way.
    """
    register = getattr(mcu, "register_serial_response", None)
    if register is not None:
        register(cb, msgformat)
        return
    mcu.lookup_command(msgformat)
    mcu.register_response(cb, msgformat.split(maxsplit=1)[0])


def refuse_format(
    printer: Printer,
    section: str,
    msgformat: str,
    probe: tuple[str, str],
    beside: str | None = None,
) -> Exception:
    """Return the config error that refuses a connect, based on the answer of probe_format.

    ``probe`` is the verdict and the text that probe_format returned for ``msgformat``.
    The error is returned and not raised, so that every call site reads
    ``raise refuse_format(...)`` and no code path can fall through.

    With "differs", the name is on the unit with another format. With "absent", the name is
    missing from the dictionary. If ``beside`` is given, it is a format that is present, and the
    text says so. One source file declares both, so this also means a firmware from another
    commit. In both cases the text has the name, the parser's text and a hint: the firmware and
    this module are from different commits, and either one may be the old one."""
    verdict, detail = probe
    name = msgformat.split(maxsplit=1)[0]
    if verdict == "absent":
        sentence = f"{name} is not in the unit's dictionary"
        if beside is not None:
            sentence += f" though {beside.split()[0]} is"
    else:
        sentence = f"{name} has another format on the unit"
    return printer.config_error(f"{section}: {sentence} ({detail}); {FORMAT_HINT}")


def probe_optional(
    printer: Printer, mcu: MCU, section: str, msgformat: str, beside: str | None = None
) -> bool:
    """Say whether the unit's dictionary has ``msgformat``, for a format an older image may lack.

    Return True when the dictionary has exactly this format and False when the name is absent.
    Raise the config error of refuse_format (with ``beside``) when the name has another format,
    which means a firmware from another commit."""
    probe = probe_format(mcu, msgformat)
    if probe[0] == "differs":
        raise refuse_format(printer, section, msgformat, probe, beside)
    return probe[0] == "ok"


def optional_command(
    printer: Printer, mcu: MCU, section: str, msgformat: str, beside: str | None = None
) -> Command | None:
    """Return the command for ``msgformat``, or None when an older image lacks it.

    It raises as probe_optional does for a name with another format."""
    if not probe_optional(printer, mcu, section, msgformat, beside):
        return None
    return mcu.lookup_command(msgformat)
