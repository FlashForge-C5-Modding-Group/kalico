# Copyright (C) 2026 Ivan Kukel <53154730+kukelivan@users.noreply.github.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.
"""Replay a Creator 5 restart with long gaps while waking other MCUs."""

import sys
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

with patch.object(
    sys,
    "path",
    [str(Path(__file__).resolve().parents[1] / "klippy"), *sys.path],
):
    from clocksync import ClockSync, SecondarySync


WRAP = 1 << 32
FREQ = 600_008_107
# Actual mainboard send times, including the eight samples in connect().
TIMES = (
    18664.976718,
    18665.034072,
    18665.116875,
    18665.171831,
    18665.224498,
    18665.277129,
    18665.337908,
    18665.391624,
    18665.444077,
    18665.449119,
    18666.434073,
    18667.418733,
    18668.402778,
    18669.387333,
    18670.371745,
    18671.365027,
    18679.343497,
    18680.325307,
    18688.276543,
    18689.258775,
    18690.243568,
    18691.228326,
    18692.215536,
    18693.200355,
)
# Only the final six replies were still in the MCU debug buffer. Reconstruct
# earlier ticks at the measured frequency, anchored to the first saved reply.
LOW_WORDS = (
    3435920667,
    4025313831,
    321184712,
    912048939,
    1504396527,
    2095288843,
)


def tick(t):
    estimate = 123 * WRAP + LOW_WORDS[0] + round((t - TIMES[-6]) * FREQ)
    if t in TIMES[-6:]:
        return (estimate & ~(WRAP - 1)) | LOW_WORDS[TIMES[-6:].index(t)]
    return estimate


def sample(t, clock, command):
    params = {
        "#sent_time": t,
        "#receive_time": t + 0.00035,
        "clock": clock % WRAP,
    }
    if command == "get_uptime":
        params["high"] = clock >> 32
    return params


def connect(chip="gd32h737vgt6", freq=600_000_000, times=TIMES[:9], ticks=tick):
    reactor = Mock()
    reactor.monotonic.return_value = 0.0
    serial = Mock()
    serial.msgparser.get_constant_float.return_value = freq
    serial.msgparser.get_constant.return_value = chip
    serial.get_msgparser.return_value.create_command.side_effect = lambda c: c
    initial = iter(times)

    def reply(command, response):
        assert command == "get_" + response
        t = next(initial)
        return sample(t, ticks(t), command)

    serial.send_with_response.side_effect = reply
    sync = ClockSync(reactor)
    sync.connect(serial)
    return sync


def poll(sync, t, clock):
    sync._get_clock_event(t)
    command = sync.serial.raw_send.call_args[0][0]
    callback, response = sync.serial.register_response.call_args[0]
    assert command == "get_" + response
    callback(sample(t, clock, command))


class Creator5ClockTests(unittest.TestCase):
    def test_two_wake_timeouts(self):
        sync = connect()
        for t in TIMES[9:]:
            poll(sync, t, tick(t))
            self.assertAlmostEqual(sync.clock_est[2], FREQ, delta=2000)
            self.assertEqual(sync.last_clock, tick(t))
        self.assertEqual(
            sync.serial.set_clock_est.call_args[0][-1], sync.last_clock
        )

    def test_eboard_low_vref_follows_initial_pwm(self):
        main = connect()
        for t in TIMES[9:11]:
            poll(main, t, tick(t))
        board = SecondarySync(main.reactor, main)
        # Model a stable eBoard already synchronized before the two pauses.
        board.mcu_freq = 144_000_000
        start = TIMES[10]
        board.clock_est = (start, 2_675_800_000_000, 144_001_049)
        offset = (
            main.estimated_print_time(start)
            - board.get_clock(start) / board.mcu_freq
        )
        board.clock_adj = (offset, board.mcu_freq)
        board.calibrate_clock(0.0, start)
        for t in TIMES[11:21]:
            poll(main, t, tick(t))
        # MCU_pwm._build_config schedules its first update 200ms ahead.
        initial = board.print_time_to_clock(board.estimated_print_time(t) + 0.2)
        board.calibrate_clock(0.0, t)
        for t in TIMES[21:23]:
            poll(main, t, tick(t))
            board.calibrate_clock(0.0, t)
        # LOW_VREF is requested about two seconds after startup.
        update = board.print_time_to_clock(main.estimated_print_time(t))
        self.assertGreater(update, initial)
        self.assertAlmostEqual(board.clock_adj[1], board.mcu_freq, delta=5000)

    def test_wraps_during_connect_and_between_polls(self):
        times = [TIMES[0]] + [t + 8.0 for t in TIMES[1:9]]
        sync = connect(times=times)
        self.assertEqual(sync.last_clock, tick(times[-1]))
        t = times[-1] + 22.0
        poll(sync, t, tick(t))
        self.assertEqual(sync.last_clock, tick(t))
        self.assertAlmostEqual(sync.clock_est[2], FREQ, delta=1)

    def test_invalid_uptime_cannot_rewind_or_keep_connection_alive(self):
        sync = connect()
        previous = sync.last_clock, sync.clock_est
        for t, clock in [(0, sync.last_clock + 1), (TIMES[9], sync.last_clock)]:
            poll(sync, t, clock)
        for i in range(3):
            poll(sync, TIMES[10 + i], i * FREQ)
        self.assertFalse(sync.is_active())
        self.assertEqual((sync.last_clock, sync.clock_est), previous)

    def test_legacy_polling_extends_low_word_across_wrap(self):
        for chip, freq in (("other", 600_000_000), ("eboard", 144_000_000)):
            with self.subTest(chip=chip):

                def ticks(t):
                    return 3 * WRAP + round((t - TIMES[9]) * freq)

                sync = connect(chip, freq, ticks=ticks)
                self.assertEqual(sync.get_clock_cmd, "get_clock")
                poll(sync, TIMES[10], ticks(TIMES[10]))
                self.assertEqual(sync.last_clock, ticks(TIMES[10]))
                self.assertAlmostEqual(sync.clock_est[2], freq, delta=1)


if __name__ == "__main__":
    unittest.main()
