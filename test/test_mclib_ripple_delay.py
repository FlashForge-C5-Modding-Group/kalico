# VFA calibration: the current loop delay fit, the speeds picked from the
# quick sweep, and the accelerometer sample check.
import cmath
import importlib.util
import math
import pathlib
import sys
import types
import unittest
from unittest import mock

import numpy as np

ROOT = pathlib.Path(__file__).resolve().parents[1]
MCLIB = types.ModuleType("klippy.extras.mclib")
MCLIB.RIPPLE_FLAT_HZ = 10000.
with mock.patch.dict(sys.modules, {
        "klippy": types.ModuleType("klippy"),
        "klippy.extras": types.ModuleType("klippy.extras"),
        "klippy.extras.mclib": MCLIB}):
    spec = importlib.util.spec_from_file_location(
        "klippy.extras.mclib_ripple", ROOT / "klippy/extras/mclib_ripple.py")
    ripple = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(ripple)

CYCLES_PER_MM = 1.238  # Creator 5 X/Y: 200 steps, 40.4 mm


def omega(v, d):
    return 2. * math.pi * CYCLES_PER_MM * v * (1. if d else -1.)


class DelayFitTest(unittest.TestCase):
    def setUp(self):
        self.cal = ripple.MCLibRipple.__new__(ripple.MCLibRipple)
        # The current the motor needs per harmonic and direction
        self.needed = {(2, 1): .02 * cmath.exp(.4j), (2, 0): .015 * cmath.exp(-1j),
                       (4, 1): .01 * cmath.exp(2.j), (4, 0): .012 * cmath.exp(.3j)}

    def rows(self, error):
        """What calibration finds when the real delay is error past the one
        the firmware runs ahead of: each correction turned by k omega error."""
        return [(k, d, omega(v, d),
                 c * cmath.exp(1j * k * omega(v, d) * error), 1.)
                for (k, d), c in self.needed.items()
                for v in (15., 30., 60., 120.)]

    def test_recovers_the_delay_error(self):
        # The X tables fitted before lag compensation turned by about 1.3 rad
        # between 12 and 124 Hz at harmonic 4: errors of this size
        for error in (200e-6, -60e-6):
            shift, before, after = self.cal._fit_delay(self.rows(error), 75e-6)
            self.assertAlmostEqual(shift, error, delta=ripple.DELAY_STEP)
            self.assertLess(after, .2 * before)
            # Turned by the fit, every speed gives back the needed current
            for k, d, w, c, _ in self.rows(error):
                self.assertAlmostEqual(
                    abs(c * cmath.exp(-1j * k * w * shift)
                        - self.needed[(k, d)]), 0., delta=1e-3)

    def test_keeps_a_delay_that_already_fits(self):
        shift, before, after = self.cal._fit_delay(self.rows(0.), 75e-6)
        self.assertEqual(shift, 0.)
        self.assertLess(before, 1e-9)

    def test_needs_two_speeds(self):
        rows = [r for r in self.rows(40e-6) if abs(r[2]) < 2. * math.pi * 20.]
        self.assertEqual(self.cal._fit_delay(rows, 75e-6), (0., None, None))


class PickSpeedsTest(unittest.TestCase):
    SPEEDS = [round(10. * 15. ** (i / 11.), 1) for i in range(12)]

    def rows(self, disp, noise=1e-6, one_way=()):
        """Sweep rows: disp[speed] for h2 and h4 both ways, 1e-6 noise;
        speeds in one_way only show forward."""
        out = []
        for v in self.SPEEDS:
            for k in (2, 4):
                for d in (1, 0):
                    shown = disp.get(v, 0.) if d or v not in one_way else 0.
                    out.append((v, d, k, shown, noise))
        return out

    def test_picks_the_worst_speeds_spread_out(self):
        s = self.SPEEDS
        # A wide peak over s[3]-s[4], smaller ones at s[8] and s[10]; s[6]
        # strong but forward only; the rest under 3x noise
        disp = {s[3]: 9e-6, s[4]: 8e-6, s[8]: 6e-6, s[10]: 5e-6, s[6]: 20e-6,
                s[0]: 2e-6}
        got = ripple.pick_speeds(self.rows(disp, one_way=(s[6],)), 4)
        # s[4] is the next worst but sits next to s[3]
        self.assertEqual(got, [s[3], s[8], s[10]])

    def test_nothing_above_noise(self):
        self.assertEqual(ripple.pick_speeds(
            self.rows({v: 2e-6 for v in self.SPEEDS}), 4), [])


class SamplesOkTest(unittest.TestCase):
    T = np.arange(0., 1., 1. / 1600.)

    def test_full_window(self):
        self.assertTrue(ripple.samples_ok(self.T[160:1440], .1, .9))

    def test_hole_or_late_start_is_refused(self):
        holed = np.concatenate([self.T[160:800], self.T[810:1440]])
        self.assertFalse(ripple.samples_ok(holed, .1, .9))
        self.assertFalse(ripple.samples_ok(self.T[400:1440], .1, .9))


class CalibrateSavesTest(unittest.TestCase):
    TABLES = {2: [(30., .01, 0., .01, 0.)]}

    def calibrate(self, previous, tables, off):
        """What is in place leaves 1 nm, the new tables 2 nm."""
        cal = ripple.MCLibRipple.__new__(ripple.MCLibRipple)
        cal.passes, cal.fit, cal.sweep = 2, 'SPEEDS', (10., 150., 10.)
        motor = mock.Mock()
        motor.get_ripple.return_value = previous
        motor.get_vfa_delay.return_value = 75e-6
        cal._motor = lambda gcmd: ("stepper_x", motor)
        cal._harmonics = lambda gcmd, default: [2]
        cal._check_homed = lambda gcmd: None
        cal._with_fans = lambda run: run()
        cal._calibrate = lambda *args: (tables, 75e-6, [30.])

        def vibration(name, mclib, ks, speeds, t, delay):
            size = 1e-6 if t is previous else 2e-6 if t is tables else off
            return {(2, d): size for d in (0, 1)}
        cal._harmonic_vibration = vibration
        gcmd = mock.Mock()
        gcmd.get.side_effect = lambda name, default=None: (
            "30" if name == 'SPEEDS' else default)
        gcmd.get_int.side_effect = lambda name, default=None, **kw: default
        cal.cmd_CALIBRATE(gcmd)
        return motor

    def test_the_first_calibration_always_saves(self):
        # though the stock damping left less, and is never fitted
        motor = self.calibrate({}, self.TABLES, 3e-6)
        motor.set_ripple_table.assert_called_once_with(2, self.TABLES[2])
        motor.save_vfa.assert_called_once_with([2])

    def test_harmful_tables_are_saved_as_no_correction(self):
        motor = self.calibrate({}, self.TABLES, .5e-6)
        motor.set_ripple_table.assert_called_once_with(
            2, [(10000., 0., 0., 0., 0.)])
        motor.save_vfa.assert_called_once_with([2])

    def test_a_better_saved_table_stays(self):
        self.assertFalse(self.calibrate(
            {2: [(30., .02, 0., .02, 0.)]}, self.TABLES, 3e-6).save_vfa.called)

    def test_a_failed_measurement_saves_nothing(self):
        self.assertFalse(self.calibrate({}, {}, 3e-6).save_vfa.called)


class PoolTest(unittest.TestCase):
    def test_agreeing_speeds_pool_weighted_by_certainty(self):
        c = .02 * cmath.exp(.5j)
        # The sure point (small sigma) pulls the mean; all agree within 3 sigma
        mean, agree = ripple.pool_corrections(
            [(c * 1.02, .001), (c * 0.9, .004), (c, .0005)])
        self.assertTrue(agree)
        self.assertAlmostEqual(abs(mean - c), 0., delta=.0005)

    def test_a_speed_that_really_differs_is_not_pooled(self):
        c = .02 * cmath.exp(.5j)
        _, agree = ripple.pool_corrections(
            [(c, .0005), (c, .0005), (c * cmath.exp(1.j), .0005)])
        self.assertFalse(agree)

    def test_check_speed_sits_in_the_widest_gap(self):
        self.assertEqual(ripple.check_speed([13.3, 27.1, 55.3, 97.8]), 38.7)
        self.assertIsNone(ripple.check_speed([30.]))

    def test_new_set_must_win_both_pairs(self):
        self.assertTrue(ripple.keep_new([100., 104.], [80., 85.]))
        # Better on average, but one pair lost: a lucky reading doesn't decide
        self.assertFalse(ripple.keep_new([100., 104.], [60., 106.]))
        # Won both, but by too little
        self.assertFalse(ripple.keep_new([100., 104.], [98., 101.]))
        # Won both by 20%, but the readings' noise covers the gap
        self.assertFalse(ripple.keep_new([100., 104.], [80., 85.], noise=10.))
        self.assertTrue(ripple.keep_new([100., 104.], [80., 85.], noise=5.))

    def test_noise_keeps_the_old_table_on_a_small_gain(self):
        old = {(1, 1): [500., 510.]}
        new = {(1, 1): [400., 410.]}
        off = {(1, 1): [900., 950.]}
        self.assertEqual(
            ripple.choose_tables([1], old, new, off, True, {(1, 1): 5.}),
            {1: ('new', set())})
        self.assertEqual(
            ripple.choose_tables([1], old, new, off, True, {(1, 1): 60.}),
            {1: ('old', set())})

    def test_noise_is_the_scatter_between_paired_readings(self):
        old = {(1, 1): [500., 520.], (4, 1): [100., 100.]}
        new = {(1, 1): [400., 380.], (4, 1): [50., 50.]}
        noise = ripple.reading_noise([old, new])
        self.assertAlmostEqual(noise[(1, 1)], math.sqrt(200.))
        self.assertEqual(noise[(4, 1)], 0.)

    def test_refit_uses_every_point(self):
        a = np.array([3e-3 + 1e-3j, -2e-3j, 1e-3])
        g = np.array([.2 - .1j, .05j, -.1])
        cs = [0j, .015, .015j, .01 - .02j]
        rng = np.random.default_rng(1)
        points = [(c, a + g * c + rng.normal(0, 1e-5, 3)) for c in cs]
        offset, gain = ripple.fit_response(points)
        self.assertLess(np.linalg.norm(gain - g), .005)
        best = ripple._step(0j, offset, gain)
        exact = -np.vdot(g, a) / np.vdot(g, g)
        self.assertLess(abs(best - ripple._clamp(exact)), 1e-3)

    def test_each_harmonic_keeps_what_wins_for_it(self):
        old = {(1, 1): [200., 210.], (1, 0): [880., 900.],
               (4, 1): [3500., 3600.], (4, 0): [3500., 3500.]}
        new = {(1, 1): [150., 160.], (1, 0): [600., 650.],
               (4, 1): [150., 160.], (4, 0): [150., 160.]}
        off = {(1, 1): [400., 420.], (1, 0): [390., 400.],
               (4, 1): [3600., 3700.], (4, 0): [3600., 3500.]}
        # h1 reverse is worse than no correction, forward helps; h4's new
        # table is far better; h8 wasn't measured and keeps what it had
        self.assertEqual(
            ripple.choose_tables([1, 4, 8], old, new, off, True),
            {1: ('new', {0}), 4: ('new', set()), 8: ('old', set())})

    def test_changed_delay_picks_old_or_new_for_all(self):
        old = {(1, 1): [500., 500.], (4, 1): [7000., 7100.]}
        new = {(1, 1): [700., 720.], (4, 1): [300., 320.]}
        off = {(1, 1): [900., 950.], (4, 1): [7300., 7200.]}
        # h1 alone would keep old, but old tables don't fit the new delay
        self.assertEqual(ripple.choose_tables([1, 4], old, new, off, False),
                         {1: ('new', set()), 4: ('new', set())})

    def test_turning_off_one_direction_zeroes_only_it(self):
        table = [(40., .003, -1.6, .004, -1.9), (60., .002, -2.3, .005, -1.8)]
        self.assertEqual(ripple.without(table, {0}),
                         [(40., .003, -1.6, 0., -1.9),
                          (60., .002, -2.3, 0., -1.8)])
        # Stock damping (no table) can't lose just one direction
        self.assertEqual(ripple.without([], {0}), [])
        self.assertEqual(ripple.without(table, {0, 1}),
                         [(MCLIB.RIPPLE_FLAT_HZ, 0., 0., 0., 0.)])


if __name__ == "__main__":
    unittest.main()
