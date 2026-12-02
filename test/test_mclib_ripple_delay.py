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
with mock.patch.dict(sys.modules, {
        "klippy": types.ModuleType("klippy"),
        "klippy.extras": types.ModuleType("klippy.extras"),
        "klippy.extras.mclib": types.ModuleType("klippy.extras.mclib")}):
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


if __name__ == "__main__":
    unittest.main()
