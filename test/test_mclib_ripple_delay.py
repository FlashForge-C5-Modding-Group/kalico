# VFA calibration: the current loop delay fit.
import cmath
import importlib.util
import math
import pathlib
import sys
import types
import unittest
from unittest import mock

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


if __name__ == "__main__":
    unittest.main()
