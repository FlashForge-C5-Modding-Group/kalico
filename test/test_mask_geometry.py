import importlib.util
import math
import pathlib
import unittest

PATH = (pathlib.Path(__file__).resolve().parents[1]
        / "klippy" / "extras" / "mask_geometry.py")
SPEC = importlib.util.spec_from_file_location("mask_geometry", PATH)
mg = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(mg)


def stock_points(min_x, min_y, max_x, max_y, x_cnt, y_cnt):
    """bed_mesh._generate_points: floored spacing, serpentine rows that
    compute reversed columns as max_x - j*dist."""
    x_dist = math.floor((max_x - min_x) / (x_cnt - 1) * 100) / 100
    y_dist = math.floor((max_y - min_y) / (y_cnt - 1) * 100) / 100
    max_x = min_x + x_dist * (x_cnt - 1)
    points, pos_y = [], min_y
    for i in range(y_cnt):
        for j in range(x_cnt):
            pos_x = min_x + j * x_dist if not i % 2 else max_x - j * x_dist
            points.append((pos_x, pos_y))
        pos_y += y_dist
    return points


def lattice(points):
    out = []
    for v in sorted(points):
        if not out or v - out[-1] > 1e-6:
            out.append(v)
    return out


class ExpandPositionsTest(unittest.TestCase):
    def test_columns_on_a_rounding_half_expand(self):
        # Issue #39: adaptive min_x 2.30565 puts every column on a
        # 5th-decimal half, so forward and reversed rows of the same
        # column (222.46564999999998 / 222.46565) used to round to
        # different keys and finalize raised KeyError.
        base = stock_points(2.30565, 23.2528, 250.0, 232.66, 10, 9)
        xs = lattice([p[0] for p in base])
        ys = lattice([p[1] for p in base])
        self.assertEqual((len(xs), len(ys)), (10, 9))
        membership = [[(r + c) % 3 != 0 for c in range(10)] for r in range(9)]
        path = mg.plan_probe_path(membership)
        plan = mg.build_fill_plan(base, membership, path, xs, ys)
        def z(x, y):
            return 0.001 * x - 0.002 * y
        probed = [z(x, y) for x, y in plan['path']]

        full = mg.expand_positions(base, plan, probed)

        self.assertEqual(len(full), len(base))
        for (bx, by), (x, y, fz) in zip(base, full):
            self.assertEqual((x, y), (bx, by))
            r, c = mg.lattice_rc(xs, ys, bx, by)
            if membership[r][c]:
                self.assertAlmostEqual(fz, z(xs[c], ys[r]), places=9)

    def test_nearest_index_snaps_noise_to_one_cell(self):
        xs = [2.30565, 29.82565, 222.46565]
        for v in (222.46564999999998, 222.46565, 222.4656500001):
            self.assertEqual(mg.nearest_index(xs, v), 2)
        self.assertEqual(mg.nearest_index(xs, 2.305650000000014), 0)
        self.assertEqual(mg.nearest_index(xs, 16.0), 0)
        self.assertEqual(mg.nearest_index(xs, 17.0), 1)


if __name__ == "__main__":
    unittest.main()
