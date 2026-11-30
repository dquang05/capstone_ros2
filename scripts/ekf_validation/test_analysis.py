"""Synthetic trajectory alignment and relative-error regression checks."""

import unittest
import numpy as np
from analysis import evaluate, wrap, interpolate


class MathTest(unittest.TestCase):
    def test_transform_and_common_alignment(self):
        t = np.arange(0, 2, 0.05)
        g = np.column_stack((t, 10 + t, 4 + 0 * t, 0 * t))
        w = np.column_stack((t, 1 + t, 2 + 0 * t, 0 * t))
        e = w.copy()
        e[:, 1] += 0.2
        _, m, _ = evaluate(g, w, e)
        self.assertAlmostEqual(m["wheel_position_rmse_m"], 0, places=10)
        self.assertAlmostEqual(m["ekf_position_rmse_m"], 0.2, places=10)

    def test_wrap(self):
        self.assertAlmostEqual(wrap(2 * np.pi - 0.1), -0.1)

    def test_interpolate_heading_wrap(self):
        a = np.array([[0, 0, 0, 3.1], [1, 2, 0, -3.1]], dtype=float)
        v, ok = interpolate(a, np.array([0.5]), max_gap=2.0)
        self.assertTrue(ok[0])
        self.assertAlmostEqual(v[0, 0], 1.0)
        self.assertAlmostEqual(abs(wrap(v[0, 2])), np.pi)

    def test_missing(self):
        with self.assertRaises(ValueError):
            evaluate([], [], [])


if __name__ == "__main__":
    unittest.main()


class WorldTest(unittest.TestCase):
    def test_main_default_path_has_clearance(self):
        from run_test import world_obstacles, check_path

        self.assertGreater(
            check_path(world_obstacles("main"), 8.85, -3.8, 3.14159, 0.04, 0.5), 0.4243 + 0.15
        )

    def test_test_default_path_has_clearance(self):
        from run_test import world_obstacles, check_path

        self.assertGreater(
            check_path(world_obstacles("test"), 2.6, 3.5, -1.5708, 0.04, 0.5), 0.4243 + 0.15
        )
