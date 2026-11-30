"""Synthetic checks for fixed-frame transforms and path-change measurements."""

import unittest
import math
import numpy as np
from metrics import alignment, transform, path_change, wrap


class MetricsTests(unittest.TestCase):
    def test_fixed_alignment_recovers_independent_pose(self):
        t = (3, -4, 0.7)
        a = (8, -2, -1)
        b = transform(a, t)
        np.testing.assert_allclose(alignment(a, b), t, atol=1e-10)
        np.testing.assert_allclose(
            transform((9, 1, 0.3), alignment(a, b)), transform((9, 1, 0.3), t)
        )

    def test_pruned_path_not_detour(self):
        self.assertLess(path_change([(0, 0), (5, 0)], [(2, 0), (5, 0)]), 0.051)

    def test_sampling_not_detour(self):
        self.assertLess(
            path_change([(0, 0), (5, 0)], [(x, 0) for x in np.linspace(0, 5, 100)]), 0.051
        )

    def test_detour_detected(self):
        self.assertGreater(path_change([(0, 0), (5, 0)], [(0, 0), (1, 1), (4, 1), (5, 0)]), 0.3)

    def test_different_goal_not_replan(self):
        self.assertIsNone(path_change([(0, 0), (5, 0)], [(0, 0), (2, 0)]))

    def test_empty_and_wrap(self):
        self.assertIsNone(path_change([], []))
        self.assertAlmostEqual(wrap(2 * math.pi + 0.1), 0.1)


if __name__ == "__main__":
    unittest.main()
