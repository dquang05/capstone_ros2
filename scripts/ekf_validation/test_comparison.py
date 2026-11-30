"""Regression checks for the base versus no-yaw EKF configuration profiles."""

import unittest
from pathlib import Path
import tempfile
import csv
import numpy as np
from comparison import configs, Comparison


class CompareTest(unittest.TestCase):
    def test_configs(self):
        a, b = configs(Path(__file__).resolve().parents[2])
        self.assertFalse(a["publish_tf"])
        self.assertFalse(b["publish_tf"])
        self.assertEqual([k for k in a if a[k] != b[k]], ["imu0_config"])
        self.assertTrue(a["imu0_config"][5])
        self.assertFalse(b["imu0_config"][5])
        self.assertTrue(b["imu0_config"][11])
        self.assertTrue(b["imu0_config"][12])

    def test_common_window_and_unfitted_offset(self):
        t = np.arange(0, 2, 0.05)
        g = np.column_stack([t, 10 + t, 4 + 0 * t, 0 * t, 0 * t, 0 * t])
        w = np.column_stack([t, t, 0 * t, 0 * t, 0 * t, 0 * t])
        b = w.copy()
        b[:, 1] += 0.1
        obj = Comparison.__new__(Comparison)
        obj.rows = b.tolist()
        with tempfile.TemporaryDirectory() as d:
            p = Path(d)
            with (p / "imu.txt").open("w") as f:
                f.write("time_s\tyaw_rad\twz_radps\n")
                for v in t:
                    f.write(f"{v}\t0\t0\n")
            (p / "ekf_odom.txt").write_text("synthetic unit fixture only\n")
            m = obj.analyze(p, {"ground_truth": g, "wheel_odom": w, "ekf_odom": w})
            self.assertAlmostEqual(m["baseline"]["position_rmse_mm"], 0, places=9)
            self.assertAlmostEqual(m["no_yaw"]["position_rmse_mm"], 100, places=8)
            self.assertEqual(m["valid_samples"], 39)
