"""Checks for time alignment and yaw wrap handling in the physical trial."""

import math
import runpy
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from run_test import ROOT, measure, xacro


class MeasurementTests(unittest.TestCase):
    def test_source_drive_matches_limiter_without_moving_wheels(self):
        robot = ET.fromstring(
            xacro.process_file(str(ROOT / "src/amr_description/urdf/amr.urdf.xacro")).toxml()
        )
        drive_track = float(
            robot.findtext("gazebo/plugin[@name='gz::sim::systems::DiffDrive']/wheel_separation")
        )
        limiter_class = runpy.run_path(str(ROOT / "src/amr_gazebo/amr_gazebo/wheel_limiter.py"))[
            "WheelLimiter"
        ]
        self.assertAlmostEqual(drive_track, 0.55)
        self.assertAlmostEqual(drive_track, limiter_class().track)
        for side, y in (("left", 0.25), ("right", -0.25)):
            origin = robot.find(f"joint[@name='{side}_wheel_joint']/origin")
            self.assertEqual(list(map(float, origin.get("xyz").split())), [0, y, 0])
            collision = robot.find(f"link[@name='{side}_wheel_link']/collision/geometry/cylinder")
            self.assertAlmostEqual(float(collision.get("length")), 0.05)

    def test_multiple_wraps_and_non_sample_endpoints(self):
        rows = [
            [t, 0, 0, math.atan2(math.sin(3 + t), math.cos(3 + t))]
            for t in np.arange(0, 10.02, 0.02)
        ]
        result = measure(rows, 0.013, 9.873)
        self.assertAlmostEqual(result["yaw_rad"], 9.86)

    def test_independent_time_grids_preserve_scale_error(self):
        gt = [[t, 0.1 * t, 0, 0.5 * t] for t in np.arange(0, 10, 0.02)]
        wheel = [[t, 0.1 * t, 0, 0.55 * t] for t in np.arange(0.007, 10, 0.02)]
        a, b = measure(gt, 1, 8.5), measure(wheel, 1, 8.5)
        self.assertAlmostEqual(a["distance_m"], b["distance_m"])
        self.assertAlmostEqual(0.5 * b["yaw_rad"] / a["yaw_rad"], 0.55)

    def test_missing_data_and_missing_coverage_are_rejected(self):
        rows = [[t, 0, 0, t] for t in np.arange(0, 10, 0.02) if not 4 < t < 5]
        with self.assertRaisesRegex(RuntimeError, "discontinuous"):
            measure(rows, 1, 8)
        with self.assertRaisesRegex(RuntimeError, "cover"):
            measure(rows, -1, 8)


if __name__ == "__main__":
    unittest.main()
