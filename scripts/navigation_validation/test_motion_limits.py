"""Cross-layer motion limits derived from the actual calibrated drive track."""

from pathlib import Path
import runpy
import unittest
import xml.etree.ElementTree as ET

import xacro
import yaml

ROOT = Path(__file__).resolve().parents[2]


class MotionLimitTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.config = yaml.safe_load(
            (ROOT / "src/amr_navigation/config/nav2_params.yaml").read_text()
        )
        robot = ET.fromstring(
            xacro.process_file(str(ROOT / "src/amr_description/urdf/amr.urdf.xacro")).toxml()
        )
        cls.drive = robot.find("gazebo/plugin[@name='gz::sim::systems::DiffDrive']")
        cls.limiter = runpy.run_path(str(ROOT / "src/amr_gazebo/amr_gazebo/wheel_limiter.py"))[
            "WheelLimiter"
        ]()

    def test_dwb_smoother_and_gazebo_use_same_derived_acceleration(self):
        limiter = self.limiter
        self.assertAlmostEqual(limiter.max_acceleration, 0.5)
        self.assertAlmostEqual(float(self.drive.findtext("wheel_separation")), limiter.track)
        angular = 2 * limiter.max_acceleration / limiter.track
        controller = self.config["controller_server"]["ros__parameters"]["FollowPath"]
        smoother = self.config["velocity_smoother"]["ros__parameters"]
        for axis, limit, index in [("linear", 0.5, 0), ("angular", angular, 2)]:
            key = "x" if axis == "linear" else "theta"
            self.assertAlmostEqual(controller["acc_lim_" + key], limit)
            self.assertAlmostEqual(controller["decel_lim_" + key], -limit)
            self.assertAlmostEqual(smoother["max_accel"][index], limit)
            self.assertAlmostEqual(smoother["max_decel"][index], -limit)
            self.assertAlmostEqual(
                float(self.drive.findtext("max_" + axis + "_acceleration")), limit
            )
            self.assertAlmostEqual(
                float(self.drive.findtext("min_" + axis + "_acceleration")), -limit
            )
        behavior = self.config["behavior_server"]["ros__parameters"]
        self.assertAlmostEqual(behavior["rotational_acc_lim"], angular)

    def test_navigation_translation_cap_matches_smoother(self):
        controller = self.config["controller_server"]["ros__parameters"]["FollowPath"]
        smoother = self.config["velocity_smoother"]["ros__parameters"]
        self.assertAlmostEqual(controller["max_vel_x"], 0.3)
        self.assertAlmostEqual(controller["max_speed_xy"], 0.3)
        self.assertAlmostEqual(smoother["max_velocity"][0], 0.3)
        self.assertAlmostEqual(controller["max_vel_theta"], smoother["max_velocity"][2])


if __name__ == "__main__":
    unittest.main()
