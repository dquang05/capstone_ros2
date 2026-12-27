"""Synthetic regression checks for measurements, frame transforms, and data rejection."""

import math
import unittest
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from analysis import circle_fit, derive
from model import audit_sdf, audit_urdf


def rows_from_pose(t, xyz, yaw):
    quaternions = Rotation.from_euler("z", yaw).as_quat()
    return np.column_stack((t, xyz, quaternions, np.zeros((len(t), 6)))).tolist()


class MeasurementTests(unittest.TestCase):
    def test_acceleration_and_static_pitch(self):
        t = np.arange(0, 4, 0.02)
        x = 0.25 * np.maximum(t - 2, 0) ** 2
        rows = rows_from_pose(t, np.column_stack((x, t * 0, t * 0)), t * 0)
        data, baseline = derive(rows, [[0, 1, 0, 1, 0, 1, 1]], 0, 2)
        mask = (t > 2.1) & (t < 3.9)
        np.testing.assert_allclose(data["a_long_raw_m_s2"][mask], 0.5, atol=1e-10)
        np.testing.assert_allclose(data["pitch_delta_rad"], 0)
        self.assertEqual(baseline["pitch_rad"], 0)

    def test_circle_and_yaw_unwrap(self):
        t = np.arange(0, 12, 0.02)
        angle = 0.8 * np.maximum(t - 2, 0)
        radius = 0.75 / 0.8
        xyz = np.column_stack((radius * np.sin(angle), radius * (1 - np.cos(angle)), t * 0))
        data, _ = derive(rows_from_pose(t, xyz, angle), [[0, 0, 0, 0, 0, 0, 0]], 0, 2)
        mask = (t > 2.1) & (t < t[-1])
        np.testing.assert_allclose(data["w_actual_rad_s"][mask], 0.8, atol=1e-10)
        expected = 0.75 * np.sinc(0.8 * 0.02 / np.pi)
        np.testing.assert_allclose(data["v_actual_m_s"][mask], expected, atol=1e-10)
        self.assertGreater(data["yaw_unwrapped_rad"][-1], 2 * math.pi)
        self.assertAlmostEqual(circle_fit(xyz[mask, 0], xyz[mask, 1])["radius_m"], radius)

    def test_commands_are_causal(self):
        t = np.arange(0, 4, 0.02)
        rows = rows_from_pose(t, np.zeros((len(t), 3)), t * 0)
        commands = [[0, 0, 0, 0, 0, 0, 0], [2, 1, 0, 0.1, 0, 0.1, 0.1]]
        data, _ = derive(rows, commands, 0, 2)
        self.assertEqual(data["v_requested_m_s"][99], 0)
        self.assertEqual(data["v_requested_m_s"][100], 1)

    def test_missing_pose_interval_rejected(self):
        t = np.r_[np.arange(0, 1, 0.02), np.arange(2, 4, 0.02)]
        with self.assertRaisesRegex(ValueError, "gap"):
            derive(rows_from_pose(t, np.zeros((len(t), 3)), t * 0), [[0] * 7], 0, 3)

    def test_degenerate_circle_rejected(self):
        with self.assertRaisesRegex(ValueError, "degenerate"):
            circle_fit(np.arange(100), np.zeros(100))

    def test_rotated_link_mass_and_tray_included_once(self):
        robot = ET.fromstring("""<robot><link name="base_footprint"/>
        <joint name="a"><parent link="base_footprint"/><child link="food_tray_1_link"/>
          <origin xyz="0 0 1" rpy="0 0 1.5707963267948966"/></joint>
        <link name="food_tray_1_link"><inertial><mass value="5"/>
          <origin xyz="1 0 0"/></inertial></link></robot>""")
        result = audit_urdf(robot)
        self.assertEqual(result["mass_kg"], 5)
        self.assertEqual(result["tray_mass_total_kg"], 5)
        np.testing.assert_allclose(result["com_base_footprint_m"], [0, 1, 1], atol=1e-12)

    def test_lumped_sdf_pose_frames(self):
        model = ET.fromstring("""<model><link name="base"><inertial>
          <mass>60</mass><pose>0 0 0.3 0 0 0</pose></inertial></link>
          <joint name="wheel_joint"><pose relative_to="base">0 0.25 0.075 0 0 0</pose></joint>
          <link name="wheel"><pose relative_to="wheel_joint">0 0 0 0 0 0</pose>
          <inertial><mass>5</mass></inertial></link></model>""")
        mass, com = audit_sdf(model)
        self.assertEqual(mass, 65)
        np.testing.assert_allclose(com, [0, 1.25 / 65, 18.375 / 65])


class JointDecoderTests(unittest.TestCase):
    def test_proto3_zero_and_nonzero_joint_velocity(self):
        from gz.msgs10.model_pb2 import Model
        from run_test import joint_row

        msg = Model()
        left = msg.joint.add(name="left_wheel_joint")
        left.axis1.position = 0.0
        left.axis1.velocity = 0.0
        right = msg.joint.add(name="right_wheel_joint")
        right.axis1.velocity = 200 * 2 * math.pi / 60
        row = joint_row(msg)
        self.assertEqual(row[2], 0.0)
        self.assertAlmostEqual(row[4] * 60 / (2 * math.pi), 200)
        self.assertTrue(math.isnan(joint_row(Model())[2]))


class CommandBoundaryTests(unittest.TestCase):
    def test_pivot_requires_continuous_joint_feedback(self):
        from run_test import pivot_ready

        rows = [[i * 0.004, 0, 0, 0, 200 * math.pi / 30] for i in range(126)]
        self.assertTrue(pivot_ready(rows, 0.5, 200, 0.1, 0.5))
        self.assertFalse(pivot_ready(rows[1:], 0.5, 200, 0.1, 0.5))
        self.assertFalse(pivot_ready(rows[:-3], 0.5, 200, 0.1, 0.5))
        rows[42][2] = 1
        self.assertFalse(pivot_ready(rows, 0.5, 200, 0.1, 0.5))

    def test_brake_endpoint_does_not_erase_outer_target_attainment(self):
        import tempfile
        from pathlib import Path
        from analysis import add_joint_metrics

        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / "joint_states.csv").write_text(
                "sim_time_s,left_velocity_rad_s,right_velocity_rad_s\n2,0,0\n3,0,0\n4,0,0\n"
            )
            factor = 60 / (2 * math.pi * 0.075)
            data = {
                "sim_time_s": np.array([2.0, 3.0, 4.0]),
                "wheel_left_m_s": np.zeros(3),
                "wheel_right_m_s": np.array([200.0, 200.0, 199.0]) / factor,
            }
            summary = {
                "complete_lap_verified": True,
                "steady_lap_verified": False,
                "lap_max_abs_speed_error_m_s": 0.0,
                "lap_max_abs_yaw_rate_error_rad_s": 1.0,
                "warnings": [],
            }
            meta = {
                "targets": {
                    "radius_m": 0.075,
                    "outer_wheel_rpm": 200.0,
                    "v_m_s": 1.0,
                    "w_rad_s": 2.0,
                }
            }
            add_joint_metrics(path, meta, data, summary, {"lap_start": 2.0, "lap_complete": 4.0})
            self.assertTrue(summary["outer_wheel_command_target_verified"])
            self.assertTrue(summary["outer_wheel_command_held_during_lap"])
            self.assertFalse(summary["body_target_pair_within_2percent"])


if __name__ == "__main__":
    unittest.main()
