"""Synthetic goal scoring and timestamp-interpolation regression checks."""

import unittest
import math
import tempfile
import json
from pathlib import Path
from goal_accuracy import score_goal, interpolate_pose, load_survey


class GoalAccuracyTests(unittest.TestCase):
    def result(self):
        return {
            "uuid": "a",
            "status": 4,
            "error_code": 0,
            "sim_s": 1.01,
            "requested_goal": {"frame": "map", "x": 1, "y": 2, "yaw": -math.pi + 0.02},
        }

    def test_interpolation_and_yaw_wrap(self):
        r = score_goal(
            self.result(),
            [(1, 0, 0, math.pi - 0.02), (1.02, 0, 0, -math.pi + 0.02)],
            (1, 2, 0),
            True,
        )
        self.assertEqual(r["accuracy_status"], "MEASURED")
        self.assertAlmostEqual(r["position_error_m"], 0)
        self.assertAlmostEqual(r["abs_yaw_error_rad"], 0.02)

    def test_transform_rotation(self):
        r = self.result()
        r["requested_goal"] = {"frame": "map", "x": 0, "y": 1, "yaw": math.pi / 2}
        v = score_goal(r, [(1, 1, 0, 0), (1.02, 1, 0, 0)], (0, 0, math.pi / 2), True)
        self.assertAlmostEqual(v["position_error_m"], 0)
        self.assertAlmostEqual(v["yaw_error_rad"], 0)

    def test_no_false_measurement(self):
        r = self.result()
        self.assertEqual(
            score_goal(r, [(1, 0, 0, 0), (1.02, 0, 0, 0)], (0, 0, 0), False)["accuracy_status"],
            "UNVERIFIED",
        )
        r["status"] = 5
        self.assertEqual(score_goal(r, [], None, False)["accuracy_status"], "NOT_APPLICABLE")

    def test_temporal_guards(self):
        self.assertEqual(interpolate_pose([(1, 0, 0, 0)], 2)[1], "NO_BRACKET")
        self.assertEqual(interpolate_pose([(1, 0, 0, 0), (2, 0, 0, 0)], 1.5)[1], "TIMESTAMP_GAP")
        self.assertEqual(
            interpolate_pose([(1, 0, 0, 0), (1.02, 1, 0, 0)], 1.01)[1], "DISCONTINUITY"
        )
        self.assertEqual(interpolate_pose([(2, 0, 0, 0), (1, 0, 0, 0)], 1.5)[1], "TIME_RESET")

    def test_goal_identity_missing(self):
        r = self.result()
        del r["requested_goal"]
        self.assertEqual(score_goal(r, [], (0, 0, 0), True)["reason"], "NO_UUID_BOUND_MAP_GOAL")

    def test_changed_input_invalidates_survey(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "survey.json"
            p.write_text(
                json.dumps({"status": "GEOMETRY_VALIDATED", "input_hashes": {"missing": "bad"}})
            )
            with self.assertRaises((OSError, ValueError)):
                load_survey(p, d)


if __name__ == "__main__":
    unittest.main()
