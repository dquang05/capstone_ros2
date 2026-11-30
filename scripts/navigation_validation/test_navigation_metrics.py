"""Synthetic missions: no ROS nodes, Nav2 goals, Gazebo, or robot commands."""

import math
import unittest

import numpy as np

from navigation_metrics import NavigationMetrics, mission_speed, path_error


class NavigationMetricsTests(unittest.TestCase):
    def test_segment_projection_is_not_nearest_vertex(self):
        distance, heading = path_error((5.0, 1.0, 0.2), [(0, 0), (10, 0)])
        self.assertAlmostEqual(distance, 1.0)
        self.assertAlmostEqual(heading, 0.2)
        self.assertEqual(path_error((0, 0, 0), []), (None, None))
        self.assertEqual(path_error((0, 1, 0), [(0, 0), (0, 0)]), (1.0, None))

    def test_replan_changes_reference_without_rewriting_old_errors(self):
        metrics = NavigationMetrics()
        metrics.accepted("one", 0.0)
        metrics.plan("global", 1, 0.0, 0.0, [(0, 0), (10, 0)], "map")
        metrics.plan("global", 2, 0.04, 0.04, [(0, 1), (10, 1)], "map")
        metrics.result("one", 0.08, 4)
        truth = [(t, t, 1.0, 0.0) for t in np.arange(0.0, 0.101, 0.02)]
        summary, rows = metrics.finalize(truth, (0, 0, 0), True)[0]
        global_rows = [r for r in rows if r["kind"] == "global"]
        self.assertEqual([r["plan_id"] for r in global_rows], [1, 1, 2, 2, 2])
        self.assertEqual([r["cross_track_m"] for r in global_rows], [1.0, 1.0, 0.0, 0.0, 0.0])
        self.assertEqual([p["measured_samples"] for p in summary["plans"]], [2, 3])

    def test_two_successful_missions_exclude_idle_and_reset_speed(self):
        # First goal: 0.1 m/s for 1 s, then 4 s of idle, second 0.2 m/s for 1 s.
        truth = []
        for t in np.arange(0, 6.021, 0.02):
            x = 0.1 * min(t, 1) + 0.2 * max(0, t - 5)
            truth.append((float(t), x, 0.0, 0.0))
        metrics = NavigationMetrics()
        metrics.accepted("a", 0.0)
        metrics.result("a", 1.0, 4)
        metrics.accepted("b", 5.0)
        metrics.result("b", 6.0, 4)
        out = metrics.finalize(truth, (0, 0, 0), True)
        self.assertAlmostEqual(out[0][0]["speed"]["average_speed_mps"], 0.1)
        self.assertAlmostEqual(out[1][0]["speed"]["average_speed_mps"], 0.2)
        self.assertEqual(metrics.finalize(truth, (0, 0, 0), True), [])

    def test_speed_includes_stops_and_reverse_not_net_displacement(self):
        truth = [
            (t, min(t, 1.0, 3.0 - t) if t <= 3 else 0.0, 0.0, 0.0)
            for t in np.arange(0, 3.01, 0.02)
        ]
        speed = mission_speed(truth, 0, 3)
        self.assertAlmostEqual(speed["distance_m"], 2.0)
        self.assertAlmostEqual(speed["average_speed_mps"], 2 / 3)

    def test_missing_start_and_interrupted_goal_are_unverified(self):
        metrics = NavigationMetrics()
        metrics.result("late", 2.0, 4)
        metrics.accepted("interrupted", 3.0)
        out = metrics.finalize([], None, False, force=True)
        self.assertTrue(all(s["speed"]["reason"] == "MISSING_START_OR_RESULT" for s, _ in out))

    def test_interruption_preserves_partial_tracking_without_inventing_speed(self):
        metrics = NavigationMetrics()
        metrics.accepted("a", 0.0)
        metrics.plan("global", 1, 0.0, 0.0, [(0, 0), (1, 0)], "map")
        summary, rows = metrics.finalize(
            [(0.0, 0, 0.1, 0), (0.02, 0, 0.1, 0)], (0, 0, 0), True, force=True
        )[0]
        self.assertIsNone(summary["end_sim_s"])
        self.assertEqual(summary["speed"]["status"], "UNVERIFIED")
        self.assertEqual(summary["global_tracking"]["measured_samples"], 2)

    def test_gaps_teleports_and_reset_do_not_produce_valid_speed(self):
        self.assertEqual(
            mission_speed([(0, 0, 0, 0), (1, 0, 0, 0)], 0, 1)["reason"], "TIMESTAMP_GAP"
        )
        self.assertEqual(
            mission_speed([(0, 0, 0, 0), (0.02, 1, 0, 0)], 0, 0.02)["reason"], "DISCONTINUITY"
        )
        self.assertEqual(
            mission_speed([(0, 0, 0, 0), (0.04, 0, 0, 0), (0.02, 0, 0, 0)], 0, 0.04)["status"],
            "UNVERIFIED",
        )

    def test_no_old_goal_or_future_plan_reuse(self):
        metrics = NavigationMetrics()
        metrics.accepted("a", 0.0)
        metrics.plan("global", 1, 0.0, 0.0, [(0, 0), (2, 0)], "map")
        metrics.result("a", 0.5, 4)
        metrics.accepted("b", 1.0)
        metrics.plan("global", 2, 1.04, 1.04, [(0, 1), (2, 1)], "map")
        metrics.result("b", 1.1, 4)
        truth = [(t, t, 1.0, 0.0) for t in np.arange(0, 1.121, 0.02)]
        _, rows = metrics.finalize(truth, (0, 0, 0), True)[1]
        rows = [r for r in rows if r["kind"] == "global"]
        self.assertEqual(rows[0]["reason"], "NO_PLAN_FOR_GOAL")
        self.assertTrue(all(r["plan_id"] != 1 for r in rows))

    def test_empty_replan_invalidates_previous_reference(self):
        metrics = NavigationMetrics()
        metrics.accepted("a", 0.0)
        metrics.plan("global", 1, 0, 0, [(0, 0), (1, 0)], "map")
        metrics.plan("global", 2, 0.02, 0.02, [], "map", "EMPTY_OR_NONFINITE_PLAN")
        metrics.result("a", 0.06, 4)
        _, rows = metrics.finalize(
            [(t, 0, 0, 0) for t in (0.0, 0.02, 0.04, 0.06)], (0, 0, 0), True
        )[0]
        rows = [r for r in rows if r["kind"] == "global"]
        self.assertEqual(rows[0]["status"], "MEASURED")
        self.assertTrue(all(r["reason"] == "EMPTY_OR_NONFINITE_PLAN" for r in rows[1:]))

    def test_local_staleness_and_alignment_are_explicit(self):
        metrics = NavigationMetrics(local_max_age=0.03)
        metrics.accepted("a", 0.0)
        metrics.plan("local", 1, 0, 0, [(0, 0), (1, 0)], "odom")
        metrics.result("a", 0.06, 5)
        truth = [(t, 0, 0, 0) for t in (0.0, 0.02, 0.04, 0.06)]
        summary, rows = metrics.evaluate("a", truth, (0, 0, 0), True)
        self.assertEqual(summary["nav2_status"], 5)
        local = [r for r in rows if r["kind"] == "local"]
        self.assertEqual(local[-1]["reason"], "STALE_LOCAL_PLAN")
        self.assertEqual(summary["speed"]["average_speed_mps"], 0.0)
        _, rows = metrics.evaluate("a", truth, None, False)
        self.assertTrue(all(r["status"] == "UNVERIFIED" for r in rows))

    def test_finalization_waits_for_truth_after_result(self):
        metrics = NavigationMetrics()
        metrics.accepted("a", 0.01)
        metrics.result("a", 0.05, 4)
        self.assertEqual(metrics.finalize([(0.0, 0, 0, 0), (0.04, 0.04, 0, 0)], None, False), [])
        truth = [(0.0, 0, 0, 0), (0.04, 0.04, 0, 0), (0.06, 0.06, 0, 0)]
        summary, _ = metrics.finalize(truth, None, False)[0]
        self.assertAlmostEqual(summary["speed"]["average_speed_mps"], 1.0)


if __name__ == "__main__":
    unittest.main()
