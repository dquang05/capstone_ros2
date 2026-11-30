"""ROS imports needed, but no ROS node or simulator is started by these tests."""

import unittest
import time
from types import SimpleNamespace
from run_kidnapped import evaluate, KidnapRecorder, collect_validation_window


class EvaluationTests(unittest.TestCase):
    def node(self, wrong=False):
        gt = [(i / 50.0, 0.0, 0.0, 0.0) for i in range(801)]
        am = [(i * 0.5, 1.0 if wrong else 0.0, 0.0, 0.0) for i in range(29)]
        return SimpleNamespace(
            survey={"status": "GEOMETRY_VALIDATED"},
            gt=gt,
            amcl=am,
            fixed=(0, 0, 0),
            row=lambda *args: None,
        )

    def test_false_convergence_is_failure(self):
        self.assertEqual(evaluate(self.node(True), 6.0, 0.0, 5.0)["status"], "FAILURE")

    def test_confirmed_accuracy(self):
        self.assertEqual(evaluate(self.node(), 6.0, 0.0, 5.0)["status"], "SUCCESS")

    def test_missing_survey_or_gt_is_unverified(self):
        n = self.node()
        n.survey = None
        self.assertEqual(evaluate(n, 6.0, 0.0, 5.0)["status"], "UNVERIFIED")
        n = self.node()
        n.gt = []
        self.assertEqual(evaluate(n, 6.0, 0.0, 5.0)["status"], "UNVERIFIED")

    def test_robot_readiness_has_no_truth_dependency(self):
        n = SimpleNamespace(
            field=True,
            latest={"/amcl_pose": True},
            fresh={s: time.monotonic() for s in ["/scan", "/odometry/filtered", "/clock"]},
            buffer=SimpleNamespace(can_transform=lambda *args: True),
        )
        self.assertTrue(KidnapRecorder.ready(n))


class RecoveryGateTests(unittest.TestCase):
    def test_duplicate_recovery_writers_stop_output(self):
        from runtime import Runtime
        from geometry_msgs.msg import Twist

        sent = []
        cmd = Twist()
        cmd.angular.z = 0.2
        n = SimpleNamespace(
            recovery=True,
            rec=(cmd, time.monotonic()),
            nav=(cmd, time.monotonic()),
            get_name=lambda: "benchmark_runtime",
            output=SimpleNamespace(publish=sent.append),
            get_publishers_info_by_topic=lambda topic: (
                [SimpleNamespace(node_name="benchmark_runtime")]
                if topic.endswith("owned_cmd_vel")
                else [object(), object()]
            ),
        )
        Runtime.tick(n)
        self.assertEqual(sent[-1].angular.z, 0.0)
        n.recovery = False
        Runtime.tick(n)
        self.assertEqual(sent[-1].angular.z, 0.2)


class StationaryValidationTests(unittest.TestCase):
    def fixture(self, x=0.0, yaw=0.0):
        return SimpleNamespace(
            survey=True,
            gt=[(i * 0.02, 0.0, 0.0, 0.0) for i in range(801)],
            amcl=[(i * 0.6, x, 0.0, yaw) for i in range(24)],
            fixed=(0, 0, 0),
            row=lambda *args: None,
        )

    def test_50mm_is_not_accepted(self):
        self.assertEqual(evaluate(self.fixture(0.05), 6.0, 0.0, 5.0, 12.0)["status"], "FAILURE")

    def test_below_50mm_and_5deg_passes(self):
        n = self.fixture(0.049, 0.08)
        self.assertEqual(evaluate(n, 6.0, 0.0, 5.0, 12.0)["status"], "SUCCESS")

    def test_just_over_five_degrees_fails(self):
        import math

        self.assertEqual(
            evaluate(self.fixture(0.0, math.radians(5.01)), 6.0, 0.0, 5.0, 12.0)["status"],
            "FAILURE",
        )

    def test_previous_4point2_window_is_explicitly_insufficient(self):
        n = self.fixture()
        n.amcl = [(6.0 + 0.6 * i, 0.0, 0.0, 0.0) for i in range(8)]
        self.assertEqual(evaluate(n, 6.0, 0.0, 5.0)["reason"], "POST_STOP_WINDOW_TOO_SHORT")

    def test_pre_stop_rows_cannot_make_success(self):
        n = self.fixture()
        n.amcl = [(i * 0.6, 0.0, 0.0, 0.0) for i in range(10)]
        self.assertEqual(evaluate(n, 6.0, 0.0, 5.0)["reason"], "NO_POST_STOP_AMCL_SAMPLES")

    def test_missing_gt_has_specific_reason(self):
        n = self.fixture()
        n.gt = []
        self.assertEqual(
            evaluate(n, 6.0, 0.0, 5.0, 12.0)["reason"], "MISSING_TIMESTAMP_COMPATIBLE_GT"
        )

    def test_collection_waits_for_full_span_with_sparse_amcl_without_gt(self):
        class Fake:
            def __init__(self):
                self.t = 6.0
                self.amcl = []
                self.robot_invalid = None
                self.last_clock_advance = time.monotonic()
                self.calls = 0
                self.zero_count = 0

            def now(self):
                return self.t

            def zero(self):
                self.zero_count += 1

            def stopped(self):
                return True

            def service(self, *args, **kwargs):
                self.calls += 1

            def spin(self, *args):
                self.t += 0.1
                self.last_clock_advance = time.monotonic()
                if not self.amcl or self.t - self.amcl[-1][0] >= 0.6:
                    self.amcl.append((self.t, 0.0, 0.0, 0.0))

        n = Fake()
        end = collect_validation_window(n, 6.0, 5.0, lambda: None)
        self.assertGreaterEqual(end - n.amcl[0][0], 5.0)
        self.assertGreater(n.calls, 5)
        self.assertGreater(n.zero_count, 5)

    def test_collection_detects_motion(self):
        n = SimpleNamespace(
            now=lambda: 6.0,
            robot_invalid=None,
            last_clock_advance=time.monotonic(),
            zero=lambda: None,
            spin=lambda *a: None,
            stopped=lambda: False,
        )
        with self.assertRaisesRegex(RuntimeError, "remain stopped"):
            collect_validation_window(n, 6.0, 5.0, lambda: None)


if __name__ == "__main__":
    unittest.main()
