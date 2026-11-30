"""Exercise recorder callbacks with synthetic messages; no ROS graph or motion."""

import json
from pathlib import Path
import tempfile
from types import MethodType, SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as NavPath
from std_msgs.msg import String

from navigation_metrics import NavigationMetrics
from run_benchmark import Recorder
from run_benchmark import recording_qos, wait_navigation_ready
from rclpy.qos import DurabilityPolicy, ReliabilityPolicy
import run_benchmark


class RecorderTests(unittest.TestCase):
    def test_ready_data_waits_for_node_discovery(self):
        clock = [0.0]
        checks = []

        def graph_check():
            checks.append(clock[0])
            if clock[0] < 0.5:
                raise RuntimeError("Localization graph: amcl=0, ekf_filter_node=1")
            return {"valid": True}

        n = SimpleNamespace(
            ready=lambda: True,
            graph_check=graph_check,
            spin=lambda: clock.__setitem__(0, clock[0] + 0.25),
            event=lambda *args, **kwargs: None,
        )
        with patch.object(run_benchmark.time, "monotonic", side_effect=lambda: clock[0]):
            self.assertEqual(wait_navigation_ready(n, 3.0, lambda: False), {"valid": True})
        self.assertGreaterEqual(clock[0], 1.5)
        self.assertGreater(len(checks), 2)

    def test_persistent_duplicate_keeps_details_on_timeout(self):
        clock = [0.0]

        def graph_check():
            raise RuntimeError(
                "Localization graph: amcl=2, ekf_filter_node=1; discovered_nodes=[amcl, amcl]"
            )

        n = SimpleNamespace(
            ready=lambda: True,
            graph_check=graph_check,
            spin=lambda: clock.__setitem__(0, clock[0] + 0.25),
            event=lambda *args, **kwargs: None,
        )
        with patch.object(run_benchmark.time, "monotonic", side_effect=lambda: clock[0]):
            with self.assertRaisesRegex(RuntimeError, "timeout.*amcl=2"):
                wait_navigation_ready(n, 1.0, lambda: False)

    def test_navigation_receives_retained_amcl_pose_without_changing_kidnapped_qos(self):
        qos = recording_qos("/amcl_pose", navigation=True)
        self.assertEqual(qos.durability, DurabilityPolicy.TRANSIENT_LOCAL)
        self.assertEqual(qos.reliability, ReliabilityPolicy.RELIABLE)
        self.assertEqual(recording_qos("/amcl_pose").durability, DurabilityPolicy.VOLATILE)
        self.assertEqual(
            recording_qos("/scan", navigation=True).durability, DurabilityPolicy.VOLATILE
        )

    def test_navigation_lifecycle_never_sends_motion_or_cancellation(self):
        def forbidden(*args, **kwargs):
            raise AssertionError("Navigation recorder attempted a control operation")

        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for file in (
                "src/amr_gazebo/worlds/restaurant_blueprint.world",
                "src/amr_navigation/maps/restaurant_main.pgm",
                "src/amr_navigation/maps/restaurant_main.yaml",
            ):
                path = root / file
                path.parent.mkdir(parents=True, exist_ok=True)
                path.write_text("synthetic test input")
            clock = [0.0]
            n = SimpleNamespace(
                ready=lambda: True,
                graph_check=lambda: {},
                parameters=lambda: {},
                spin=lambda: clock.__setitem__(0, clock[0] + 0.5),
                event=lambda *args, **kwargs: None,
                service=forbidden,
                stop=forbidden,
                pub=SimpleNamespace(publish=forbidden),
                close=lambda: np.empty((0, 3)),
                navigation_metrics=NavigationMetrics(),
                nav_results=[{"uuid": "finished"}],
                errors=[],
                counts={},
                gt=[],
                survey=None,
                survey_error=None,
                fixed=None,
                alignment_basis="unverified",
                plan_count=0,
                large_changes=0,
                turn=0,
                destroy_node=lambda: None,
            )
            with (
                patch.object(run_benchmark, "ROOT", root),
                patch.object(run_benchmark, "Recorder", return_value=n),
                patch.object(run_benchmark.rclpy, "init"),
                patch.object(run_benchmark.rclpy, "try_shutdown"),
                patch.object(run_benchmark.signal, "signal"),
                patch.object(run_benchmark.time, "monotonic", side_effect=lambda: clock[0]),
                patch("sys.argv", ["run_benchmark.py", "navigation", "--duration", ".1"]),
            ):
                self.assertEqual(run_benchmark.main(), 0)

    def recorder(self, directory):
        n = SimpleNamespace(
            directory=Path(directory),
            writer=SimpleNamespace(write=lambda *args: None),
            counts={},
            fresh={},
            latest={},
            gt=[],
            errors=[],
            events=[],
            nav_results=[],
            feedback={},
            goal_starts={},
            requested_goals={},
            previous_plan=None,
            plan_count=0,
            local_plan_count=0,
            large_changes=0,
            files={},
            fixed=(0, 0, 0),
            survey=True,
            args=SimpleNamespace(path_threshold=0.3),
            navigation_metrics=NavigationMetrics(),
            now=lambda: self.clock,
            row=lambda name, header, values: self.rows.append((name, values)),
        )
        n.path_in_map = MethodType(Recorder.path_in_map, n)
        n.save_navigation_metrics = MethodType(Recorder.save_navigation_metrics, n)
        n.event = MethodType(Recorder.event, n)
        return n

    def test_callbacks_write_separate_missions_and_plan_versions(self):
        self.clock, self.rows = 0.0, []
        with tempfile.TemporaryDirectory() as directory:
            n = self.recorder(directory)

            def event(kind, uid, **values):
                payload = dict(kind=kind, uuid=uid, sim_s=self.clock, **values)
                Recorder.receive(n, "/benchmark/action_events", String(data=json.dumps(payload)))

            def gt(t, x):
                self.clock = t
                m = Odometry()
                m.header.stamp.sec = int(t)
                m.header.stamp.nanosec = round((t - int(t)) * 1e9)
                m.header.frame_id, m.child_frame_id = "world", "base_footprint"
                m.pose.pose.position.x = x
                m.pose.pose.position.y = 1.0
                m.pose.pose.orientation.w = 1.0
                Recorder.receive(n, "/ground_truth/odom", m)

            def plan(y, topic="/plan"):
                p = NavPath()
                p.header.frame_id = "map"
                for x in (0.0, 10.0):
                    point = PoseStamped()
                    point.pose.position.x, point.pose.position.y = x, y
                    p.poses.append(point)
                Recorder.receive(n, topic, p)

            gt(0.0, 0.0)
            event("accepted", "a")
            plan(0.0)
            plan(1.0, "/local_plan")
            gt(0.02, 0.002)
            plan(1.0)
            gt(0.04, 0.004)
            self.clock = 0.05
            event("result", "a", status=4)
            gt(0.06, 0.006)
            first = n.navigation_metrics.summaries["a"]
            self.assertAlmostEqual(first["speed"]["average_speed_mps"], 0.1)
            self.assertEqual(
                [p["plan_id"] for p in first["plans"] if p["kind"] == "global"], [1, 2]
            )
            gt(1.0, 0.006)  # idle gap must not contaminate mission b
            event("accepted", "b")
            plan(1.0)
            gt(1.02, 0.010)
            gt(1.04, 0.014)
            self.clock = 1.05
            event("result", "b", status=4)
            gt(1.06, 0.018)
            payload = json.loads((Path(directory) / "navigation_missions.json").read_text())
            self.assertEqual([m["uuid"] for m in payload["missions"]], ["a", "b"])
            self.assertAlmostEqual(payload["missions"][1]["speed"]["average_speed_mps"], 0.2)
            tracking = [
                v
                for name, v in self.rows
                if name == "tracking_error" and v[0] == "a" and v[1] == "global"
            ]
            self.assertEqual([r[3] for r in tracking], [1, 2, 2])
            self.assertEqual([r[6] for r in tracking], [1.0, 0.0, 0.0])
            events = [
                json.loads(line)
                for line in (Path(directory) / "events.jsonl").read_text().splitlines()
            ]
            updates = [e for e in events if e["kind"] == "tracking_plan_update"]
            self.assertEqual(
                [e["plan_kind"] for e in updates], ["global", "local", "global", "global"]
            )
            self.assertEqual([e["uuid"] for e in updates], ["a", "a", "a", "b"])

    def test_non_map_plan_uses_timestamped_tf_and_missing_tf_is_explicit(self):
        self.clock, self.rows = 2.0, []
        with tempfile.TemporaryDirectory() as directory:
            n = self.recorder(directory)
            p = NavPath()
            p.header.frame_id = "odom"
            p.header.stamp.sec = 2
            point = PoseStamped()
            point.pose.position.x = 1.0
            p.poses.append(point)
            calls = []
            tr = SimpleNamespace(
                transform=SimpleNamespace(
                    translation=SimpleNamespace(x=3.0, y=4.0),
                    rotation=SimpleNamespace(w=1.0, x=0.0, y=0.0, z=0.0),
                )
            )
            n.buffer = SimpleNamespace(
                lookup_transform=lambda target, source, stamp: calls.append(stamp.nanoseconds)
                or tr
            )
            points, reason = n.path_in_map(p)
            self.assertEqual(points, [(4.0, 4.0)])
            self.assertIsNone(reason)
            self.assertEqual(calls, [2_000_000_000])
            n.buffer = SimpleNamespace(
                lookup_transform=lambda *args: (_ for _ in ()).throw(RuntimeError())
            )
            self.assertEqual(n.path_in_map(p)[1], "PLAN_TF_UNAVAILABLE_AT_STAMP")


if __name__ == "__main__":
    unittest.main()
