#!/usr/bin/env python3
"""Two-terminal AMCL/Nav2 benchmark. No automatic navigation goals or teleport."""

import argparse
from collections import deque
from datetime import datetime
import gc
import hashlib
import json
import math
from pathlib import Path
import select
import signal
import sys
import time
import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
from rclpy.serialization import serialize_message
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path as NavPath, OccupancyGrid
from sensor_msgs.msg import LaserScan, Imu
from nav2_msgs.msg import ParticleCloud, BehaviorTreeLog
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatusArray
from action_msgs.srv import CancelGoal
from std_srvs.srv import SetBool, Empty
from std_msgs.msg import String
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener
from rcl_interfaces.srv import ListParameters, GetParameters
from rclpy.parameter import parameter_value_to_python
from metrics import wrap, transform, alignment, path_change
from goal_accuracy import load_survey, score_goal
from navigation_metrics import NavigationMetrics

ROOT = Path(__file__).resolve().parents[2]


def recording_qos(topic, navigation=False):
    # AMCL Jazzy retains its last pose; a late volatile subscriber misses it
    # while the robot is stationary. Match that publisher without resetting it.
    retained_pose = navigation and topic == "/amcl_pose"
    if topic in ["/tf_static", "/map"] or topic.endswith("/status") or retained_pose:
        return QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
    return qos_profile_sensor_data


def stamp(s):
    return s.sec + s.nanosec * 1e-9


def pose(p):
    q = p.orientation
    return (
        p.position.x,
        p.position.y,
        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
    )


def wait_navigation_ready(node, deadline, interrupted, stable_seconds=1.0):
    """Wait for both message readiness and a stable discovered ROS graph."""
    stable_since = None
    next_report = 0.0
    last_reason = "No graph observation yet"
    while not interrupted():
        now = time.monotonic()
        if now > deadline:
            raise RuntimeError("Navigation readiness timeout: " + last_reason)
        graph = None
        if node.ready():
            try:
                graph = node.graph_check()
            except RuntimeError as exc:
                last_reason = str(exc)
        else:
            last_reason = ", ".join(node.readiness_issues())
        if graph is not None:
            if stable_since is None:
                stable_since = now
            if now - stable_since >= stable_seconds:
                return graph
            last_reason = "data/TF available; waiting for ROS graph to remain stable"
        else:
            stable_since = None
        if now >= next_report:
            print("WAITING: " + last_reason, flush=True)
            node.event("navigation_readiness_wait", reason=last_reason)
            next_report = now + 5.0
        node.spin()
    raise RuntimeError("Interrupted before navigation readiness")


class Recorder(Node):
    """Capture ROS data and observer-only navigation metrics for a benchmark session."""

    def __init__(self, args, directory):
        super().__init__(
            "unified_benchmark",
            parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)],
        )
        import rosbag2_py

        self.args = args
        self.directory = directory
        self.files = {}
        self.counts = {}
        self.fresh = {}
        self.latest = {}
        self.gt = []
        self.amcl = []
        self.errors = []
        self.events = []
        self.nav_results = []
        self.feedback = {}
        self.goal_starts = {}
        self.requested_goals = {}
        self.previous_plan = None
        self.plan_count = 0
        self.large_changes = 0
        self.fixed = tuple(args.world_to_map) if args.world_to_map else None
        self.survey = None
        self.survey_error = None
        if self.fixed is None and not args.align_initial_pose:
            try:
                self.survey = load_survey(
                    getattr(
                        args,
                        "alignment_file",
                        ROOT / "scripts/navigation_validation/world_to_map.json",
                    ),
                    ROOT,
                )
                self.fixed = tuple(self.survey["world_to_map"])
            except (ValueError, OSError, KeyError) as exc:
                self.survey_error = str(exc)
        self.alignment_basis = (
            "geometry wall survey, hash checked"
            if self.survey
            else "explicit fixed world_to_map" if self.fixed else "UNVERIFIED"
        )
        self.navigation_metrics = (
            NavigationMetrics(
                getattr(args, "goal_max_gap", 0.10), getattr(args, "local_plan_max_age", 0.5)
            )
            if getattr(args, "mode", None) == "navigation"
            else None
        )
        self.local_plan_count = 0
        self.internal = deque()
        self.validated = deque()
        self.last_tf = None
        self.turn = 0.0
        self.last_yaw = None
        self.kidnapped = False
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(
            rosbag2_py.StorageOptions(uri=str(directory / "bag"), storage_id="sqlite3"),
            rosbag2_py.ConverterOptions("", ""),
        )
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = (
            None
            if self.navigation_metrics is not None
            else self.create_publisher(Twist, "/benchmark/recovery_cmd_vel", 10)
        )
        specs = [
            ("/ground_truth/odom", Odometry),
            ("/wheel/odom", Odometry),
            ("/odometry/filtered", Odometry),
            ("/amcl_pose", PoseWithCovarianceStamped),
            ("/initialpose", PoseWithCovarianceStamped),
            ("/benchmark/goal", PoseStamped),
            ("/goal_pose", PoseStamped),
            ("/plan", NavPath),
            ("/local_plan", NavPath),
            ("/particle_cloud", ParticleCloud),
            ("/scan", LaserScan),
            ("/imu/data", Imu),
            ("/clock", Clock),
            ("/tf", TFMessage),
            ("/tf_static", TFMessage),
            ("/map", OccupancyGrid),
            ("/global_costmap/costmap", OccupancyGrid),
            ("/local_costmap/costmap", OccupancyGrid),
            ("/cmd_vel", Twist),
            ("/benchmark/owned_cmd_vel", Twist),
            ("/cmd_vel_limited", Twist),
            ("/benchmark/nav_cmd_vel", Twist),
            ("/benchmark/recovery_cmd_vel", Twist),
            ("/benchmark/action_events", String),
            ("/behavior_tree_log", BehaviorTreeLog),
            ("/navigate_to_pose/_action/status", GoalStatusArray),
            ("/benchmark/navigate_to_pose/_action/status", GoalStatusArray),
        ]
        for topic, cls in specs:
            typ = cls.__module__.split(".")[0] + "/msg/" + cls.__name__
            self.writer.create_topic(
                rosbag2_py.TopicMetadata(id=0, name=topic, type=typ, serialization_format="cdr")
            )
            qos = recording_qos(topic, navigation=self.navigation_metrics is not None)

            def receive(m, topic=topic):
                self.receive(topic, m)

            self.create_subscription(cls, topic, receive, qos)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def row(self, name, header, data):
        if name not in self.files:
            self.files[name] = (self.directory / (name + ".txt")).open("w")
            self.files[name].write("# " + header + "\n")
        self.files[name].write("\t".join(map(str, data)) + "\n")

    def event(self, kind, **data):
        data.update(kind=kind, sim_s=self.now(), wall_monotonic_s=time.monotonic())
        self.events.append(data)
        with (self.directory / "events.jsonl").open("a") as f:
            f.write(json.dumps(data) + "\n")
        self.row("events", "sim_s kind details_json", [self.now(), kind, json.dumps(data)])

    def receive(self, topic, m):
        self.writer.write(topic, serialize_message(m), int(self.now() * 1e9))
        self.counts[topic] = self.counts.get(topic, 0) + 1
        self.fresh[topic] = time.monotonic()
        self.latest[topic] = m
        name = topic.strip("/").replace("/", "_")
        if isinstance(m, Odometry):
            p = pose(m.pose.pose)
            t = stamp(m.header.stamp)
            self.row(
                name,
                "stamp_s x_m y_m yaw_rad vx_mps wz_radps frame child",
                [
                    t,
                    *p,
                    m.twist.twist.linear.x,
                    m.twist.twist.angular.z,
                    m.header.frame_id,
                    m.child_frame_id,
                ],
            )
            if topic == "/ground_truth/odom":
                if m.header.frame_id != "world" or m.child_frame_id != "base_footprint":
                    self.errors.append("Ground truth must be world -> base_footprint")
                    return
                if self.gt and (
                    math.hypot(p[0] - self.gt[-1][1], p[1] - self.gt[-1][2]) > 0.25
                    or abs(wrap(p[2] - self.gt[-1][3])) > 0.5
                ):
                    self.event(
                        "ground_truth_discontinuity",
                        stamp_s=t,
                        pose=p,
                        cause="UNVERIFIED; correlate manual kidnapping marker",
                    )
                self.gt.append((t, *p))
                self.save_navigation_metrics()
            if topic == "/odometry/filtered":
                if self.last_yaw is not None:
                    self.turn += abs(wrap(p[2] - self.last_yaw))
                self.last_yaw = p[2]
        elif isinstance(m, PoseWithCovarianceStamped):
            p = pose(m.pose.pose)
            t = stamp(m.header.stamp)
            c = m.pose.covariance
            self.row(
                name,
                "stamp_s x_m y_m yaw_rad cov_xx_m2 cov_yy_m2 cov_yawyaw_rad2 frame",
                [t, *p, c[0], c[7], c[35], m.header.frame_id],
            )
            if topic == "/initialpose" and self.kidnapped:
                self.errors.append("initialpose injected after kidnapping: invalid experiment")
            if topic == "/initialpose" and self.args.align_initial_pose and self.fixed is None:
                if self.gt and abs(self.gt[-1][0] - t) < 0.15 and m.header.frame_id == "map":
                    g = self.latest["/ground_truth/odom"].twist.twist
                    if abs(g.linear.x) < 0.01 and abs(g.angular.z) < 0.02:
                        self.fixed = alignment(self.gt[-1][1:], p)
                        self.alignment_basis = "one stationary user initialpose + timestamp-near GT; fixed thereafter, not trajectory-fitted"
                        self.event(
                            "alignment", world_to_map=self.fixed, basis=self.alignment_basis
                        )
            if topic == "/amcl_pose":
                if m.header.frame_id != "map":
                    self.errors.append("AMCL frame not map")
                self.amcl.append((t, *p))
                try:
                    tr = self.buffer.lookup_transform("map", "odom", Time())
                    q = tr.transform.rotation
                    a = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                    self.internal.append(
                        (
                            t,
                            tr.transform.translation.x,
                            tr.transform.translation.y,
                            a,
                            c[0],
                            c[7],
                            c[35],
                        )
                    )
                except Exception:
                    pass
        elif isinstance(m, NavPath):
            receipt = self.now()
            data = [(p.pose.position.x, p.pose.position.y) for p in m.poses]
            if topic == "/plan":
                self.plan_count += 1
                idx = self.plan_count
                for i, (x, y) in enumerate(data):
                    self.row(
                        "plans",
                        "receipt_sim_s plan_id index x_m y_m stamp_s frame",
                        [self.now(), idx, i, x, y, stamp(m.header.stamp), m.header.frame_id],
                    )
                metric = (
                    path_change(self.previous_plan[1], data)
                    if self.previous_plan and self.previous_plan[2] == m.header.frame_id
                    else None
                )
                large = metric is not None and metric >= self.args.path_threshold
                if large:
                    self.large_changes += 1
                self.event(
                    "planner_output",
                    plan_id=idx,
                    previous_id=self.previous_plan[0] if self.previous_plan else None,
                    d95_m=metric,
                    significant=large,
                    cause="UNVERIFIED; obstacle markers are operator annotations",
                )
                if len(data) > 1:
                    self.previous_plan = (idx, data, m.header.frame_id)
            else:
                self.local_plan_count += 1
                idx = self.local_plan_count
                if self.navigation_metrics is not None:
                    for i, (x, y) in enumerate(data):
                        self.row(
                            "local_plans",
                            "receipt_sim_s plan_id index x_m y_m stamp_s frame",
                            [receipt, idx, i, x, y, stamp(m.header.stamp), m.header.frame_id],
                        )
            if self.navigation_metrics is not None:
                points, reason = self.path_in_map(m)
                kind = "global" if topic == "/plan" else "local"
                update = self.navigation_metrics.plan(
                    kind, idx, receipt, stamp(m.header.stamp), points, m.header.frame_id, reason
                )
                self.event(
                    "tracking_plan_update",
                    plan_kind=kind,
                    **{k: v for k, v in update.items() if k not in ("points_map", "kind")},
                )
                for i, (x, y) in enumerate(points):
                    self.row(
                        "plan_points_map",
                        "uuid kind plan_id receipt_sim_s index x_map_m y_map_m",
                        [update["uuid"], kind, idx, receipt, i, x, y],
                    )
        elif isinstance(m, PoseStamped):
            self.row(
                name,
                "receipt_sim_s stamp_s x_m y_m yaw_rad frame",
                [self.now(), stamp(m.header.stamp), *pose(m.pose), m.header.frame_id],
            )
        elif isinstance(m, Twist):
            self.row(name, "receipt_sim_s vx_mps wz_radps", [self.now(), m.linear.x, m.angular.z])
        elif isinstance(m, LaserScan):
            finite = [x for x in m.ranges if math.isfinite(x)]
            self.row(
                "scan",
                "stamp_s beams finite nearest_m",
                [
                    stamp(m.header.stamp),
                    len(m.ranges),
                    len(finite),
                    min(finite, default=float("nan")),
                ],
            )
        elif isinstance(m, ParticleCloud):
            self.row("particles", "stamp_s count", [stamp(m.header.stamp), len(m.particles)])
        elif isinstance(m, String):
            data = json.loads(m.data)
            self.event("action", data=data)
            uid = data.get("uuid")
            if data.get("kind") == "accepted":
                self.goal_starts[uid] = data["sim_s"]
                self.requested_goals[uid] = data.get("requested_goal")
                if self.navigation_metrics is not None:
                    self.navigation_metrics.accepted(
                        uid, data["sim_s"], data.get("requested_goal")
                    )
                    # Compare planner changes only inside a single mission.
                    self.previous_plan = None
            if data.get("kind") == "feedback":
                self.feedback[uid] = data
            if data.get("kind") == "result":
                data["last_feedback"] = self.feedback.get(uid)
                data["elapsed_sim_s"] = (
                    data["sim_s"] - self.goal_starts[uid] if uid in self.goal_starts else None
                )
                data["requested_goal"] = self.requested_goals.get(uid)
                self.nav_results.append(data)
                if self.navigation_metrics is not None:
                    self.navigation_metrics.result(
                        uid, data["sim_s"], data["status"], data.get("error_code", 0)
                    )
                    self.save_navigation_metrics()
            if data.get("kind") == "proxy_error" and self.navigation_metrics is not None:
                self.navigation_metrics.result(uid, data["sim_s"], 6, 1)
                self.save_navigation_metrics()
        elif isinstance(m, GoalStatusArray):
            for s in m.status_list:
                self.row(
                    "action_status",
                    "receipt_sim_s action uuid status",
                    [self.now(), topic, bytes(s.goal_info.goal_id.uuid).hex(), s.status],
                )
        elif isinstance(m, BehaviorTreeLog):
            for e in m.event_log:
                self.row(
                    "bt_events",
                    "stamp_s node previous current",
                    [stamp(e.timestamp), e.node_name, e.previous_status, e.current_status],
                )
        elif isinstance(m, TFMessage):
            for tr in m.transforms:
                v, q = tr.transform.translation, tr.transform.rotation
                self.row(
                    "tf",
                    "receipt_sim_s stamp_s parent child x y z qx qy qz qw",
                    [
                        self.now(),
                        stamp(tr.header.stamp),
                        tr.header.frame_id,
                        tr.child_frame_id,
                        v.x,
                        v.y,
                        v.z,
                        q.x,
                        q.y,
                        q.z,
                        q.w,
                    ],
                )

    def path_in_map(self, msg):
        """Freeze a path into map at its source stamp; never use a later TF."""
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        if not points or not np.all(np.isfinite(points)):
            return [], "EMPTY_OR_NONFINITE_PLAN"
        if not msg.header.frame_id:
            return [], "MISSING_PLAN_FRAME"
        if any(p.header.frame_id and p.header.frame_id != msg.header.frame_id for p in msg.poses):
            return [], "MIXED_PLAN_FRAMES"
        if msg.header.frame_id == "map":
            return points, None
        if stamp(msg.header.stamp) <= 0:
            return [], "UNSTAMPED_NON_MAP_PLAN"
        try:
            tr = self.buffer.lookup_transform(
                "map", msg.header.frame_id, Time.from_msg(msg.header.stamp)
            )
            q = tr.transform.rotation
            angle = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            tf = (tr.transform.translation.x, tr.transform.translation.y, angle)
            return [transform((x, y, 0), tf)[:2] for x, y in points], None
        except Exception:
            return [], "PLAN_TF_UNAVAILABLE_AT_STAMP"

    def save_navigation_metrics(self, force=False):
        if self.navigation_metrics is None:
            return
        completed = self.navigation_metrics.finalize(self.gt, self.fixed, bool(self.survey), force)
        for summary, rows in completed:
            for row in rows:
                self.row(
                    "tracking_error",
                    "uuid kind stamp_s plan_id plan_receipt_sim_s plan_source_stamp_s cross_track_m heading_error_rad status reason",
                    [
                        row[k]
                        for k in (
                            "uuid",
                            "kind",
                            "stamp_s",
                            "plan_id",
                            "plan_receipt_sim_s",
                            "plan_source_stamp_s",
                            "cross_track_m",
                            "heading_error_rad",
                            "status",
                            "reason",
                        )
                    ],
                )
            speed = summary["speed"]
            self.row(
                "mission_summary",
                "uuid nav2_status start_sim_s end_sim_s duration_sim_s distance_m average_speed_mps speed_status reason global_rmse_m local_rmse_m",
                [
                    summary["uuid"],
                    summary["nav2_status"],
                    summary["start_sim_s"],
                    summary["end_sim_s"],
                    speed.get("duration_sim_s"),
                    speed.get("distance_m"),
                    speed.get("average_speed_mps"),
                    speed["status"],
                    speed.get("reason"),
                    summary.get("global_tracking", {}).get("rmse_m"),
                    summary.get("local_tracking", {}).get("rmse_m"),
                ],
            )
            value = speed.get("average_speed_mps")
            text = (
                f"{value:.4f} m/s"
                if value is not None
                else "UNVERIFIED: " + str(speed.get("reason"))
            )
            print(
                f"NAVIGATION mission {summary['uuid']} status={summary['nav2_status']} average_speed={text}",
                flush=True,
            )
        if completed:
            payload = {
                "speed_definition": "ground-truth travelled XY distance / accepted-to-result simulation duration; includes stops, excludes inter-goal idle",
                "tracking_definition": "GT in surveyed map frame to newest received plan for that UUID; segment distance and tangent heading; no future plan reuse",
                "local_plan_note": "instantaneous geometric consistency, not timed DWB rollout prediction accuracy",
                "plan_assignment": "active proxy goal at plan receipt; Path has no goal UUID; late/unattributed messages remain explicit",
                "local_plan_max_age_s": self.navigation_metrics.local_max_age,
                "missions": list(self.navigation_metrics.summaries.values()),
            }
            (self.directory / "navigation_missions.json").write_text(
                json.dumps(payload, indent=2) + "\n"
            )
            for handle in self.files.values():
                handle.flush()

    def spin(self, seconds=0.05):
        rclpy.spin_once(self, timeout_sec=seconds)

    def service(self, typ, name, request, timeout=15):
        c = self.create_client(typ, name)
        try:
            if not c.wait_for_service(timeout_sec=timeout):
                raise RuntimeError("Service unavailable: " + name)
            f = c.call_async(request)
            until = time.monotonic() + timeout
            while not f.done() and time.monotonic() < until:
                self.spin()
            if not f.done():
                raise RuntimeError("Service timeout: " + name)
            return f.result()
        finally:
            self.destroy_client(c)

    def parameters(self):
        snapshots = {}
        for name in [
            "amcl",
            "ekf_filter_node",
            "controller_server",
            "planner_server",
            "collision_monitor",
        ]:
            names = self.service(
                ListParameters, "/" + name + "/list_parameters", ListParameters.Request(depth=0)
            ).result.names
            params = {}
            for key in names:
                values = self.service(
                    GetParameters,
                    "/" + name + "/get_parameters",
                    GetParameters.Request(names=[key]),
                ).values
                if values:
                    params[key] = parameter_value_to_python(values[0])
            snapshots[name] = params
            (self.directory / "runtime_parameters.yaml").write_text(yaml.safe_dump(snapshots))
        (self.directory / "runtime_parameters.yaml").write_text(yaml.safe_dump(snapshots))
        if any(p.get("use_sim_time") is not True for p in snapshots.values()):
            raise RuntimeError("use_sim_time not true")
        if snapshots["ekf_filter_node"].get("imu0_config", [True] * 15)[5]:
            raise RuntimeError("Direct EKF yaw fusion enabled")
        return snapshots

    def ready(self):
        return (
            "/amcl_pose" in self.latest
            and all(
                time.monotonic() - self.fresh.get(t, 0) < 2
                for t in ["/scan", "/ground_truth/odom", "/odometry/filtered", "/clock"]
            )
            and all(
                self.buffer.can_transform(a, b, Time())
                for a, b in [
                    ("map", "odom"),
                    ("odom", "base_footprint"),
                    ("base_link", "laser_frame"),
                ]
            )
        )

    def readiness_issues(self):
        issues = [] if "/amcl_pose" in self.latest else ["missing /amcl_pose"]
        for topic in ["/scan", "/ground_truth/odom", "/odometry/filtered", "/clock"]:
            if time.monotonic() - self.fresh.get(topic, 0) >= 2:
                issues.append("missing/stale " + topic)
        for target, source in [
            ("map", "odom"),
            ("odom", "base_footprint"),
            ("base_link", "laser_frame"),
        ]:
            if not self.buffer.can_transform(target, source, Time()):
                issues.append("missing TF " + target + " <- " + source)
        return issues

    def graph_check(self):
        nodes = [n for n, ns in self.get_node_names_and_namespaces()]
        if (
            "slam_toolbox" in nodes
            or nodes.count("amcl") != 1
            or nodes.count("ekf_filter_node") != 1
        ):
            if self.navigation_metrics is not None:
                raise RuntimeError(
                    f"Localization graph: amcl={nodes.count('amcl')}, "
                    f"ekf_filter_node={nodes.count('ekf_filter_node')}, "
                    f"slam_toolbox={nodes.count('slam_toolbox')}; discovered_nodes={sorted(nodes)}"
                )
            raise RuntimeError("Duplicate/missing localization or SLAM active")
        tf_nodes = [p.node_name for p in self.get_publishers_info_by_topic("/tf")]
        if set(tf_nodes) - {"amcl", "ekf_filter_node", "robot_state_publisher"}:
            raise RuntimeError("Unexpected dynamic TF publisher")
        pubs = self.get_publishers_info_by_topic("/benchmark/owned_cmd_vel")
        if len(pubs) != 1 or pubs[0].node_name != "benchmark_runtime":
            raise RuntimeError("Competing owned command publishers")
        types = dict(self.get_topic_names_and_types())
        if types.get("/benchmark/owned_cmd_vel") != ["geometry_msgs/msg/Twist"]:
            raise RuntimeError("Command type mismatch")
        return {
            t: [p.node_name for p in self.get_publishers_info_by_topic(t)]
            for t in ["/benchmark/owned_cmd_vel", "/tf", "/benchmark/nav_cmd_vel"]
        }

    def stop(self):
        until = time.monotonic() + 4
        next_pub = 0
        while time.monotonic() < until:
            if time.monotonic() > next_pub:
                self.pub.publish(Twist())
                next_pub = time.monotonic() + 0.1
            self.spin()

    def internal_converged(self):
        now = self.now()
        while self.internal and now - self.internal[0][0] > self.args.hold + 1:
            self.internal.popleft()
        if (
            len(self.internal) < 3
            or now - self.internal[-1][0] > 2
            or self.internal[-1][0] - self.internal[0][0] < self.args.hold
        ):
            return False
        a = np.array(self.internal)
        return bool(
            np.all(np.isfinite(a))
            and np.all(a[:, 4:] >= 0)
            and np.max(np.linalg.norm(a[:, 1:3] - a[0, 1:3], axis=1)) < 0.1
            and max(abs(wrap(v - a[0, 3])) for v in a[:, 3]) < math.radians(5)
            and np.all(a[:, 4:6] < 0.0625)
            and np.all(a[:, 6] < math.radians(10) ** 2)
        )

    def localization_errors(self):
        if self.fixed is None or len(self.gt) < 2 or not self.amcl:
            return np.empty((0, 3))
        g = np.array(self.gt)
        order = np.argsort(g[:, 0])
        g = g[order]
        a = np.array(self.amcl)
        # Interpolate only with bracketing samples; reject gaps >0.2 s (teleport separately excluded).
        rows = []
        for t, x, y, th in a:
            i = np.searchsorted(g[:, 0], t)
            if i == 0 or i >= len(g) or g[i, 0] - g[i - 1, 0] > 0.2:
                continue
            # Never interpolate across a teleport discontinuity.
            if np.linalg.norm(g[i, 1:3] - g[i - 1, 1:3]) > 0.25:
                continue
            fraction = (t - g[i - 1, 0]) / (g[i, 0] - g[i - 1, 0]) if g[i, 0] > g[i - 1, 0] else 0
            p = (
                g[i - 1, 1:]
                + fraction * np.r_[g[i, 1:3] - g[i - 1, 1:3], wrap(g[i, 3] - g[i - 1, 3])]
            )
            tx, ty, ta = transform(p, self.fixed)
            rows.append((t, math.hypot(x - tx, y - ty), wrap(th - ta)))
        return np.array(rows).reshape(-1, 3)

    def close(self):
        self.save_navigation_metrics(force=True)
        scores = [
            score_goal(
                r, self.gt, self.fixed, bool(self.survey), getattr(self.args, "goal_max_gap", 0.10)
            )
            for r in self.nav_results
        ]
        for result, scored in zip(self.nav_results, scores):
            result["goal_accuracy"] = scored
            fields = [scored["uuid"], scored["result_sim_s"]]
            fields += (
                scored.get("goal_map", [float("nan")] * 3)
                + scored.get("gt_world", [float("nan")] * 3)
                + scored.get("gt_map", [float("nan")] * 3)
            )
            fields += [
                scored.get(k, float("nan"))
                for k in ["dx_m", "dy_m", "position_error_m", "yaw_error_rad", "abs_yaw_error_deg"]
            ]
            fields += [scored["accuracy_status"], scored.get("reason")]
            self.row(
                "goal_accuracy",
                "uuid result_sim_s goal_x_m goal_y_m goal_yaw_rad gt_world_x_m gt_world_y_m gt_world_yaw_rad gt_map_x_m gt_map_y_m gt_map_yaw_rad dx_m dy_m position_error_m yaw_error_rad abs_yaw_error_deg accuracy_status reason",
                fields,
            )
        (self.directory / "goal_accuracy.json").write_text(
            json.dumps(
                {
                    "alignment_verified": bool(self.survey),
                    "survey": self.survey,
                    "survey_error": self.survey_error,
                    "measurement": "physical GT error to requested goal at action result simulation time, not estimated-pose tolerance",
                    "goals": scores,
                },
                indent=2,
            )
        )
        errors = self.localization_errors()
        for row in errors:
            self.row("localization_error", "stamp_s position_m yaw_rad", row)
        for f in self.files.values():
            f.close()
        self.writer = None
        gc.collect()
        return errors


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mode", choices=["navigation", "kidnapped"])
    p.add_argument(
        "--alignment-file",
        type=Path,
        default=ROOT / "scripts/navigation_validation/world_to_map.json",
    )
    p.add_argument(
        "--goal-max-gap", type=float, default=0.10, help="Maximum bracketing GT gap in seconds"
    )
    p.add_argument(
        "--local-plan-max-age",
        type=float,
        default=0.5,
        help="Navigation only: flag local paths older than this receipt age (simulation seconds)",
    )
    p.add_argument("--world-to-map", nargs=3, type=float, metavar=("X", "Y", "YAW"))
    p.add_argument(
        "--align-initial-pose",
        action="store_true",
        help="Latch fixed evaluation alignment from one stationary RViz initialpose; never sent back to localization",
    )
    p.add_argument(
        "--duration", type=float, default=0, help="Recording wall seconds, 0 until q/Ctrl+C"
    )
    p.add_argument("--path-threshold", type=float, default=0.30)
    p.add_argument("--hold", type=float, default=5.0)
    p.add_argument("--recovery-timeout", type=float, default=120.0)
    p.add_argument("--max-turns", type=float, default=2.0)
    p.add_argument(
        "--rotation-clearance-confirmed",
        action="store_true",
        help="Operator checked full swept circle is free after manual teleport",
    )
    args = p.parse_args()
    if args.goal_max_gap <= 0:
        p.error("goal-max-gap must be positive")
    if not math.isfinite(args.local_plan_max_age) or args.local_plan_max_age <= 0:
        p.error("local-plan-max-age must be finite and positive")
    if (
        args.path_threshold <= 0
        or args.hold < 1
        or not 0 < args.recovery_timeout <= 180
        or not 0 < args.max_turns <= 3
    ):
        p.error("Invalid safety/metric thresholds")
    d = ROOT / "benchmark" / args.mode / ("run_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    d.mkdir(parents=True)
    metadata = {
        "status": "INCOMPLETE",
        "arguments": {k: str(v) if isinstance(v, Path) else v for k, v in vars(args).items()},
        "errors": [],
        "world": str(ROOT / "src/amr_gazebo/worlds/restaurant_blueprint.world"),
        "map": str(ROOT / "src/amr_navigation/maps/restaurant_main.yaml"),
    }
    metadata["input_hashes"] = {
        str(f.relative_to(ROOT)): hashlib.sha256(f.read_bytes()).hexdigest()
        for f in [
            ROOT / "src/amr_gazebo/worlds/restaurant_blueprint.world",
            ROOT / "src/amr_navigation/maps/restaurant_main.pgm",
            ROOT / "src/amr_navigation/maps/restaurant_main.yaml",
        ]
    }
    stop = False

    def interrupt(*_):
        nonlocal stop
        stop = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    n = None
    owned = False
    print("Recording:", d, flush=True)
    try:
        n = Recorder(args, d)
        start = time.monotonic()
        deadline = start + 120
        # A late subscriber can miss the startup AMCL pose while the robot is stationary.
        # Ask AMCL to process the next scan; this neither sets a pose nor moves the robot.
        if args.mode == "kidnapped":
            try:
                n.service(Empty, "/request_nomotion_update", Empty.Request(), timeout=5)
            except RuntimeError as exc:
                n.event("initial_observation_request_unavailable", reason=str(exc))
        print(
            "Waiting for AMCL/TF (auto-init by default; 2D Pose Estimate if manual mode). "
            "o TEXT=obstacle marker, q=finish recording."
            + (
                " k=after manual teleport."
                if args.mode == "kidnapped"
                else " Navigation recorder only observes; it does not start, cancel or stop the robot."
            ),
            flush=True,
        )
        if args.mode == "navigation":
            metadata["graph"] = wait_navigation_ready(n, deadline, lambda: stop)
        else:
            while not n.ready() and not stop:
                n.spin()
                if time.monotonic() > deadline:
                    raise RuntimeError(
                        "Readiness timeout: initialpose, sensors, TF or clock missing"
                    )
            if stop:
                raise RuntimeError("Interrupted before readiness")
            metadata["graph"] = n.graph_check()
        metadata["parameters"] = n.parameters()
        print("READY: recording active; runtime parameters saved.", flush=True)
        if args.mode == "kidnapped":
            if not args.rotation_clearance_confirmed:
                raise RuntimeError("Need operator confirmation of free full rotation envelope")
            if n.fixed is None:
                raise RuntimeError(
                    "No independent map/world alignment; cannot confirm relocalization"
                )
            n.service(SetBool, "/benchmark/recovery_mode", SetBool.Request(data=True))
            owned = True
            n.service(CancelGoal, "/navigate_to_pose/_action/cancel_goal", CancelGoal.Request())
            n.stop()
            print(
                "GATE HELD. Stop/verify no motion; manually move robot in Gazebo to a collision-free location. Type k AFTER placement. No initialpose after kidnapping.",
                flush=True,
            )
        recovery = None
        internal_time = None
        next_recovery_command = 0
        while not stop:
            n.spin()
            n.graph_check()
            if n.errors:
                raise RuntimeError(n.errors[-1])
            if not n.ready():
                raise RuntimeError("Essential data or TF lost while recording")
            if args.duration and time.monotonic() - start >= args.duration:
                break
            line = ""
            if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline().strip()
            if line == "q":
                break
            if line.startswith("o"):
                n.event(
                    "obstacle_operator_marker", note=line[1:].strip(), verified_in_simulator=False
                )
            if line == "k" and args.mode == "kidnapped" and recovery is None:
                n.kidnapped = True
                n.event("kidnapped_operator_marker")
                metadata["kidnapped_sim_s"] = n.now()
                n.stop()
                if not n.ready():
                    raise RuntimeError("Sensors/TF not valid after manual teleport")
                # A native uniform distribution over map free cells, without giving AMCL the new pose.
                n.service(Empty, "/reinitialize_global_localization", Empty.Request())
                recovery = (time.monotonic(), n.now())
                n.turn = 0
                n.last_yaw = None
                n.internal.clear()
                metadata["recovery_start_sim_s"] = n.now()
                n.event("global_localization_requested")
            if recovery:
                scan = n.latest.get("/scan")
                finite = [v for v in scan.ranges if math.isfinite(v)] if scan else []
                if not n.ready() or len(finite) < 20 or min(finite) < 0.65:
                    raise RuntimeError(
                        "Recovery stopped: stale data, insufficient finite scan or obstacle within 0.65 m"
                    )
                if (
                    n.now() - recovery[1] > args.recovery_timeout
                    or time.monotonic() - recovery[0] > 2 * args.recovery_timeout
                    or n.turn > args.max_turns * 2 * math.pi
                ):
                    metadata["status"] = "FAILURE"
                    metadata["reason"] = "Recovery timeout/turn limit"
                    break
                # Control termination uses internal localization stability, not ground truth.
                if n.internal_converged():
                    internal_time = n.now()
                    metadata["internal_convergence_sim_s"] = internal_time
                    n.stop()
                    e = n.localization_errors()
                    window = e[e[:, 0] >= internal_time - args.hold] if len(e) else e
                    accurate = (
                        len(window) >= 3
                        and window[-1, 0] - window[0, 0] >= args.hold - 0.5
                        and np.all(window[:, 1] <= 0.25)
                        and np.all(abs(window[:, 2]) <= math.radians(10))
                    )
                    metadata["status"] = "SUCCESS" if accurate else "FAILURE"
                    metadata["reason"] = (
                        "Internal convergence independently accurate"
                        if accurate
                        else "Internal convergence not confirmed accurate by GT (possibly false convergence or insufficient data)"
                    )
                    break
                if time.monotonic() >= next_recovery_command:
                    cmd = Twist()
                    cmd.angular.z = 0.2
                    n.pub.publish(cmd)
                    next_recovery_command = time.monotonic() + 0.1
        if args.mode == "navigation":
            active = any(g.get("end") is None for g in n.navigation_metrics.goals.values())
            metadata["status"] = (
                "COMPLETE" if n.nav_results and n.ready() and not active else "INCOMPLETE"
            )
            metadata["reason"] = (
                "Session data recorded; action outcomes listed separately"
                if n.nav_results
                else "No proxied navigation action result observed"
            )
    except Exception as exc:
        metadata["errors"].append(str(exc))
        print("Stopped:", exc, flush=True)
    finally:
        if n is not None:
            if args.mode == "kidnapped":
                try:
                    n.service(
                        SetBool, "/benchmark/recovery_mode", SetBool.Request(data=True), timeout=3
                    )
                    n.service(
                        CancelGoal,
                        "/navigate_to_pose/_action/cancel_goal",
                        CancelGoal.Request(),
                        timeout=3,
                    )
                    n.stop()
                except Exception as exc:
                    metadata["errors"].append("Stop/gate: " + str(exc))
            err = n.close()
            metadata["alignment_survey"] = n.survey
            metadata["alignment_survey_error"] = n.survey_error
            metadata.update(
                counts=n.counts,
                alignment=n.fixed,
                alignment_basis=n.alignment_basis,
                planner_outputs=n.plan_count,
                significant_path_changes=n.large_changes,
                goal_results=n.nav_results,
                total_rotation_rad=n.turn,
            )
            if n.navigation_metrics is not None:
                metadata["navigation_missions"] = list(n.navigation_metrics.summaries.values())
            if len(err):
                metadata.update(
                    position_rmse_m=float(np.sqrt(np.mean(err[:, 1] ** 2))),
                    yaw_rmse_rad=float(np.sqrt(np.mean(err[:, 2] ** 2))),
                )
            else:
                metadata["localization_accuracy"] = (
                    "UNVERIFIED: missing alignment or timestamp-compatible data"
                )
            if n.gt:
                g = np.array(n.gt)
                ds = np.linalg.norm(np.diff(g[:, 1:3], axis=0), axis=1)
                metadata["distance_m_excluding_jumps_over_025m"] = float(ds[ds < 0.25].sum())
                metadata["duration_sim_s"] = float(g[-1, 0] - g[0, 0])
            metadata["errors"] += n.errors
            n.destroy_node()
        if metadata.get("recovery_start_sim_s") is not None and n is not None:
            metadata["recovery_elapsed_sim_s"] = (
                n.gt[-1][0] if n.gt else metadata["recovery_start_sim_s"]
            ) - metadata["recovery_start_sim_s"]
        if metadata["errors"]:
            metadata["status"] = "INCOMPLETE"
        (d / "metadata.json").write_text(json.dumps(metadata, indent=2))
        (d / "summary.txt").write_text(json.dumps(metadata, indent=2))
        rclpy.try_shutdown()
        print(metadata["status"], d, flush=True)
    return 0 if metadata["status"] in ("SUCCESS", "COMPLETE") else 1


if __name__ == "__main__":
    sys.exit(main())
