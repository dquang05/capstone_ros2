#!/usr/bin/env python3
"""Record a manual SLAM session, run stock keyboard teleop, save map on exit.

No autonomous motion. Use an interactive terminal; keep Terminal 1 alive until saved.
"""

import argparse
import gc
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import termios
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions
import rosbag2_py
import yaml
from rcl_interfaces.srv import ListParameters, GetParameters
from rclpy.parameter import parameter_value_to_python
from geometry_msgs.msg import Twist, TwistStamped, PoseStamped
from nav_msgs.msg import Odometry, OccupancyGrid, Path as RosPath
from sensor_msgs.msg import LaserScan, Imu
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener, TransformException
from slam_toolbox.srv import SerializePoseGraph
from ament_index_python.packages import get_package_share_directory

ROOT = Path(__file__).resolve().parents[2]


def stamp(s):
    return s.sec + s.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Recorder(Node):
    def __init__(self, directory):
        super().__init__(
            "slam_validation_recorder",
            parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)],
        )
        self.directory = directory
        self.writer = rosbag2_py.SequentialWriter()
        self.writer.open(
            rosbag2_py.StorageOptions(uri=str(directory / "bag"), storage_id="sqlite3"),
            rosbag2_py.ConverterOptions("", ""),
        )
        self.files = {}
        self.counts = {}
        self.fresh = {}
        self.frames = {}
        self.authorities = {}
        self.map = None
        self.clock = None
        self.first_clock = None
        self.last_gt = None
        self.gt_velocity = None
        self.limited_velocity = None
        self.distance = 0.0
        self.errors = []
        self.path = RosPath()
        self.path.header.frame_id = "map"
        self.path_pub = self.create_publisher(RosPath, "/slam_validation/path", 5)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, self)
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        specs = [
            ("/ground_truth/odom", Odometry),
            ("/wheel/odom", Odometry),
            ("/odometry/filtered", Odometry),
            ("/scan", LaserScan),
            ("/imu/data", Imu),
            ("/cmd_vel", Twist),
            ("/cmd_vel_limited", Twist),
            ("/wheel_limiter/command_stamped", TwistStamped),
            ("/clock", Clock),
            ("/tf", TFMessage),
            ("/tf_static", TFMessage),
            ("/map", OccupancyGrid),
        ]
        for topic, cls in specs:
            typename = cls.__module__.split(".")[0] + "/msg/" + cls.__name__
            self.writer.create_topic(
                rosbag2_py.TopicMetadata(
                    id=0, name=topic, type=typename, serialization_format="cdr"
                )
            )
            qos = qos_profile_sensor_data
            if topic in ("/map", "/tf_static"):
                qos = QoSProfile(
                    depth=10,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    reliability=ReliabilityPolicy.RELIABLE,
                )

            def receive(msg, info, topic=topic):
                self.receive(topic, msg, info)

            self.create_subscription(cls, topic, receive, qos)
        self.create_timer(0.1, self.sample_tf)

    def row(self, name, header, values):
        if name not in self.files:
            self.files[name] = (self.directory / (name + ".txt")).open("w")
            self.files[name].write("# " + header + "\n")
        self.files[name].write("\t".join(str(v) for v in values) + "\n")

    def receive(self, topic, msg, info):
        now = self.get_clock().now().nanoseconds
        self.writer.write(topic, serialize_message(msg), now)
        self.counts[topic] = self.counts.get(topic, 0) + 1
        self.fresh[topic] = time.monotonic()
        if isinstance(msg, Odometry):
            p, q, v = msg.pose.pose.position, msg.pose.pose.orientation, msg.twist.twist
            self.frames[topic] = [msg.header.frame_id, msg.child_frame_id]
            name = {
                "/ground_truth/odom": "ground_truth",
                "/wheel/odom": "wheel_odom",
                "/odometry/filtered": "ekf",
            }[topic]
            self.row(
                name,
                "stamp_s x_m y_m z_m qx qy qz qw yaw_rad vx_mps wz_radps",
                [
                    stamp(msg.header.stamp),
                    p.x,
                    p.y,
                    p.z,
                    q.x,
                    q.y,
                    q.z,
                    q.w,
                    yaw(q),
                    v.linear.x,
                    v.angular.z,
                ],
            )
            if topic == "/ground_truth/odom":
                if self.last_gt is not None:
                    self.distance += math.hypot(p.x - self.last_gt[0], p.y - self.last_gt[1])
                self.last_gt = (p.x, p.y)
                self.gt_velocity = (v.linear.x, v.angular.z)
        elif isinstance(msg, LaserScan):
            self.frames[topic] = msg.header.frame_id
            finite = [r for r in msg.ranges if math.isfinite(r)]
            self.row(
                "scan_summary",
                "stamp_s beams finite_returns range_min_m range_max_m nearest_finite_m",
                [
                    stamp(msg.header.stamp),
                    len(msg.ranges),
                    len(finite),
                    msg.range_min,
                    msg.range_max,
                    min(finite, default=float("nan")),
                ],
            )
        elif isinstance(msg, (Twist, TwistStamped)):
            v = msg if isinstance(msg, Twist) else msg.twist
            if topic == "/cmd_vel_limited":
                self.limited_velocity = (v.linear.x, v.angular.z)
            t = now * 1e-9 if isinstance(msg, Twist) else stamp(msg.header.stamp)
            self.row(
                topic.strip("/").replace("/", "_"),
                "stamp_s vx_mps vy_mps wz_radps",
                [t, v.linear.x, v.linear.y, v.angular.z],
            )
        elif isinstance(msg, Clock):
            self.clock = stamp(msg.clock)
            if self.first_clock is None:
                self.first_clock = self.clock
        elif isinstance(msg, TFMessage):
            # Jazzy rclpy MessageInfo on this installation has no publisher GID.
            # Keep edges and graph endpoints separately; do not invent per-message authority.
            gid = "unavailable_in_rclpy_message_info"
            authority = "see_tf_graph_endpoints"
            for tr in msg.transforms:
                edge = tr.header.frame_id + " -> " + tr.child_frame_id
                self.authorities.setdefault(edge, {})[gid] = authority
                t, q = tr.transform.translation, tr.transform.rotation
                self.row(
                    "tf",
                    "receive_sim_s stamp_s parent child x y z qx qy qz qw publisher_gid",
                    [
                        now * 1e-9,
                        stamp(tr.header.stamp),
                        tr.header.frame_id,
                        tr.child_frame_id,
                        t.x,
                        t.y,
                        t.z,
                        q.x,
                        q.y,
                        q.z,
                        q.w,
                        gid,
                    ],
                )
        elif isinstance(msg, OccupancyGrid):
            self.map = msg

    def sample_tf(self):
        if not self.buffer.can_transform("map", "base_footprint", Time()):
            return
        try:
            tr = self.buffer.lookup_transform("map", "base_footprint", Time())
            p, q = tr.transform.translation, tr.transform.rotation
            self.row(
                "slam_pose",
                "stamp_s x_map_m y_map_m z_m qx qy qz qw yaw_rad",
                [stamp(tr.header.stamp), p.x, p.y, p.z, q.x, q.y, q.z, q.w, yaw(q)],
            )
            self.counts["slam_pose"] = self.counts.get("slam_pose", 0) + 1
            pose = PoseStamped(header=tr.header)
            pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = p.x, p.y, p.z
            pose.pose.orientation = q
            self.path.header.stamp = tr.header.stamp
            self.path.poses.append(pose)
            self.path.poses = self.path.poses[-10000:]
            self.path_pub.publish(self.path)
        except TransformException:
            pass

    def ready(self):
        essential = [
            "/ground_truth/odom",
            "/wheel/odom",
            "/odometry/filtered",
            "/scan",
            "/imu/data",
            "/clock",
            "/map",
            "/cmd_vel_limited",
        ]
        fresh = all(
            time.monotonic() - self.fresh.get(t, 0) < (8 if t == "/map" else 3) for t in essential
        )
        chain = all(
            self.buffer.can_transform(a, b, Time())
            for a, b in [
                ("map", "odom"),
                ("odom", "base_footprint"),
                ("base_footprint", "base_link"),
                ("base_link", "laser_frame"),
                ("base_link", "imu_link"),
            ]
        )
        return fresh and chain

    def validate_authorities(self):
        expected = {"map -> odom": "/slam_toolbox", "odom -> base_footprint": "/ekf_filter_node"}
        for edge in expected:
            if edge not in self.authorities:
                raise RuntimeError("Missing TF edge: " + edge)
        endpoints = self.get_publishers_info_by_topic("/tf")
        names = [e.node_namespace.rstrip("/") + "/" + e.node_name for e in endpoints]
        allowed = {"/slam_toolbox", "/ekf_filter_node", "/robot_state_publisher"}
        if any(n not in allowed for n in names) or any(n not in names for n in expected.values()):
            raise RuntimeError("Unexpected or duplicate dynamic TF publishers: " + str(names))
        self.cmd_graph = {
            t: {
                "publishers": [e.node_name for e in self.get_publishers_info_by_topic(t)],
                "subscribers": [e.node_name for e in self.get_subscriptions_info_by_topic(t)],
            }
            for t in ["/cmd_vel", "/cmd_vel_limited"]
        }
        self.tf_graph = [
            {
                "node": e.node_namespace.rstrip("/") + "/" + e.node_name,
                "gid": bytes(e.endpoint_gid).hex(),
            }
            for e in endpoints
        ]
        nodes = [name for name, ns in self.get_node_names_and_namespaces()]
        if nodes.count("slam_toolbox") != 1 or nodes.count("ekf_filter_node") != 1:
            raise RuntimeError("Need exactly one SLAM node and one EKF node")
        if "amcl" in nodes or "controller_server" in nodes:
            raise RuntimeError("AMCL/Nav2 detected; use a separate manual mapping session")
        for topic in ["/cmd_vel", "/cmd_vel_limited"]:
            types = dict(self.get_topic_names_and_types()).get(topic, [])
            if types != ["geometry_msgs/msg/Twist"]:
                raise RuntimeError(f"{topic}: unexpected type {types}")

    def close(self):
        for f in self.files.values():
            f.flush()
            f.close()
        self.writer = None
        gc.collect()


def run_logged(directory, name, args, timeout=30, node=None):
    with (directory / name).open("w") as out:
        p = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=out, stderr=subprocess.STDOUT)
        try:
            deadline = time.monotonic() + timeout
            while p.poll() is None:
                if time.monotonic() > deadline:
                    raise subprocess.TimeoutExpired(args, timeout)
                if node is not None:
                    rclpy.spin_once(node, timeout_sec=0.05)
                else:
                    time.sleep(0.05)
            return p.returncode
        except BaseException:
            p.terminate()
            try:
                p.wait(timeout=5)
            except subprocess.TimeoutExpired:
                p.kill()
                p.wait()
            raise


def service_call(node, service_type, name, request, timeout=15):
    client = node.create_client(service_type, name)
    try:
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError("Service unavailable: " + name)
        future = client.call_async(request)
        deadline = time.monotonic() + timeout
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
        if not future.done():
            raise RuntimeError("Service timeout: " + name)
        return future.result()
    finally:
        node.destroy_client(client)


def snapshot_parameters(node, directory, name):
    response = service_call(
        node, ListParameters, "/" + name + "/list_parameters", ListParameters.Request(depth=0)
    )
    names = list(response.result.names)
    if not names:
        raise RuntimeError("Empty runtime parameter list: " + name)
    (directory / (name + "_parameter_names.json")).write_text(json.dumps(names, indent=2))
    params = {}
    unavailable = []
    # Small requests also expose partial/empty replies instead of silently writing {}.
    for key in names:
        response = service_call(
            node, GetParameters, "/" + name + "/get_parameters", GetParameters.Request(names=[key])
        )
        if len(response.values) != 1:
            unavailable.append(key)
            continue
        params[key] = parameter_value_to_python(response.values[0])
    (directory / (name + "_unreadable_parameters.json")).write_text(
        json.dumps(unavailable, indent=2)
    )
    (directory / (name + "_parameters.yaml")).write_text(
        yaml.safe_dump({"/" + name: {"ros__parameters": params}}, sort_keys=False)
    )
    if params.get("use_sim_time") is not True:
        raise RuntimeError("use_sim_time is not true: " + name)
    if name == "ekf_filter_node" and (
        params.get("publish_tf") is not True or params.get("imu0_config", [True] * 15)[5]
    ):
        raise RuntimeError("EKF must publish TF and disable direct yaw orientation fusion")
    if name == "slam_toolbox" and any(
        params.get(k) != v
        for k, v in {
            "mode": "mapping",
            "odom_frame": "odom",
            "map_frame": "map",
            "base_frame": "base_footprint",
            "scan_topic": "/scan",
        }.items()
    ):
        raise RuntimeError("Unexpected runtime SLAM frame/topic/mode configuration")
    return params


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.parse_args()
    if not sys.stdin.isatty():
        raise SystemExit("Run from an interactive terminal (teleop needs a TTY).")
    terminal_settings = termios.tcgetattr(sys.stdin.fileno())
    directory = ROOT / "benchmark/slam" / ("run_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    directory.mkdir(parents=True, exist_ok=False)
    metadata = {
        "status": "INCOMPLETE",
        "started_wall": datetime.now().isoformat(),
        "errors": [],
        "complete_means": "Essential recorded data and nonempty saved map/posegraph exist; not a map-quality or loop-closure verdict",
        "trajectory_rmse": "NOT COMPUTED: requires timestamp synchronization and declared world-map alignment",
        "loop_closure": "UNVERIFIED: returning near the start is insufficient evidence",
        "teleop": {
            "stamped": False,
            "speed": 0.15,
            "turn": 0.3,
            "repeat_rate": "not supported by installed package",
            "key_timeout": "not supported; existing limiter uses 0.5 simulation seconds",
        },
        "ros_domain_id": os.environ.get("ROS_DOMAIN_ID", "0"),
        "gz_partition": os.environ.get("GZ_PARTITION", "default"),
    }
    files = [ROOT / "src/amr_localization/config/ekf_no_yaw.yaml"]
    for package, relative in [
        ("amr_localization", "config/ekf.yaml"),
        ("amr_navigation", "config/slam_toolbox.yaml"),
        ("amr_gazebo", "launch/restaurant_main.launch.py"),
        ("amr_gazebo", "worlds/restaurant_blueprint.world"),
        ("amr_description", "urdf/lidar.xacro"),
    ]:
        files.append(Path(get_package_share_directory(package)) / relative)
    metadata["configuration"] = {str(p): hashlib.sha256(p.read_bytes()).hexdigest() for p in files}
    run_logged(directory, "git_status.txt", ["git", "-C", str(ROOT), "status", "--short"])
    # Catch SIGINT in parent without shutting down rclpy before saving map.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    child = None
    interrupted = False

    def on_signal(signum, frame):
        nonlocal interrupted
        interrupted = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    print("Output:", directory, flush=True)
    try:
        node = Recorder(directory)
        deadline = time.monotonic() + 90
        while not node.ready():
            if interrupted:
                raise RuntimeError("Interrupted during readiness")
            if time.monotonic() > deadline:
                raise RuntimeError(
                    "Readiness timeout: need fresh map/scan/odom/IMU/clock and full TF chain"
                )
            rclpy.spin_once(node, timeout_sec=0.1)
        node.validate_authorities()
        for name in ("slam_toolbox", "ekf_filter_node", "wheel_limiter"):
            snapshot_parameters(node, directory, name)
        metadata["teleop_start_sim_s"] = node.clock
        child = subprocess.Popen(
            [
                "ros2",
                "run",
                "teleop_twist_keyboard",
                "teleop_twist_keyboard",
                "--ros-args",
                "-p",
                "stamped:=false",
                "-p",
                "speed:=0.15",
                "-p",
                "turn:=0.3",
                "-p",
                "use_sim_time:=true",
                "-r",
                "cmd_vel:=/cmd_vel",
            ]
        )
        while child.poll() is None and not interrupted:
            rclpy.spin_once(node, timeout_sec=0.05)
            if not node.ready():
                raise RuntimeError("Essential data/TF lost; stopping session")
            node.validate_authorities()
        if child.poll() is None:
            child.terminate()
            child.wait(timeout=5)
        metadata["teleop_end_sim_s"] = node.clock
        metadata["manual_mapping_duration_sim_s"] = (
            None
            if node.clock is None or metadata["teleop_start_sim_s"] is None
            else node.clock - metadata["teleop_start_sim_s"]
        )
        metadata["teleop_returncode"] = child.returncode
        if child.returncode not in (0, -signal.SIGINT, -signal.SIGTERM):
            metadata["errors"].append("Teleop exited abnormally")
    except Exception as exc:
        metadata["errors"].append(str(exc))
        print("Session error:", exc, flush=True)
    finally:
        # Always stop through existing limiter, including exceptions and signals.
        if child is not None and child.poll() is None:
            child.terminate()
            try:
                child.wait(timeout=3)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()
        termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, terminal_settings)
        if node is not None:
            try:
                until = time.monotonic() + 15
                stop_start = time.monotonic()
                stop_confirmed = False
                next_zero = 0
                while time.monotonic() < until:
                    if time.monotonic() >= next_zero:
                        node.pub.publish(Twist())
                        next_zero = time.monotonic() + 0.1
                    rclpy.spin_once(node, timeout_sec=0.05)
                    if (
                        time.monotonic() - stop_start > 1
                        and node.limited_velocity is not None
                        and node.gt_velocity is not None
                        and max(abs(v) for v in node.limited_velocity) < 1e-4
                        and abs(node.gt_velocity[0]) < 0.01
                        and abs(node.gt_velocity[1]) < 0.02
                        and time.monotonic() - node.fresh.get("/ground_truth/odom", 0) < 1
                    ):
                        stop_confirmed = True
                        break
                metadata["stop_confirmed"] = stop_confirmed
                if not stop_confirmed:
                    metadata["errors"].append(
                        "Stop not confirmed within 15 wall seconds; zero command sent through limiter"
                    )
                # Keep recording through save so the final map and stop are retained.
                metadata["map_saver_returncode"] = run_logged(
                    directory,
                    "map_save.log",
                    [
                        "ros2",
                        "run",
                        "nav2_map_server",
                        "map_saver_cli",
                        "-f",
                        str(directory / "map"),
                        "--ros-args",
                        "-p",
                        "use_sim_time:=true",
                        "-p",
                        "save_map_timeout:=10.0",
                    ],
                    timeout=25,
                    node=node,
                )
                client = node.create_client(SerializePoseGraph, "/slam_toolbox/serialize_map")
                if not client.wait_for_service(timeout_sec=5):
                    raise RuntimeError("serialize_map service unavailable")
                request = SerializePoseGraph.Request(filename=str(directory / "graph"))
                future = client.call_async(request)
                deadline = time.monotonic() + 20
                while not future.done() and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.1)
                if not future.done():
                    raise RuntimeError("serialize_map service timeout")
                metadata["serialize_result"] = future.result().result
                node.validate_authorities()
            except Exception as exc:
                metadata["errors"].append("Finalization: " + str(exc))
            metadata.update(
                counts=node.counts,
                frames=node.frames,
                tf_edges=node.authorities,
                tf_graph_endpoints=getattr(node, "tf_graph", []),
                command_graph=getattr(node, "cmd_graph", {}),
                duration_sim_s=(
                    None
                    if node.clock is None or node.first_clock is None
                    else node.clock - node.first_clock
                ),
                ground_truth_distance_m=node.distance,
            )
            if node.map is not None:
                m = node.map
                occupied = sum(v >= 65 for v in m.data)
                free = sum(0 <= v <= 25 for v in m.data)
                unknown = sum(v < 0 for v in m.data)
                metadata["map"] = {
                    "width_pixels": m.info.width,
                    "height_pixels": m.info.height,
                    "resolution_m": m.info.resolution,
                    "width_m": m.info.width * m.info.resolution,
                    "height_m": m.info.height * m.info.resolution,
                    "occupied_ge65": occupied,
                    "free_le25": free,
                    "unknown_negative": unknown,
                    "intermediate_26_to64": len(m.data) - occupied - free - unknown,
                    "observed_fraction_of_exported_rectangle": (
                        (len(m.data) - unknown) / len(m.data) if m.data else 0
                    ),
                    "frame": m.header.frame_id,
                    "origin": {
                        "x": m.info.origin.position.x,
                        "y": m.info.origin.position.y,
                        "yaw": yaw(m.info.origin.orientation),
                    },
                }
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()
        essential = [
            "ground_truth",
            "wheel_odom",
            "ekf",
            "slam_pose",
            "scan_summary",
            "tf",
            "cmd_vel",
        ]
        outputs_ok = all(
            (directory / (n + ".txt")).exists() and (directory / (n + ".txt")).stat().st_size > 100
            for n in essential
        )
        map_ok = all(
            (directory / n).exists() and (directory / n).stat().st_size > 0
            for n in ["map.yaml", "map.pgm", "graph.posegraph", "graph.data", "bag/metadata.yaml"]
        )
        saved_image_nonempty = False
        try:
            from PIL import Image

            with Image.open(directory / "map.pgm") as image:
                saved_image_nonempty = image.width > 0 and image.height > 0
        except Exception as exc:
            metadata["errors"].append("Saved map image invalid: " + str(exc))
        nonempty_map = (
            node is not None
            and node.map is not None
            and node.map.info.width > 0
            and node.map.info.height > 0
            and any(v >= 0 for v in node.map.data)
        )
        if not nonempty_map:
            metadata["errors"].append(
                "Map empty or entirely unknown; saved files alone do not establish success"
            )
        if (
            outputs_ok
            and map_ok
            and saved_image_nonempty
            and nonempty_map
            and not metadata["errors"]
            and metadata.get("serialize_result") == 0
            and metadata.get("map_saver_returncode") == 0
        ):
            metadata["status"] = "COMPLETE"
        metadata["ended_wall"] = datetime.now().isoformat()
        (directory / "metadata.json").write_text(json.dumps(metadata, indent=2))
        (directory / "summary.txt").write_text(
            "SLAM manual mapping: "
            + metadata["status"]
            + "\n"
            + json.dumps(metadata, indent=2)
            + "\n"
        )
        print(metadata["status"], directory, flush=True)
    return 0 if metadata["status"] == "COMPLETE" else 1


if __name__ == "__main__":
    sys.exit(main())
