#!/usr/bin/env python3
"""One-process simulation-only EKF figure-eight capture and analysis."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET
from datetime import datetime
import numpy as np
import yaml
from analysis import evaluate

ROOT = Path(__file__).resolve().parents[2]
NAMES = {
    "/ground_truth/odom": "ground_truth",
    "/wheel/odom": "wheel_odom",
    "/odometry/filtered": "ekf_odom",
    "/imu/data": "imu",
    "/wheel_limiter/command_stamped": "command",
}
POSE_HEADER = ["time_s", "x_m", "y_m", "yaw_rad", "vx_mps", "wz_radps"]
ALIGN_HEADER = [
    "time_s",
    "elapsed_s",
    "gt_distance_m",
    "gt_x_m",
    "gt_y_m",
    "gt_yaw_rad",
    "wheel_x_m",
    "wheel_y_m",
    "wheel_yaw_rad",
    "ekf_x_m",
    "ekf_y_m",
    "ekf_yaw_rad",
    "wheel_position_error_m",
    "ekf_position_error_m",
    "wheel_yaw_error_rad",
    "ekf_yaw_error_rad",
]


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


def world_obstacles(world_type="test"):
    filename = "restaurant_blueprint.world" if world_type == "main" else "restaurant.world"
    world = ET.parse(ROOT / "src/amr_gazebo/worlds" / filename).getroot()
    out = []
    for model in world.findall(".//world/model"):
        if model.find("pose") is not None:
            raise ValueError("world model transforms unsupported; refusing motion")
        for link in model.findall("link"):
            if link.find("pose") is not None:
                raise ValueError("world link transforms unsupported; refusing motion")
            for collision in link.findall("collision"):
                pose = list(map(float, (collision.findtext("pose") or "0 0 0 0 0 0").split()))
                if pose[3:5] != [0.0, 0.0]:
                    raise ValueError("tilted obstacle unsupported; refusing motion")
                geo = collision.find("geometry")
                box = geo.find("box/size")
                cyl = geo.find("cylinder")
                if box is not None:
                    sx, sy, sz = map(float, box.text.split())
                elif cyl is not None:
                    sx = sy = 2 * float(cyl.findtext("radius"))
                    sz = float(cyl.findtext("length"))
                elif geo.find("plane") is not None:
                    continue
                else:
                    raise ValueError("unsupported collision geometry; refusing motion")
                if pose[2] + sz / 2 >= 0.027 and pose[2] - sz / 2 <= 1.2:
                    out.append((pose, sx, sy))
    if not out:
        raise ValueError("no obstacle geometry")
    return out


def clearance(obs, x, y):
    result = float("inf")
    for p, sx, sy in obs:
        dx = x - p[0]
        dy = y - p[1]
        c = math.cos(p[5])
        s = math.sin(p[5])
        xx = c * dx + s * dy
        yy = -s * dx + c * dy
        result = min(result, math.hypot(max(abs(xx) - sx / 2, 0), max(abs(yy) - sy / 2, 0)))
    return result


def check_path(obs, x, y, heading, v, w):
    # Ideal path is only a conservative precheck; actual pose is monitored too.
    minimum = float("inf")
    dt = 0.02
    for direction in (1, -1):
        for _ in range(math.ceil((2 * math.pi / abs(w)) / dt)):
            minimum = min(minimum, clearance(obs, x, y))
            x += v * math.cos(heading) * dt
            y += v * math.sin(heading) * dt
            heading += direction * w * dt
    return minimum


def main():
    ap = argparse.ArgumentParser(
        description="EKF figure-eight: capture and analyze an existing Gazebo world (main or test)"
    )
    ap.add_argument(
        "--compare-no-yaw",
        action="store_true",
        help="parallel isolated baseline/no-yaw comparison",
    )
    ap.add_argument("--world", choices=["main", "test"], default="main")
    ap.add_argument("--speed", type=float, default=0.04)
    ap.add_argument("--yaw-rate", type=float, default=0.5)
    ap.add_argument("--ready-timeout", type=float, default=30.0)
    ap.add_argument("--output-root", type=Path, default=ROOT / "benchmark/ekf")
    args = ap.parse_args()
    if not (
        0 < args.speed <= 0.1
        and 0 < args.yaw_rate <= 0.5
        and args.speed + 0.275 * args.yaw_rate <= 1
    ):
        ap.error("require 0<speed<=0.1 and 0<yaw-rate<=0.5")
    try:
        import rclpy
        from rclpy.signals import SignalHandlerOptions
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        from geometry_msgs.msg import Twist, TwistStamped
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, LaserScan, JointState
    except ImportError as exc:
        print("ROS dependencies unavailable:", exc, file=sys.stderr)
        return 2
    try:
        obs = world_obstacles(args.world)
    except Exception as exc:
        print("Safety geometry error:", exc, file=sys.stderr)
        return 2
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    baseline_topic = (
        "/benchmark_baseline/odometry" if args.compare_no_yaw else "/odometry/filtered"
    )
    names = dict(NAMES)
    if args.compare_no_yaw:
        names[baseline_topic] = names.pop("/odometry/filtered")

    class Capture(Node):
        def __init__(self):
            super().__init__("ekf_validation_capture")
            self.clock = None
            self.clock_wall = 0
            self.latest = {}
            self.wall = {}
            self.files = {}
            self.writers = {}
            self.rows = {}
            self.frames = {}
            self.scan = None
            self.subs = []
            self.run_start = None
            self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
            self.subs.append(self.create_subscription(Clock, "/clock", self.on_clock, 10))
            for topic, typ in [
                ("/ground_truth/odom", Odometry),
                ("/wheel/odom", Odometry),
                (baseline_topic, Odometry),
                ("/imu/data", Imu),
                ("/wheel_limiter/command_stamped", TwistStamped),
                ("/scan", LaserScan),
            ]:
                self.subs.append(
                    self.create_subscription(
                        typ, topic, lambda m, t=topic: self.on_data(t, m), qos_profile_sensor_data
                    )
                )

        def on_clock(self, m):
            self.clock = m.clock.sec + m.clock.nanosec * 1e-9
            self.clock_wall = time.monotonic()

        def on_data(self, t, m):
            self.latest[t] = m
            self.wall[t] = time.monotonic()
            if t == "/scan":
                vals = [
                    v
                    for i, v in enumerate(m.ranges)
                    if abs(m.angle_min + i * m.angle_increment) < 0.35
                    and math.isfinite(v)
                    and m.range_min < v < m.range_max
                ]
                self.scan = min(vals) if vals else None
                return
            if self.run_start is None:
                return
            st = stamp(m)
            name = names[t]
            self.frames[name] = {
                "frame_id": m.header.frame_id,
                "child_frame_id": getattr(m, "child_frame_id", ""),
            }
            if name in ("ground_truth", "wheel_odom", "ekf_odom"):
                p = m.pose.pose.position
                z = [
                    st,
                    p.x,
                    p.y,
                    yaw(m.pose.pose.orientation),
                    m.twist.twist.linear.x,
                    m.twist.twist.angular.z,
                ]
                self.rows.setdefault(name, []).append(z)
            elif name == "imu":
                z = [
                    st,
                    m.angular_velocity.x,
                    m.angular_velocity.y,
                    m.angular_velocity.z,
                    m.linear_acceleration.x,
                    m.linear_acceleration.y,
                    m.linear_acceleration.z,
                    *m.orientation_covariance,
                    *m.angular_velocity_covariance,
                    *m.linear_acceleration_covariance,
                ]
            else:
                z = [st, m.twist.linear.x, m.twist.angular.z]
            if name == "imu" and args.compare_no_yaw:
                z.extend(
                    [
                        m.orientation.x,
                        m.orientation.y,
                        m.orientation.z,
                        m.orientation.w,
                        yaw(m.orientation),
                    ]
                )
            self.writers[name].writerow(z)
            self.files[name].flush()

        def publish(self, v, w):
            m = Twist()
            m.linear.x = v
            m.angular.z = w
            self.pub.publish(m)

    node = Capture()
    result = None
    status = "INCOMPLETE"
    reason = "not started"
    metrics = {}
    alignment = {}
    startwall = time.monotonic()
    lastclock = None
    lastprogress = startwall
    comparison = None
    try:
        if args.compare_no_yaw:
            from comparison import Comparison

            comparison = Comparison(node, ROOT, Odometry, JointState)
        required = list(names) + ["/scan"]
        while time.monotonic() - startwall < args.ready_timeout:
            rclpy.spin_once(node, timeout_sec=0.05)
            now = time.monotonic()
            if node.clock is not None and node.clock != lastclock:
                lastclock = node.clock
                lastprogress = now
            comparison_ready = comparison.ready() if comparison else True
            fresh = all(t in node.latest and now - node.wall[t] < 1 for t in required)
            if node.clock and fresh and now - lastprogress < 1 and comparison_ready:
                g = node.latest["/ground_truth/odom"]
                w = node.latest["/wheel/odom"]
                e = node.latest[baseline_topic]
                if (g.header.frame_id, w.header.frame_id, e.header.frame_id) != (
                    "world",
                    "odom",
                    "odom",
                ):
                    raise RuntimeError("unexpected pose frames")
                if any(m.child_frame_id != "base_footprint" for m in (g, w, e)):
                    raise RuntimeError("unexpected child frame")
                q = g.pose.pose.position
                h = yaw(g.pose.pose.orientation)
                spawn = (8.85, -3.80, 3.14159) if args.world == "main" else (2.6, 3.5, -1.5708)
                if (
                    math.hypot(q.x - spawn[0], q.y - spawn[1]) > 0.15
                    or abs(math.atan2(math.sin(h - spawn[2]), math.cos(h - spawn[2]))) > 0.15
                ):
                    raise RuntimeError("unexpected world spawn; refusing motion")
                available = check_path(obs, q.x, q.y, h, args.speed, args.yaw_rate)
                if available < 0.4243 + 0.15:
                    raise RuntimeError(f"planned path clearance {available:.3f} m insufficient")
                if node.scan is None or node.scan < 0.5:
                    raise RuntimeError("front scan unavailable or clearance < 0.5 m")
                break
        else:
            raise RuntimeError("missing/frozen clock or required topic; no motion")
        args.output_root.mkdir(parents=True, exist_ok=True)
        prefix = ("no_yaw_run_" if comparison else "run_") + datetime.now().strftime(
            "%Y%m%d_%H%M%S"
        )
        result = args.output_root / prefix
        for i in range(1000):
            candidate = result if not i else args.output_root / (prefix + f"_{i:03d}")
            try:
                candidate.mkdir()
                result = candidate
                break
            except FileExistsError:
                continue
        else:
            raise RuntimeError("cannot allocate unique result directory")
        headers = {
            "ground_truth": POSE_HEADER,
            "wheel_odom": POSE_HEADER,
            "ekf_odom": POSE_HEADER,
            "imu": ["time_s", "wx_radps", "wy_radps", "wz_radps", "ax_mps2", "ay_mps2", "az_mps2"]
            + [
                f"{n}_cov_{i}"
                for n in ("orientation", "angular_velocity", "linear_acceleration")
                for i in range(9)
            ],
            "command": ["time_s", "v_mps", "omega_radps"],
        }
        if comparison:
            headers["imu"].extend(["qx", "qy", "qz", "qw", "yaw_rad"])
            comparison.open(result)
        for n, hdr in headers.items():
            f = (result / (n + ".txt")).open("w", encoding="utf-8", newline="")
            node.files[n] = f
            writer = csv.writer(f, delimiter="\t")
            writer.writerow(hdr)
            node.writers[n] = writer
        node.run_start = node.clock
        clock0 = node.clock
        period = 2 * math.pi / args.yaw_rate
        lastprogress = time.monotonic()
        lastclock = clock0
        lastpublish = 0
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            now = time.monotonic()
            c = node.clock
            if c is None:
                raise RuntimeError("clock missing")
            if c < lastclock:
                raise RuntimeError("simulation clock reversed")
            if c > lastclock:
                lastclock = c
                lastprogress = now
            if now - lastprogress > 2:
                raise RuntimeError("simulation clock paused or stopped")
            if comparison and (
                now - comparison.last_wall > 1
                or comparison.last_frame != ("odom", "base_footprint")
            ):
                raise RuntimeError("no-yaw filter stale or invalid frame")
            if any(now - node.wall.get(t, 0) > 1 for t in required):
                raise RuntimeError("required topic stale")
            g = node.latest["/ground_truth/odom"]
            pos = g.pose.pose.position
            if clearance(obs, pos.x, pos.y) < 0.4243 + 0.12:
                raise RuntimeError("actual obstacle clearance unsafe")
            if node.scan is None or node.scan < 0.35:
                raise RuntimeError("front scan unsafe/unavailable")
            elapsed = c - clock0
            if elapsed >= 2 * period:
                samples = np.asarray(node.rows.get("ground_truth", []), dtype=float)
                if len(samples) < 10:
                    raise RuntimeError("insufficient actual ground truth during trajectory")
                first = samples[(samples[:, 0] >= clock0) & (samples[:, 0] < clock0 + period)]
                second = samples[
                    (samples[:, 0] >= clock0 + period) & (samples[:, 0] < clock0 + 2 * period)
                ]
                if min(len(first), len(second)) < 10:
                    raise RuntimeError("insufficient samples in each turn")
                changes = [
                    float(np.unwrap(part[:, 3])[-1] - np.unwrap(part[:, 3])[0])
                    for part in (first, second)
                ]
                if changes[0] < 0.25 or changes[1] > -0.25:
                    raise RuntimeError("ground truth did not show both turn directions")
                status = "COMPLETE"
                reason = "command sequence completed; both turn directions observed"
                break
            if now - lastpublish > 0.05:
                node.publish(args.speed, args.yaw_rate if elapsed < period else -args.yaw_rate)
                lastpublish = now
    except KeyboardInterrupt:
        reason = "interrupted by Ctrl+C"
    except Exception as exc:
        reason = str(exc)
        print("INCOMPLETE:", reason, file=sys.stderr)
    finally:
        # Limiter applies its normal deceleration. Publish zeros repeatedly while spinning.
        end = time.monotonic() + 1.5
        while time.monotonic() < end and rclpy.ok():
            node.publish(0.0, 0.0)
            rclpy.spin_once(node, timeout_sec=0.05)
        if result:
            for f in node.files.values():
                f.close()
            try:
                m, metrics, alignment = evaluate(
                    *(node.rows.get(n, []) for n in ("ground_truth", "wheel_odom", "ekf_odom"))
                )
                with (result / "trajectory_aligned.txt").open(
                    "w", newline="", encoding="utf-8"
                ) as f:
                    wr = csv.writer(f, delimiter="\t")
                    wr.writerow(ALIGN_HEADER)
                    wr.writerows(m.tolist())
                with (result / "errors.txt").open("w", newline="", encoding="utf-8") as f:
                    wr = csv.writer(f, delimiter="\t")
                    wr.writerow(
                        [
                            "time_s",
                            "elapsed_s",
                            "distance_m",
                            "wheel_position_error_m",
                            "ekf_position_error_m",
                            "wheel_yaw_error_rad",
                            "ekf_yaw_error_rad",
                        ]
                    )
                    wr.writerows(m[:, [0, 1, 2, 12, 13, 14, 15]].tolist())
            except Exception as exc:
                reason += f"; analysis unavailable: {exc}"
                status = "INCOMPLETE"
            if comparison:
                try:
                    metrics = comparison.analyze(result, node.rows)
                    alignment = comparison.alignment
                except Exception as exc:
                    status = "INCOMPLETE"
                    reason += "; comparison analysis: " + str(exc)
            meta = {
                "benchmark_mode": "parallel_no_yaw" if comparison else "single_baseline",
                "status": status,
                "reason": reason,
                "world_assumed": args.world + " world, default launch spawn",
                "start_sim_time_s": node.run_start,
                "linear_velocity_mps": args.speed,
                "yaw_rate_radps": args.yaw_rate,
                "nominal_radius_m": args.speed / args.yaw_rate,
                "nominal_circle_duration_s": 2 * math.pi / args.yaw_rate,
                "safety_min_path_center_distance_m": available,
                "safety_min_required_m": 0.4243 + 0.15,
                "frames": node.frames,
                "alignment": alignment,
                "metrics": metrics,
                "ground_truth_twist_startup": "raw, not filtered; metrics use pose only",
                "notes": "No wheel noise injected. Separate poses aligned using one world start and a shared odom start from wheel; no optimized alignment. No absolute-position accuracy claimed.",
            }
            (result / "metadata.yaml").write_text(
                yaml.safe_dump(meta, sort_keys=False), encoding="utf-8"
            )
            (result / "summary.md").write_text(
                "# EKF validation\n\nStatus: "
                + status
                + "\n\nReason: "
                + reason
                + "\n\n"
                + json.dumps(metrics, indent=2)
                + "\n\nRelative GT start and one shared wheel-odom start; timestamp interpolation, maximum gap 0.15 s; no ground-truth substitution. See metadata.yaml. Raw data are unchanged; startup GT twist may be invalid.\n",
                encoding="utf-8",
            )
            print("Status:", status, "| valid samples:", metrics.get("valid_samples", 0))
            if not comparison:
                for k in [
                    "wheel_position_rmse_m",
                    "ekf_position_rmse_m",
                    "wheel_yaw_rmse_rad",
                    "ekf_yaw_rmse_rad",
                ]:
                    print(k, metrics.get(k, "NOT AVAILABLE"))
            if comparison:
                print("Comparison metrics:", json.dumps(metrics, indent=2))
            print("Output:", result.resolve())
        else:
            print("Status: INCOMPLETE | no result directory created; no motion started")
        if comparison:
            comparison.close()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if status == "COMPLETE" else 1


if __name__ == "__main__":
    sys.exit(main())
