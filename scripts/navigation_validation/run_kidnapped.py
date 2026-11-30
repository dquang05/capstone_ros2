#!/usr/bin/env python3
"""Conservative kidnapped-only runner; Navigation benchmark is imported, not modified."""

import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import select
import signal
import sys
import time
from collections import deque
import numpy as np
import rclpy
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from action_msgs.srv import CancelGoal
from std_srvs.srv import Empty, SetBool
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry, OccupancyGrid
from nav2_msgs.msg import ParticleCloud
from rcl_interfaces.srv import GetParameters
from goal_accuracy import interpolate_pose
from metrics import wrap, transform
from run_benchmark import Recorder, ROOT, pose, stamp
from kidnapped_policy import Policy, Evidence, ScanMap, particle_metrics


class KidnapRecorder(Recorder):
    def __init__(self, args, directory):
        self.particle_samples = None
        self.field = None
        self.map_identity = None
        self.robot_invalid = None
        self.motion_started = False
        self.holding_candidate = False
        self.evidence_epoch = 0.0
        self.observations = 0
        self.last_scan_good = False
        self.good_scans = 0
        self.evidence = None
        self.last_clock_advance = time.monotonic()
        self.last_clock_value = None
        super().__init__(args, directory)

    def receive(self, topic, msg):
        super().receive(topic, msg)
        if topic == "/clock":
            if self.now() != self.last_clock_value:
                self.last_clock_advance = time.monotonic()
                self.last_clock_value = self.now()
        if topic == "/amcl_pose" and msg.header.frame_id != "map":
            self.robot_invalid = "Unexpected AMCL frame"
        if topic == "/initialpose" and self.kidnapped:
            self.robot_invalid = "initialpose after kidnapping invalidates experiment"
        if isinstance(msg, ParticleCloud):
            self.particle_samples = (
                [(*pose(p.pose), p.weight) for p in msg.particles]
                if msg.header.frame_id == "map"
                else None
            )
        if topic == "/map" and isinstance(msg, OccupancyGrid):
            import hashlib

            identity = (
                msg.info.width,
                msg.info.height,
                msg.info.resolution,
                pose(msg.info.origin),
                hashlib.sha256(np.array(msg.data, dtype=np.int8).tobytes()).hexdigest(),
            )
            if self.map_identity is not None and identity != self.map_identity:
                self.robot_invalid = "Runtime map changed during benchmark"
            if msg.header.frame_id != "map":
                self.robot_invalid = "Unexpected map frame"
                return
            self.map_identity = identity
            self.field = ScanMap(
                msg.data,
                msg.info.width,
                msg.info.height,
                msg.info.resolution,
                pose(msg.info.origin),
            )
        if topic == "/odometry/filtered" and isinstance(msg, Odometry):
            if msg.header.frame_id != "odom" or msg.child_frame_id != "base_footprint":
                self.robot_invalid = "Unexpected EKF frames"
        if topic == "/scan" and isinstance(msg, LaserScan):
            self.on_scan(msg)

    def ready(self):
        # Intentionally excludes GT and the survey. These are evaluator-only data.
        return (
            self.field is not None
            and "/amcl_pose" in self.latest
            and all(
                time.monotonic() - self.fresh.get(t, 0) < 1.5
                for t in ["/scan", "/odometry/filtered", "/clock"]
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

    def on_scan(self, msg):
        self.observations += 1
        self.last_scan_good = False
        self.evidence = None
        t = stamp(msg.header.stamp)
        r = np.asarray(msg.ranges)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        finite = np.isfinite(r) & (r >= msg.range_min) & (r < msg.range_max)
        safety = False
        match = None
        pm = None
        coherent = False
        covok = False
        mx = my = myaw = float("nan")
        try:
            when = Time(nanoseconds=int(t * 1e9))
            bl = self.buffer.lookup_transform("base_footprint", msg.header.frame_id, when)
            laser = pose_from_transform(bl)
            xs = laser[0] + r[finite] * np.cos(a[finite] + laser[2])
            ys = laser[1] + r[finite] * np.sin(a[finite] + laser[2])
            clearance = float(np.min(np.hypot(xs, ys))) if len(xs) else 0.0
            safety = bool(
                finite.sum() >= 60
                and not np.any(np.isnan(r))
                and not np.any(np.isneginf(r))
                and clearance >= 0.575
                and self.now() - t < 0.5
                and self.now() - t >= -0.1
            )
            ml = pose_from_transform(
                self.buffer.lookup_transform("map", msg.header.frame_id, when)
            )
            mo = pose_from_transform(self.buffer.lookup_transform("map", "odom", when))
            mx, my, myaw = mo
            if self.field:
                match = self.field.evaluate(r, a, msg.range_min, msg.range_max, ml)
            am = self.latest.get("/amcl_pose")
            cloud = self.latest.get("/particle_cloud")
            if am and cloud and self.particle_samples:
                ap = pose(am.pose.pose)
                pm = particle_metrics(self.particle_samples, ap)
                c = am.pose.covariance
                covok = all(
                    math.isfinite(c[i]) and 0 <= c[i] <= limit
                    for i, limit in [(0, 0.0625), (7, 0.0625), (35, math.radians(10) ** 2)]
                )
                cloud_age = t - stamp(cloud.header.stamp)
                # Jazzy suppresses cloud publication on forced no-motion updates. During a
                # bounded stationary hold only, retain its measured cloud mass while checking
                # fresh AMCL, fresh scans and stable map->odom; expose the age in the log.
                max_cloud_age = 8.0 if self.holding_candidate else 1.5
                coherent = (
                    am.header.frame_id == "map"
                    and 0 <= t - stamp(am.header.stamp) <= 1.5
                    and -0.1 <= cloud_age <= max_cloud_age
                    and stamp(am.header.stamp) >= self.evidence_epoch
                    and stamp(cloud.header.stamp) >= self.evidence_epoch
                )
        except Exception:
            safety = False
        self.good_scans = self.good_scans + 1 if safety else 0
        self.last_scan_good = safety and self.good_scans >= 3
        self.evidence = Evidence(
            t,
            coherent,
            mx,
            my,
            myaw,
            covok,
            pm["hypothesis_mass"] if pm else 0.0,
            match["match_fraction"] if match else 0.0,
        )
        self.row(
            "recovery_observations",
            "scan_stamp_s finite_rays safety_valid consecutive_good particle_count particle_ess dominant_mass scan_map_match known_fraction covariance_ok coherent map_odom_x_m map_odom_y_m map_odom_yaw_rad particle_age_s holding_candidate",
            [
                t,
                int(finite.sum()),
                int(safety),
                self.good_scans,
                pm["count"] if pm else 0,
                pm["ess"] if pm else float("nan"),
                self.evidence.mass,
                self.evidence.match,
                match["known_fraction"] if match else 0,
                int(covok),
                int(coherent),
                mx,
                my,
                myaw,
                (
                    t - stamp(self.latest["/particle_cloud"].header.stamp)
                    if "/particle_cloud" in self.latest
                    else float("nan")
                ),
                int(self.holding_candidate),
            ],
        )

    def ownership(self):
        self.graph_check()
        maps = self.get_publishers_info_by_topic("/map")
        if len(maps) != 1 or maps[0].node_name != "map_server":
            raise RuntimeError("Unexpected map publisher")
        publishers = self.get_publishers_info_by_topic("/benchmark/recovery_cmd_vel")
        if len(publishers) != 1 or publishers[0].node_name != self.get_name():
            raise RuntimeError("Competing recovery command publishers")
        subscribers = self.get_subscriptions_info_by_topic("/benchmark/owned_cmd_vel")
        if not any(s.node_name == "wheel_limiter" for s in subscribers):
            raise RuntimeError("Limiter is not on owned command topic")

    def zero(self):
        if time.monotonic() - getattr(self, "_last_zero", 0) >= 0.1:
            self.pub.publish(Twist())
            self._last_zero = time.monotonic()

    def stopped(self):
        # No ground truth: EKF twist plus actual limiter output freshness.
        od = self.latest.get("/odometry/filtered")
        cmd = self.latest.get("/cmd_vel_limited")
        return bool(
            od
            and cmd
            and time.monotonic() - self.fresh.get("/odometry/filtered", 0) < 1
            and time.monotonic() - self.fresh.get("/cmd_vel_limited", 0) < 1
            and abs(od.twist.twist.linear.x) < 0.01
            and abs(od.twist.twist.angular.z) < 0.02
            and abs(cmd.linear.x) < 0.001
            and abs(cmd.angular.z) < 0.001
        )

    def stop_confirmed(self, abort=lambda: False):
        deadline = time.monotonic() + 10
        stable = None
        last_pub = 0
        while time.monotonic() < deadline:
            if time.monotonic() - last_pub >= 0.1:
                self.zero()
                last_pub = time.monotonic()
            self.spin()
            if self.stopped():
                if stable is None:
                    stable = self.now()
                if self.now() - stable >= 0.5:
                    return
            else:
                stable = None
        raise RuntimeError("Stop not confirmed by fresh EKF and limiter within 10 wall seconds")


def pose_from_transform(tr):
    q = tr.transform.rotation
    return (
        tr.transform.translation.x,
        tr.transform.translation.y,
        math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
    )


def collect_validation_window(n, stopped, hold, check_interrupt):
    """Keep zero commands; window timing uses AMCL/clock only, never ground truth."""
    deadline = time.monotonic() + max(30.0, 4 * (hold + 8))
    next_update = stopped
    while time.monotonic() < deadline and n.now() - stopped < hold + 8:
        check_interrupt()
        n.zero()
        n.spin(0.02)
        if n.robot_invalid:
            raise RuntimeError(n.robot_invalid)
        if time.monotonic() - n.last_clock_advance > 2:
            raise RuntimeError("Clock stalled during stationary validation")
        if not n.stopped():
            raise RuntimeError("Robot did not remain stopped during validation")
        if n.now() >= next_update:
            n.service(Empty, "/request_nomotion_update", Empty.Request(), timeout=3)
            next_update = n.now() + 0.5
        stamps = sorted(set(v[0] for v in n.amcl if v[0] >= stopped))
        if len(stamps) >= 5 and stamps[-1] - stamps[0] >= hold and max(np.diff(stamps)) <= 1.5:
            # Allow ROS callback ordering to deliver GT brackets; no GT-dependent wait.
            if n.now() >= stamps[-1] + 0.20:
                return stamps[-1]
    return max((v[0] for v in n.amcl if v[0] >= stopped), default=stopped)


def evaluate(n, stopped, start, hold, window_end=None):
    """Evaluate a complete NEW stationary window, not a slice before controller stop."""
    out = {
        "status": "UNVERIFIED",
        "position_limit_m": 0.05,
        "yaw_limit_deg": 5.0,
        "comparison": "strictly_less_than",
        "validation_stopped_sim_s": stopped,
    }
    if not n.survey:
        return dict(out, reason="NO_VALIDATED_SURVEY")
    candidates = [
        v for v in n.amcl if v[0] >= stopped and (window_end is None or v[0] <= window_end)
    ]
    # Repeated timestamps do not count as independent observations.
    candidates = list({v[0]: v for v in candidates}.values())
    candidates.sort()
    if not candidates:
        return dict(out, reason="NO_POST_STOP_AMCL_SAMPLES", validation_samples=0)
    rows = []
    missing = []
    for t, x, y, yaw in candidates:
        gt, why = interpolate_pose(n.gt, t, 0.10)
        if gt is None:
            missing.append({"stamp_s": t, "reason": why})
            continue
        g = transform(gt, n.fixed)
        rows.append((t, math.hypot(x - g[0], y - g[1]), wrap(yaw - g[2])))
    for row in rows:
        n.row("recovery_validation", "stamp_s position_error_m yaw_error_rad", row)
    out.update(
        validation_samples=len(rows),
        missing_gt_samples=missing,
        validation_span_sim_s=rows[-1][0] - rows[0][0] if rows else 0.0,
    )
    if missing:
        return dict(out, reason="MISSING_TIMESTAMP_COMPATIBLE_GT")
    if len(rows) < 5 or out["validation_span_sim_s"] < hold:
        return dict(out, reason="POST_STOP_WINDOW_TOO_SHORT")
    e = np.array(rows)
    if np.max(np.diff(e[:, 0])) > 1.5:
        return dict(out, reason="POST_STOP_AMCL_SAMPLE_GAP")
    accurate = bool(np.all(e[:, 1] < 0.05) and np.all(abs(e[:, 2]) < math.radians(5)))
    final = {
        "stamp_s": float(e[-1, 0]),
        "position_m": float(e[-1, 1]),
        "yaw_rad": float(e[-1, 2]),
        "abs_yaw_deg": float(math.degrees(abs(e[-1, 2]))),
    }
    g = np.array([v for v in n.gt if start <= v[0] <= e[-1, 0]])
    travel = None
    if len(g) >= 2:
        delta = np.linalg.norm(np.diff(g[:, 1:3], axis=0), axis=1)
        if np.all(delta < 0.25):
            travel = float(delta.sum())
    out.update(
        status="SUCCESS" if accurate else "FAILURE",
        reason=(
            "Independent post-stop window below 50mm and 5deg"
            if accurate
            else "Post-stop localization error exceeds the 50mm/5deg acceptance limits"
        ),
        window_max_position_m=float(e[:, 1].max()),
        window_max_abs_yaw_rad=float(abs(e[:, 2]).max()),
        final_error=final,
        travel_during_recovery_m=travel,
    )
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--rotation-clearance-confirmed", action="store_true")
    p.add_argument(
        "--alignment-file",
        type=Path,
        default=ROOT / "scripts/navigation_validation/world_to_map.json",
    )
    p.add_argument("--timeout", type=float, default=120.0)
    p.add_argument("--max-turns", type=float, default=2.0)
    p.add_argument("--hold", type=float, default=5.0)
    p.add_argument(
        "--smoke-seconds",
        type=float,
        default=0,
        help="No motion/no global reset: readiness/gate/snapshot only",
    )
    a = p.parse_args()
    if a.smoke_seconds < 0 or not math.isfinite(a.smoke_seconds):
        p.error("Invalid smoke duration")
    if not 10 <= a.timeout <= 180 or not 0 < a.max_turns <= 2 or not 3 <= a.hold <= 10:
        p.error("Invalid bounded safety limits")
    if not a.smoke_seconds and (not sys.stdin.isatty() or not a.rotation_clearance_confirmed):
        p.error("Interactive TTY and operator-confirmed full swept-circle clearance required")
    a.world_to_map = None
    a.align_initial_pose = False
    a.path_threshold = 0.3
    a.goal_max_gap = 0.1
    d = ROOT / "benchmark/kidnapped" / ("run_" + datetime.now().strftime("%Y%m%d_%H%M%S_%f"))
    d.mkdir(parents=True, exist_ok=False)
    metadata = {
        "criteria": {
            "hold_sim_s": a.hold,
            "xy_std_max_m": 0.25,
            "yaw_std_max_deg": 10,
            "map_odom_drift_max_m": 0.10,
            "map_odom_drift_max_deg": 5,
            "particle_radius_m": 0.5,
            "particle_yaw_radius_deg": 15,
            "dominant_mass_min": 0.90,
            "endpoint_distance_m": 0.20,
            "endpoint_match_min": 0.70,
            "endpoint_subsample": 3,
            "min_finite_scan_rays": 60,
            "consecutive_valid_scans": 3,
            "swept_radius_margin_m": 0.575,
            "independent_xy_max_m": 0.05,
            "independent_yaw_max_deg": 5,
            "independent_comparison": "strictly_less_than",
            "validation_window": "new_stationary_post_stop",
            "validation_min_span_sim_s": a.hold,
            "minimum_turn_per_attempt_rad": math.pi,
            "full_view_budget_rad": 2 * math.pi,
            "minimum_turn_before_early_reseed_rad": math.pi / 2,
            "full_view_degraded_hold_sim_s": 3.0,
            "candidate_degradation_grace_sim_s": 1.5,
            "candidate_retry_cooldown_sim_s": 5.0,
            "max_reseeds": 1,
            "reseed_cooldown_sim_s": 20.0,
            "stall_sim_s": 8.0,
            "candidate_min_span_sim_s": 2.0,
            "candidate_max_hold_sim_s": 8.0,
            "candidate_cloud_max_age_sim_s": 8.0,
            "quality_progress_delta": 0.08,
        },
        "status": "INCOMPLETE",
        "strategy": "event_reseed_candidate_hold_v3_post_stop_50mm_5deg",
        "args": {k: str(v) if isinstance(v, Path) else v for k, v in vars(a).items()},
        "errors": [],
    }
    interrupted = False

    def signal_stop(*_):
        nonlocal interrupted
        interrupted = True

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, signal_stop)
    signal.signal(signal.SIGTERM, signal_stop)
    n = None
    started = None
    finished = None
    policy = None
    decision = "INITIALIZE"

    def check_interrupt():
        if interrupted:
            raise RuntimeError("Operator interrupt")

    try:
        n = KidnapRecorder(a, d)
        print("Recording", d, flush=True)
        res = n.service(SetBool, "/benchmark/recovery_mode", SetBool.Request(data=True))
        if not res.success:
            raise RuntimeError("Gate rejected recovery mode")
        cancel = n.service(
            CancelGoal, "/navigate_to_pose/_action/cancel_goal", CancelGoal.Request()
        )
        if cancel.return_code != 0:
            raise RuntimeError("Navigation cancel-all rejected")
        n.stop_confirmed()
        metadata["nav_cancel_requested"] = True
        end_cancel = time.monotonic() + 5
        while time.monotonic() < end_cancel:
            status = n.latest.get("/navigate_to_pose/_action/status")
            if status is not None and not any(v.status in (1, 2, 3) for v in status.status_list):
                break
            n.zero()
            n.spin()
        status = n.latest.get("/navigate_to_pose/_action/status")
        if status is not None and any(v.status in (1, 2, 3) for v in status.status_list):
            raise RuntimeError("Native navigation goal still active after cancel")
        metadata["native_action_status_observed"] = status is not None
        n.service(Empty, "/request_nomotion_update", Empty.Request())
        until = time.monotonic() + 90
        while not n.ready():
            check_interrupt()
            n.zero()
            n.spin()
            if time.monotonic() > until:
                raise RuntimeError("Robot sensor/map/TF readiness timeout")
        n.ownership()
        metadata["runtime_parameters"] = n.parameters()
        mapfile = n.service(
            GetParameters,
            "/map_server/get_parameters",
            GetParameters.Request(names=["yaml_filename"]),
        ).values
        metadata["map_server_yaml"] = mapfile[0].string_value if mapfile else None
        if (
            not metadata["map_server_yaml"]
            or Path(metadata["map_server_yaml"]).resolve()
            != (ROOT / "src/amr_navigation/maps/restaurant_main.yaml").resolve()
        ):
            raise RuntimeError("Map Server YAML differs from surveyed map")
        metadata["survey"] = n.survey
        metadata["survey_error"] = n.survey_error
        print(
            "GATE HELD; robot stop confirmed. Place whole amr_robot safely in Gazebo, unpause, then type k. q/Ctrl+C stops.",
            flush=True,
        )
        deadline = time.monotonic() + a.smoke_seconds if a.smoke_seconds else None
        while True:
            check_interrupt()
            n.zero()
            n.spin(0.1)
            if n.robot_invalid:
                raise RuntimeError(n.robot_invalid)
            if deadline and time.monotonic() >= deadline:
                metadata["reason"] = "Smoke only: no teleport, no global reset, no motion"
                return_code = 0
                break
            if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
                line = sys.stdin.readline().strip()
                if line == "q":
                    raise RuntimeError("Operator ended before kidnapping")
                if line == "k":
                    n.kidnapped = True
                    n.event("kidnapped_operator_marker")
                    metadata["kidnapped_marker_sim_s"] = n.now()
                    n.stop_confirmed()
                    if not n.ready():
                        raise RuntimeError("Sensors/TF not ready after teleport")
                    n.evidence_epoch = n.now()
                    n.service(Empty, "/reinitialize_global_localization", Empty.Request())
                    started = n.now()
                    metadata["recovery_start_sim_s"] = started
                    n.turn = 0.0
                    n.last_yaw = None
                    n.good_scans = 0
                    n.last_scan_good = False
                    n.evidence = None
                    policy = Policy(
                        hold=a.hold, max_turn=a.max_turns * 2 * math.pi, timeout=a.timeout
                    )
                    break
        if policy:
            begin_wall = time.monotonic()
            next_cmd = 0.0
            last_decision = None
            last_graph = 0
            next_hold_update = 0.0
            holding = False
            while True:
                check_interrupt()
                n.spin(0.02)
                if n.robot_invalid:
                    raise RuntimeError(n.robot_invalid)
                if time.monotonic() - begin_wall > 2 * a.timeout:
                    decision = "ASSISTANCE_WALL_TIMEOUT"
                    break
                if time.monotonic() - n.last_clock_advance > 2:
                    raise RuntimeError("Simulation clock stalled")
                if time.monotonic() - last_graph > 1:
                    n.ownership()
                    last_graph = time.monotonic()
                decision = policy.decide(
                    n.now(),
                    n.turn,
                    n.evidence,
                    n.ready()
                    and n.last_scan_good
                    and time.monotonic() - n.fresh.get("/scan", 0) < 0.5,
                )
                if decision != last_decision:
                    n.event(
                        "recovery_phase",
                        phase=decision,
                        attempt=policy.attempt,
                        turn_rad=n.turn,
                        reason=policy.reason,
                    )
                    last_decision = decision
                    if time.monotonic() - getattr(n, "_last_phase_print", 0) > 1:
                        print("Recovery:", decision, "attempt", policy.attempt, flush=True)
                        n._last_phase_print = time.monotonic()
                if decision in ("INTERNAL_CONVERGED", "ASSISTANCE", "ABORT_CLOCK"):
                    break
                if decision == "RESEED":
                    holding = False
                    n.holding_candidate = False
                    n.stop_confirmed()
                    n.evidence_epoch = n.now()
                    n.service(Empty, "/reinitialize_global_localization", Empty.Request())
                    n.good_scans = 0
                    n.last_scan_good = False
                    n.evidence = None
                    continue
                if decision == "HOLD_CANDIDATE":
                    n.holding_candidate = True
                    if not holding:
                        n.stop_confirmed()
                        holding = True
                        next_hold_update = n.now()
                    n.zero()
                    if n.now() >= next_hold_update:
                        n.service(Empty, "/request_nomotion_update", Empty.Request(), timeout=3)
                        next_hold_update = n.now() + 0.5
                    continue
                holding = False
                n.holding_candidate = False
                if time.monotonic() >= next_cmd:
                    cmd = Twist()
                    if decision == "ROTATE":
                        cmd.angular.z = 0.2
                    n.pub.publish(cmd)
                    next_cmd = time.monotonic() + 0.1
            metadata["controller_decision"] = decision
            metadata["internal_converged"] = decision == "INTERNAL_CONVERGED"
            finished = n.now()
            metadata["controller_end_sim_s"] = finished
            metadata["recovery_time_sim_s"] = finished - started
            n.stop_confirmed()
            metadata["stop_confirmed"] = True
            metadata["stopped_sim_s"] = n.now()
            if decision == "INTERNAL_CONVERGED":
                n.event("recovery_phase", phase="STATIONARY_VALIDATION")
                window_end = collect_validation_window(
                    n, metadata["stopped_sim_s"], a.hold, check_interrupt
                )
                metadata.update(
                    evaluate(n, metadata["stopped_sim_s"], started, a.hold, window_end)
                )
                metadata["validation_window_end_sim_s"] = window_end
                metadata["independent_evaluation_sim_s"] = n.now()
            else:
                metadata.update(
                    status="FAILURE",
                    reason="Bounded observation exhausted or ambiguous; operator assistance required, no autonomous translation",
                )

    except Exception as exc:
        metadata["errors"].append(str(exc))
        metadata["status"] = "INCOMPLETE"
        print("Stopped:", exc, flush=True)
    finally:
        if n:
            try:
                n.service(
                    SetBool, "/benchmark/recovery_mode", SetBool.Request(data=True), timeout=3
                )
                n.stop_confirmed()
                metadata["stop_confirmed"] = True
            except Exception as exc:
                metadata["errors"].append("Cleanup: " + str(exc))
                metadata["status"] = "INCOMPLETE"
            metadata.update(
                recording_warnings=n.errors,
                runtime_map_identity=n.map_identity,
                counts=n.counts,
                total_rotation_ekf_rad=n.turn,
                alignment_survey=n.survey,
                alignment_survey_error=n.survey_error,
            )
            n.close()
            n.destroy_node()
        (d / "metadata.json").write_text(json.dumps(metadata, indent=2))
        (d / "summary.txt").write_text(json.dumps(metadata, indent=2))
        print(metadata["status"], metadata.get("reason", metadata["errors"]), d, flush=True)
        rclpy.try_shutdown()
    return (
        0 if metadata["status"] == "SUCCESS" or a.smoke_seconds and not metadata["errors"] else 1
    )


if __name__ == "__main__":
    sys.exit(main())
