#!/usr/bin/env python3
"""Run isolated longitudinal and circular mechanical trials using source wheel limits."""

import argparse
import csv
from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import uuid

from analysis import evaluate
from model import ROOT, prepare

# Import the source implementation rather than maintaining a second limiter.
sys.path.insert(0, str(ROOT / "src/amr_gazebo"))
from amr_gazebo.wheel_limiter import WheelLimiter  # noqa: E402

POSE_COLUMNS = [
    "sim_time_s",
    "x_m",
    "y_m",
    "z_m",
    "qx",
    "qy",
    "qz",
    "qw",
    "plugin_vx_m_s",
    "plugin_vy_m_s",
    "plugin_vz_m_s",
    "plugin_wx_rad_s",
    "plugin_wy_rad_s",
    "plugin_wz_rad_s",
]
COMMAND_COLUMNS = [
    "sim_time_s",
    "v_requested_m_s",
    "w_requested_rad_s",
    "v_limited_m_s",
    "w_limited_rad_s",
    "wheel_left_m_s",
    "wheel_right_m_s",
]


def odometry_row(message):
    """Preserve the full quaternion and unmodified Gazebo body twist."""
    stamp = message.header.stamp
    p, q, twist = message.pose.position, message.pose.orientation, message.twist
    return [
        stamp.sec + stamp.nsec * 1e-9,
        p.x,
        p.y,
        p.z,
        q.x,
        q.y,
        q.z,
        q.w,
        twist.linear.x,
        twist.linear.y,
        twist.linear.z,
        twist.angular.x,
        twist.angular.y,
        twist.angular.z,
    ]


def online_motion(rows, window=0.20):
    """Estimate forward speed and unwrapped yaw over the latest 0.20 sim seconds."""
    last = rows[-1]
    past = next((row for row in reversed(rows) if row[0] <= last[0] - window + 1e-8), None)
    if past is None:
        return math.inf, math.inf

    def yaw(row):
        x, y, z, w = row[4:8]
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    heading = yaw(last)
    dt = last[0] - past[0]
    v = ((last[1] - past[1]) * math.cos(heading) + (last[2] - past[2]) * math.sin(heading)) / dt
    w = math.atan2(math.sin(heading - yaw(past)), math.cos(heading - yaw(past))) / dt
    return v, w


def joint_row(message):
    """Decode Gazebo Model joints; proto3 scalar zero is a valid measurement."""
    stamp = message.header.stamp
    joints = {joint.name: joint for joint in message.joint}
    values = [stamp.sec + stamp.nsec * 1e-9]
    for name in ("left_wheel_joint", "right_wheel_joint"):
        joint = joints.get(name)
        for field in ("position", "velocity"):
            values.append(
                getattr(joint.axis1, field)
                if joint is not None and joint.HasField("axis1")
                else math.nan
            )
    return values


def save_csv(path, header, rows):
    with path.open("w") as handle:
        writer = csv.writer(handle)
        writer.writerow(header)
        writer.writerows(rows)


def pivot_ready(joints, now, rpm, tolerance, dwell):
    """Check both shafts over a continuous interval ending at the pose stamp."""
    previous = now
    for stamp, _, left, _, right in reversed(joints):
        if stamp > now:
            continue
        if previous - stamp > 0.008 + 1e-8:
            return False
        if not (abs(left * 30 / math.pi) <= tolerance and
                abs(right * 30 / math.pi - rpm) <= tolerance):
            return False
        if stamp <= now - dwell + 1e-8:
            return True
        previous = stamp
    return False


def run(scenario, output, step, outer_wheel_rpm=None, effective_track=None, pivot=False):
    """Step Gazebo in 0.02 s batches, with a command issued before each batch."""
    output.mkdir(parents=True, exist_ok=False)
    os.environ["GZ_PARTITION"] = "mechanical_" + uuid.uuid4().hex
    from gz.transport13 import Node
    from gz.msgs10.boolean_pb2 import Boolean
    from gz.msgs10.odometry_pb2 import Odometry
    from gz.msgs10.model_pb2 import Model
    from gz.msgs10.twist_pb2 import Twist
    from gz.msgs10.world_control_pb2 import WorldControl

    world, audit = prepare(output, step, effective_track)
    drive_track = audit["geometry"]["drive_track_m"]
    wheel_max = 1.0 if outer_wheel_rpm is None else 2 * math.pi * outer_wheel_rpm / 60 * 0.075
    target_v = 1.0 if outer_wheel_rpm is not None or scenario == "longitudinal" else 0.75
    if pivot:
        # With the left wheel stationary the axle midpoint moves at half the right speed.
        target_v = wheel_max / 2
    target_w = (
        2 * (wheel_max - target_v) / drive_track
        if outer_wheel_rpm is not None
        else (0.0 if scenario == "longitudinal" else 0.8)
    )
    commit = subprocess.check_output(["git", "rev-parse", "HEAD"], cwd=ROOT, text=True).strip()
    dirty = subprocess.check_output(["git", "status", "--porcelain"], cwd=ROOT, text=True)
    source_files = [
        *sorted((ROOT / "src/amr_description/urdf").glob("*.xacro")),
        ROOT / "src/amr_gazebo/amr_gazebo/wheel_limiter.py",
        ROOT / "scripts/wheel_track_validation/run_test.py",
        *sorted(Path(__file__).parent.glob("*.py")),
    ]
    metadata = {
        "scenario": scenario,
        "commit": commit,
        "working_tree_dirty": bool(dirty),
        "working_tree_status": dirty,
        "utc_started": datetime.now(timezone.utc).isoformat(),
        "ros_distro": os.environ.get("ROS_DISTRO", "UNVERIFIED"),
        "gazebo_version": subprocess.check_output(["gz", "sim", "--versions"], text=True).strip(),
        "partition": os.environ["GZ_PARTITION"],
        "model": audit,
        "source_hashes_sha256": {
            str(path.relative_to(ROOT)): hashlib.sha256(path.read_bytes()).hexdigest()
            for path in source_files
        },
        "world_sha256": hashlib.sha256(world.read_bytes()).hexdigest(),
        "limiter": {
            "track_m": drive_track,
            "wheel_speed_m_s": wheel_max,
            "wheel_acceleration_m_s2": 0.5,
            "timeout_s": 0.5,
            "max_dt_s": 0.1,
            "command_period_s": 0.02,
        },
        "targets": {
            "v_m_s": target_v,
            "w_rad_s": target_w,
            "outer_wheel_rpm": outer_wheel_rpm,
            "radius_m": 0.075,
        },
        "acceptance": {
            "steady_speed_relative_tolerance": 0.02,
            "target_speed_tolerance_m_s": 0.01,
            "steady_dwell_s": 0.5,
            "straight_target_dwell_s": 0.2,
            "stop_speed_m_s": 0.005,
            "stop_yaw_rate_rad_s": 0.005,
            "stop_dwell_s": 0.5,
            "settle_minimum_s": 3.0,
            "post_stop_s": 2.0,
        },
        "command_timing": (
            "Free-running Gazebo at configured RTF=1; publish on new 50 Hz pose simulation stamps; wall time only for waits/watchdogs"
            if outer_wheel_rpm is not None
            else "publish at latest pose simulation stamp, then request 5 physics steps (0.02 s); wait for next pose; no wall-time command schedule"
        ),
        "warnings": [
            "No suspension compliance or contact-force validation; caster collisions are rigid spheres.",
            "Source trays already total 15 kg; no extra payload added.",
            "Model COM 0.31288 m differs from SolidWorks 0.28 m and conservative calculation height 0.50 m.",
            "Gravity is 9.8 m/s2 as in the reused flat world; thesis thresholds are retained as supplied, not recomputed.",
        ],
    }
    if pivot:
        metadata["targets"]["inner_wheel_rpm"] = 0.0
        metadata["acceptance"]["joint_tolerance_rpm"] = 0.1
    (output / "metadata.json").write_text(json.dumps(metadata, indent=2) + "\n")
    print(
        f"{scenario}: mass={audit['mass_kg']:.3f} kg, COM={audit['com_base_footprint_m']} m",
        flush=True,
    )
    log_handle = (output / "run_log.txt").open("w", buffering=1)

    def log(message):
        log_handle.write(message + "\n")
        print(f"{scenario}: {message}", flush=True)

    log("RUN_METADATA " + json.dumps(metadata))
    node = Node()
    lock = threading.Lock()
    rows, wheel_rows, commands, events = [], [], [], []
    joint_rows = []

    def capture(message):
        row = odometry_row(message)
        with lock:
            if not rows or row[0] > rows[-1][0]:
                rows.append(row)

    if not node.subscribe(Odometry, "/ground_truth/odom", capture):
        raise RuntimeError("ground-truth subscription failed")

    def capture_wheel(message):
        with lock:
            wheel_rows.append(odometry_row(message))

    if not node.subscribe(Odometry, "/wheel/odom", capture_wheel):
        raise RuntimeError("wheel-odometry subscription failed")

    def capture_joints(message):
        values = joint_row(message)
        with lock:
            if not joint_rows or values[0] > joint_rows[-1][0]:
                joint_rows.append(values)

    if outer_wheel_rpm is not None and not node.subscribe(Model, "/joint_states", capture_joints):
        raise RuntimeError("joint-state subscription failed")
    publisher = node.advertise("/cmd_vel", Twist)
    limiter = WheelLimiter(track=drive_track, max_speed=wheel_max)
    server_log = (output / "server.log").open("w")
    server = subprocess.Popen(
        [
            "gz",
            "sim",
            "-v",
            "4",
            "-s",
            *(["-r"] if outer_wheel_rpm is not None else []),
            str(world),
        ],
        stdout=server_log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    failure = None

    def step_world(steps):
        success, response = node.request(
            "/world/track_validation/control",
            WorldControl(pause=True, multi_step=steps),
            WorldControl,
            Boolean,
            2000,
        )
        if not success or not response.data:
            raise RuntimeError("Gazebo step service failed")

    def mark(name, stamp, **fields):
        event = {"event": name, "sim_time_s": stamp, **fields}
        events.append(event)
        log("EVENT " + json.dumps(event))

    try:
        deadline = time.monotonic() + 30
        while not publisher.has_connections():
            if server.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("Gazebo did not connect; see server.log")
            time.sleep(0.02)
        # Warm up the observation publisher, which initializes on its first tick.
        if outer_wheel_rpm is None:
            step_world(100)
        while not rows:
            if time.monotonic() > deadline:
                raise RuntimeError("No 3D odometry after initial physics batch")
            time.sleep(0.002)
        with lock:
            initial = rows[-1][0]
        mark("recording_start", initial)
        phase, phase_start = "settling", initial
        stable_since = None
        accumulated_yaw, previous_yaw = 0.0, None
        lap_start_yaw = None
        deadline = time.monotonic() + 180
        while True:
            with lock:
                snapshot = list(rows)
            now = snapshot[-1][0]
            if now - initial > 50 or time.monotonic() > deadline or server.poll() is not None:
                raise RuntimeError("Trial budget exceeded or Gazebo exited")
            v_actual, w_actual = online_motion(
                snapshot, 0.04 if outer_wheel_rpm is not None else 0.20
            )
            row = snapshot[-1]
            yaw = math.atan2(
                2 * (row[7] * row[6] + row[4] * row[5]), 1 - 2 * (row[5] ** 2 + row[6] ** 2)
            )
            if previous_yaw is not None:
                accumulated_yaw += math.atan2(
                    math.sin(yaw - previous_yaw), math.cos(yaw - previous_yaw)
                )
            previous_yaw = yaw
            if phase == "settling":
                stationary = abs(v_actual) < 0.005 and abs(w_actual) < 0.005
                stable_since = (
                    now
                    if stationary and stable_since is None
                    else stable_since if stationary else None
                )
                if now - initial >= 3 and stable_since is not None and now - stable_since >= 1:
                    mark("motion_start", now)
                    mark("acceleration_start", now)
                    phase, phase_start, stable_since = "accelerating", now, None
                elif now - initial > 8:
                    raise RuntimeError("Robot did not settle before motion")
            elif phase == "accelerating" and pivot:
                with lock:
                    ready = pivot_ready(
                        joint_rows, now, outer_wheel_rpm,
                        metadata["acceptance"]["joint_tolerance_rpm"],
                        metadata["acceptance"]["steady_dwell_s"],
                    )
                if ready:
                    mark("wheel_steady_start", now, accumulated_yaw_rad=accumulated_yaw)
                    mark("lap_start", now, criterion="both measured shaft speeds")
                    lap_start_yaw = accumulated_yaw
                    phase, phase_start = "holding", now
                elif now - phase_start > 10:
                    raise RuntimeError("Wheel speeds failed to settle before the pivot lap")
            elif phase == "accelerating":
                on_target = (
                    abs(v_actual - 1.0) <= 0.01
                    if scenario == "longitudinal"
                    else abs(v_actual - target_v) <= 0.02 * target_v
                    and abs(w_actual - target_w) <= 0.02 * target_w
                )
                stable_since = (
                    now
                    if on_target and stable_since is None
                    else stable_since if on_target else None
                )
                dwell = 0.2 if scenario == "longitudinal" else 0.5
                if stable_since is not None and now - stable_since >= dwell:
                    name = "target_reached" if scenario == "longitudinal" else "steady_start"
                    mark(
                        name,
                        now,
                        measured_v_m_s=v_actual,
                        measured_w_rad_s=w_actual,
                        accumulated_yaw_rad=accumulated_yaw,
                    )
                    if scenario == "lateral":
                        mark("lap_start", now, target_within_tolerance=True)
                    lap_start_yaw = accumulated_yaw
                    phase, phase_start = "holding", now
                elif now - phase_start > 10:
                    mark(
                        "target_not_reached",
                        now,
                        measured_v_m_s=v_actual,
                        measured_w_rad_s=w_actual,
                    )
                    if scenario == "lateral":
                        mark(
                            "lap_start",
                            now,
                            target_within_tolerance=False,
                            note="Constant commands; steady target tracking UNVERIFIED. Record full lap for diagnosis.",
                        )
                        lap_start_yaw = accumulated_yaw
                        phase, phase_start = "holding", now
                    else:
                        mark("brake_start", now)
                        phase, phase_start, stable_since = "braking", now, None
            elif phase == "holding":
                done = (
                    now - phase_start >= 1
                    if scenario == "longitudinal"
                    else accumulated_yaw - lap_start_yaw >= 2 * math.pi
                )
                if done:
                    if scenario == "lateral":
                        mark("lap_complete", now, yaw_sweep_rad=accumulated_yaw - lap_start_yaw)
                    mark("brake_start", now)
                    phase, phase_start, stable_since = "braking", now, None
            elif phase == "braking":
                stationary = (
                    abs(v_actual) < 0.005
                    and abs(w_actual) < 0.005
                    and max(abs(limiter.left), abs(limiter.right)) < 1e-6
                )
                stable_since = (
                    now
                    if stationary and stable_since is None
                    else stable_since if stationary else None
                )
                if stable_since is not None and now - stable_since >= 0.5:
                    mark("stopped", now, measured_v_m_s=v_actual, measured_w_rad_s=w_actual)
                    phase, phase_start = "post_stop", now
                elif now - phase_start > 8:
                    raise RuntimeError("Robot did not stop within braking budget")
            elif phase == "post_stop" and now - phase_start >= 2:
                mark("recording_end", now)
                break
            requested = (
                ((1.0, 0.0) if scenario == "longitudinal" else (target_v, target_w))
                if phase in ("accelerating", "holding")
                else (0.0, 0.0)
            )
            limiter.command(*requested, now)
            v, w = limiter.step(now)
            command = Twist()
            command.linear.x, command.angular.z = v, w
            commands.append([now, *requested, v, w, limiter.left, limiter.right])
            publisher.publish(command)
            # Let transport deliver before stepping; this delay does not advance simulation time.
            time.sleep(0.002)
            if outer_wheel_rpm is None:
                step_world(round(0.02 / step))
            receive_deadline = time.monotonic() + 3
            while True:
                with lock:
                    fresh = rows[-1][0] > now + 1e-8
                if fresh:
                    break
                if time.monotonic() > receive_deadline:
                    raise RuntimeError("No new pose after synchronous physics batch")
                time.sleep(0.001)
    except BaseException as exc:
        failure = str(exc) or type(exc).__name__
        log("FAILURE " + failure)
    finally:
        publisher.publish(Twist())
        if server.poll() is None:
            os.killpg(server.pid, signal.SIGINT)
            try:
                server.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(server.pid, signal.SIGKILL)
                server.wait()
        server_log.close()
        save_csv(output / "ground_truth.csv", POSE_COLUMNS, rows)
        save_csv(output / "wheel_odom.csv", POSE_COLUMNS, wheel_rows)
        save_csv(output / "commands.csv", COMMAND_COLUMNS, commands)
        if outer_wheel_rpm is not None:
            save_csv(
                output / "joint_states.csv",
                [
                    "sim_time_s",
                    "left_position_rad",
                    "left_velocity_rad_s",
                    "right_position_rad",
                    "right_velocity_rad_s",
                ],
                joint_rows,
            )
        (output / "events.json").write_text(json.dumps(events, indent=2) + "\n")
    try:
        if failure:
            summary = {"status": "INCOMPLETE", "failure": failure, "model": audit}
            (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        else:
            summary, _, _ = evaluate(output)
        log("FINAL_SUMMARY " + json.dumps(summary))
        log("WARNINGS " + json.dumps(summary.get("warnings", [])))
    finally:
        log_handle.close()
    if failure:
        raise RuntimeError(f"Incomplete {scenario} trial; see {output / 'run_log.txt'}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scenario", choices=["both", "longitudinal", "lateral"], default="both")
    parser.add_argument("--output", type=Path, required=True, help="New output directory")
    parser.add_argument("--step", type=float, choices=[0.004, 0.001], default=0.004)
    parser.add_argument(
        "--outer-wheel-rpm",
        type=float,
        help="Lateral outer-wheel target and limit in rpm (body speed 1 m/s unless pivoting)",
    )
    parser.add_argument("--pivot", action="store_true", help="Command the inner wheel at zero rpm")
    parser.add_argument("--effective-track", type=float, help="Trial-local DiffDrive/limiter track override for the lateral RPM profile")
    args = parser.parse_args()
    if args.pivot and args.outer_wheel_rpm is None:
        parser.error("--pivot requires --outer-wheel-rpm")
    if args.effective_track is not None and (args.scenario != "lateral" or args.outer_wheel_rpm is None
                                           or not math.isfinite(args.effective_track) or args.effective_track <= 0):
        parser.error("--effective-track requires the lateral RPM profile and a positive finite track")
    if args.outer_wheel_rpm is not None and (
        args.scenario != "lateral"
        or not math.isfinite(args.outer_wheel_rpm)
        or 2 * math.pi * args.outer_wheel_rpm / 60 * 0.075 <= 1.0
    ):
        parser.error(
            "--outer-wheel-rpm requires --scenario lateral and wheel speed greater than 1 m/s"
        )
    if args.scenario == "both":
        args.output.mkdir(parents=True, exist_ok=False)
        for scenario in ("longitudinal", "lateral"):
            subprocess.run(
                [
                    sys.executable,
                    str(Path(__file__).resolve()),
                    "--scenario",
                    scenario,
                    "--output",
                    str(args.output / scenario),
                    "--step",
                    str(args.step),
                ],
                check=True,
            )
        from plot_results import generate

        generate(args.output)
    else:
        run(args.scenario, args.output, args.step, args.outer_wheel_rpm, args.effective_track, args.pivot)
        if args.outer_wheel_rpm is not None:
            from plot_lateral import generate

            generate(args.output)


if __name__ == "__main__":
    main()
