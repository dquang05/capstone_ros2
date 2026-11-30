#!/usr/bin/env python3
"""Compare drive track settings against independent Gazebo body odometry.

Run after sourcing ROS 2 Jazzy. Starts a private, headless flat-floor world
with the source robot's collisions, inertias, joints and drive plugins.
Visuals and sensors are omitted; no ROS bridge or physical robot is used.
"""

import argparse
import copy
import csv
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import xml.etree.ElementTree as ET

import numpy as np
import xacro

ROOT = Path(__file__).resolve().parents[2]


def make_world(track, output, step, collision_width):
    """Expand the actual source model; change only the drive calibration."""
    urdf = xacro.process_file(str(ROOT / "src/amr_description/urdf/amr.urdf.xacro")).toxml()
    robot = ET.fromstring(urdf)
    if collision_width is not None:
        for side in ("left", "right"):
            robot.find(f"link[@name='{side}_wheel_link']/collision/geometry/cylinder").set(
                "length", str(collision_width)
            )
    output.joinpath("robot.urdf").write_text(ET.tostring(robot, encoding="unicode"))
    geometry = {}
    for side in ("left", "right"):
        joint = robot.find(f"joint[@name='{side}_wheel_joint']/origin")
        geometry[side + "_joint_xyz"] = list(map(float, joint.get("xyz").split()))
    geometry["wheel_width_m"] = float(
        robot.find("link[@name='left_wheel_link']/collision/geometry/cylinder").get("length")
    )
    geometry["radius_m"] = float(
        robot.find("link[@name='left_wheel_link']/collision/geometry/cylinder").get("radius")
    )
    result = subprocess.run(
        ["gz", "sdf", "-p", str(output / "robot.urdf")], text=True, capture_output=True, check=True
    )
    output.joinpath("conversion.log").write_text(result.stderr)
    model = ET.fromstring(result.stdout).find("model")
    model.set("name", "track_test_robot")
    for link in model.findall("link"):
        for element in list(link):
            if element.tag in ("sensor", "visual"):
                link.remove(element)
    drive = model.find("plugin[@name='gz::sim::systems::DiffDrive']")
    if track is not None:
        drive.find("wheel_separation").text = str(track)
    geometry["drive_track_m"] = float(drive.findtext("wheel_separation"))
    sdf = ET.fromstring("""<sdf version="1.9"><world name="track_validation">
      <physics name="physics" type="ignored"><max_step_size>0.001</max_step_size>
        <real_time_factor>3</real_time_factor></physics>
      <gravity>0 0 -9.8</gravity>
      <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
      <model name="floor"><static>true</static><link name="floor">
        <collision name="floor"><geometry><plane><normal>0 0 1</normal>
          <size>100 100</size></plane></geometry><surface><friction><ode>
          <mu>1</mu><mu2>1</mu2></ode></friction></surface></collision>
      </link></model>
    </world></sdf>""")
    ET.SubElement(model, "pose").text = "0 0 0.05 0 0 0"
    sdf.find("world").append(copy.deepcopy(model))
    sdf.find("world/physics/max_step_size").text = str(step)
    path = output / "world.sdf"
    ET.ElementTree(sdf).write(path, encoding="unicode")
    return path, geometry


def sample(message):
    stamp = message.header.stamp
    p, q = message.pose.position, message.pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return [stamp.sec + stamp.nsec * 1e-9, p.x, p.y, yaw]


def measure(rows, start, end):
    data = np.array(rows)
    data = data[np.argsort(data[:, 0], kind="stable")]
    if data[0, 0] > start or data[-1, 0] < end:
        raise RuntimeError("odometry does not cover measurement interval")
    inside = data[(data[:, 0] >= start) & (data[:, 0] <= end)]
    if len(inside) < 100 or np.max(np.diff(inside[:, 0])) > 0.1:
        raise RuntimeError("insufficient or discontinuous odometry")
    yaw = np.unwrap(data[:, 3])
    delta = [
        np.interp(end, data[:, 0], values) - np.interp(start, data[:, 0], values)
        for values in (data[:, 1], data[:, 2], yaw)
    ]
    return {"distance_m": math.hypot(*delta[:2]), "yaw_rad": delta[2]}


def run(track, output, step, collision_width):
    # Set before importing Gazebo transport; partition separates all commands
    # and measurements from any other running Gazebo instance.
    os.environ["GZ_PARTITION"] = "wheel_track_" + uuid.uuid4().hex
    from gz.transport13 import Node
    from gz.msgs10.odometry_pb2 import Odometry
    from gz.msgs10.twist_pb2 import Twist

    output.mkdir(parents=True)
    world, geometry = make_world(track, output, step, collision_width)
    track = geometry["drive_track_m"]
    node = Node()
    rows = {"ground_truth": [], "wheel": []}
    for key, topic in (("ground_truth", "/ground_truth/odom"), ("wheel", "/wheel/odom")):
        if not node.subscribe(Odometry, topic, lambda msg, key=key: rows[key].append(sample(msg))):
            raise RuntimeError("cannot subscribe to " + topic)
    pub = node.advertise("/cmd_vel", Twist)
    phases = [
        ("straight", 0.1, 0),
        ("ccw_slow", 0, 0.3),
        ("cw_slow", 0, -0.3),
        ("ccw", 0, 0.5),
        ("cw", 0, -0.5),
    ]
    log = (output / "server.log").open("w")
    server = subprocess.Popen(
        ["gz", "sim", "-s", "-r", str(world)],
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    intervals = []
    try:
        deadline = time.monotonic() + 90
        while not all(rows.values()):
            if server.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("server startup failed; see server.log")
            time.sleep(0.01)
        initial = rows["ground_truth"][-1][0]
        phase_index = -1
        while True:
            if server.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("server stopped or trial timed out")
            sim = rows["ground_truth"][-1][0]
            elapsed = sim - initial - 3  # settle before first motion
            index = int(elapsed // 12) if elapsed >= 0 else -1
            if index >= len(phases):
                break
            command = Twist()
            if index >= 0 and elapsed % 12 < 10:
                name, v, w = phases[index]
                command.linear.x, command.angular.z = v, w
                if index != phase_index:
                    start = initial + 3 + index * 12
                    intervals.append((name, start + 2, start + 9.5))
                    phase_index = index
            pub.publish(command)
            time.sleep(0.003)
        pub.publish(Twist())
    finally:
        pub.publish(Twist())
        os.killpg(server.pid, signal.SIGINT)
        try:
            server.wait(timeout=8)
        except subprocess.TimeoutExpired:
            os.killpg(server.pid, signal.SIGKILL)
            server.wait()
        log.close()
        for key, values in rows.items():
            with (output / (key + ".csv")).open("w") as handle:
                writer = csv.writer(handle)
                writer.writerow(["time_s", "x_m", "y_m", "yaw_rad"])
                writer.writerows(list(values))
    results = []
    for name, start, end in intervals:
        gt = measure(rows["ground_truth"], start, end)
        odom = measure(rows["wheel"], start, end)
        item = {"motion": name, "start_s": start, "end_s": end, "ground_truth": gt, "wheel": odom}
        if name != "straight":
            if abs(gt["yaw_rad"]) < 0.5:
                raise RuntimeError("body did not rotate sufficiently")
            item["effective_track_m"] = track * odom["yaw_rad"] / gt["yaw_rad"]
            item["yaw_error_percent"] = 100 * (odom["yaw_rad"] / gt["yaw_rad"] - 1)
            item["recomputed_yaw_rad"] = {str(b): odom["yaw_rad"] * track / b for b in (0.5, 0.55)}
        else:
            if gt["distance_m"] < 0.3:
                raise RuntimeError("body did not translate sufficiently")
            item["distance_error_percent"] = 100 * (odom["distance_m"] / gt["distance_m"] - 1)
        results.append(item)
    summary = {
        "status": "COMPLETE",
        "plugin_track_m": track,
        "physics_step_s": step,
        "geometry": geometry,
        "partition": os.environ["GZ_PARTITION"],
        "world": "isolated flat plane; source collisions/inertias; no sensors",
        "measurement": "common simulation timestamps; unwrapped pose yaw; "
        "first 2 s of each command excluded",
        "results": results,
    }
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    print(json.dumps(summary, indent=2), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--track",
        type=float,
        choices=(0.5, 0.55),
        help="override drive track; defaults to source Xacro configuration",
    )
    parser.add_argument(
        "--output", type=Path, required=True, help="new directory for raw data, world and summary"
    )
    parser.add_argument(
        "--step",
        type=float,
        choices=(0.001, 0.004),
        default=0.004,
        help="physics step; default matches restaurant main world",
    )
    parser.add_argument(
        "--collision-width",
        type=float,
        choices=(0.025, 0.05, 0.075),
        help="optional wheel collision width control; keeps joint "
        "positions and inertias unchanged",
    )
    args = parser.parse_args()
    run(args.track, args.output, args.step, args.collision_width)
