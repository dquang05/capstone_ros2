"""Isolated parallel filters and same-window analysis for Benchmark 02."""

import copy
import csv
import json
import math
from pathlib import Path
import subprocess
import tempfile
import signal
import numpy as np
import yaml
from analysis import interpolate, relative, wrap


def configs(root):
    a = copy.deepcopy(
        yaml.safe_load((root / "src/amr_localization/config/ekf.yaml").read_text())[
            "ekf_filter_node"
        ]["ros__parameters"]
    )
    a["initial_estimate_covariance"] = [float(v) for v in a["initial_estimate_covariance"]]
    a.update(publish_tf=False, use_sim_time=True)
    b = copy.deepcopy(a)
    overlay = yaml.safe_load((root / "src/amr_localization/config/ekf_no_yaw.yaml").read_text())[
        "ekf_filter_node"
    ]["ros__parameters"]
    b.update(overlay)
    assert [i for i, (x, y) in enumerate(zip(a["imu0_config"], b["imu0_config"])) if x != y] == [5]
    assert all(a[k] == b[k] for k in a if k != "imu0_config")
    return a, b


class Comparison:
    """Manage two isolated EKF instances and synchronized comparison outputs."""

    def __init__(self, node, root, odom_type, joint_type):
        from rcl_interfaces.srv import GetParameters

        self.node = node
        self.spec = configs(root)
        self.rows = []
        self.joints = []
        self.files = []
        self.writers = {}
        self.procs = []
        self.futures = {}
        self.snapshots = {}
        self.logs = {}
        self.temp = tempfile.TemporaryDirectory(prefix="ekf_comparison_")
        self.clients = {}
        self.srv = GetParameters
        try:
            for name, params in zip(("benchmark_baseline", "benchmark_no_yaw"), self.spec):
                if any(n == name for n, ns in node.get_node_names_and_namespaces()):
                    raise RuntimeError("comparison node already exists: " + name)
                f = Path(self.temp.name) / (name + ".yaml")
                f.write_text(yaml.safe_dump({name: {"ros__parameters": params}}))
                log = open(Path(self.temp.name) / (name + ".log"), "w+")
                self.logs[name] = log
                self.procs.append(
                    subprocess.Popen(
                        [
                            "ros2",
                            "run",
                            "robot_localization",
                            "ekf_node",
                            "--ros-args",
                            "-r",
                            "__node:=" + name,
                            "--params-file",
                            str(f),
                            "-r",
                            "odometry/filtered:=/" + name + "/odometry",
                        ],
                        stdout=log,
                        stderr=subprocess.STDOUT,
                        start_new_session=True,
                    )
                )
                self.clients[name] = node.create_client(
                    GetParameters, "/" + name + "/get_parameters"
                )
            from rclpy.qos import qos_profile_sensor_data

            self.sub = node.create_subscription(
                odom_type, "/benchmark_no_yaw/odometry", self.callback, qos_profile_sensor_data
            )
            self.jsub = node.create_subscription(
                joint_type, "/joint_states", self.joint_callback, qos_profile_sensor_data
            )
        except Exception:
            self.close()
            raise

    def ready(self):
        for (name, client), spec in zip(self.clients.items(), self.spec):
            if name not in self.futures and client.service_is_ready():
                self.futures[name] = client.call_async(self.srv.Request(names=list(spec)))
            f = self.futures.get(name)
            if f and f.done() and name not in self.snapshots:
                from rclpy.parameter import parameter_value_to_python

                actual = {k: parameter_value_to_python(v) for k, v in zip(spec, f.result().values)}
                if actual != spec:
                    raise RuntimeError("runtime parameter mismatch: " + name)
                self.snapshots[name] = actual
        return len(self.snapshots) == 2 and self.node.clock is not None and self.rows

    def callback(self, m):
        import time

        self.last_wall = time.monotonic()
        q = m.pose.pose.orientation
        p = m.pose.pose.position
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        s = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        row = [s, p.x, p.y, yaw, m.twist.twist.linear.x, m.twist.twist.angular.z]
        self.last_frame = (m.header.frame_id, m.child_frame_id)
        if self.node.run_start is not None:
            self.rows.append(row)
            if "ekf_no_yaw" in self.writers:
                self.writers["ekf_no_yaw"].writerow(row)
                self.files[0].flush()
        else:
            self.rows[:] = [row]

    def joint_callback(self, m):
        if self.node.run_start is None:
            return
        if "joint_states" not in self.writers:
            return
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        for i, name in enumerate(m.name):
            self.writers["joint_states"].writerow(
                [
                    t,
                    name,
                    m.position[i] if i < len(m.position) else "",
                    m.velocity[i] if i < len(m.velocity) else "",
                ]
            )
        self.files[1].flush()

    def open(self, path):
        self.rows = []
        for name, header in [
            ("ekf_no_yaw", ["time_s", "x_m", "y_m", "yaw_rad", "vx_mps", "wz_radps"]),
            ("joint_states", ["time_s", "joint_name", "position_rad", "velocity_radps"]),
        ]:
            f = (path / (name + ".txt")).open("w", newline="", encoding="utf-8")
            self.files.append(f)
            w = csv.writer(f, delimiter="\t")
            w.writerow(header)
            self.writers[name] = w
        (path / "ekf_runtime_parameters.yaml").write_text(yaml.safe_dump(self.snapshots))
        graph = {}
        for t in [
            "/wheel/odom",
            "/imu/data",
            "/ground_truth/odom",
            "/benchmark_baseline/odometry",
            "/benchmark_no_yaw/odometry",
            "/tf",
            "/joint_states",
        ]:
            graph[t] = {
                "publishers": [e.node_name for e in self.node.get_publishers_info_by_topic(t)],
                "subscribers": [e.node_name for e in self.node.get_subscriptions_info_by_topic(t)],
            }
        (path / "topic_graph.yaml").write_text(yaml.safe_dump(graph))

    def close(self):
        for f in self.files:
            f.close()
        for proc in self.procs:
            if proc.poll() is None:
                import os

                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
        for f in self.logs.values():
            f.close()
        self.temp.cleanup()

    def analyze(self, path, rows):
        arrays = [
            np.asarray(rows[n], float) for n in ["ground_truth", "wheel_odom", "ekf_odom"]
        ] + [np.asarray(self.rows, float)]
        if any(len(a) < 10 for a in arrays):
            raise ValueError("comparison requires >=10 samples from all four sources")
        start = max(a[0, 0] for a in arrays)
        end = min(a[-1, 0] for a in arrays)
        t = arrays[0][:, 0]
        t = t[(t >= start) & (t < end)]
        sampled = [interpolate(a, t) for a in arrays]
        valid = np.logical_and.reduce([v for _, v in sampled])
        t = t[valid]
        poses = [p[valid] for p, _ in sampled]
        if len(t) < 10:
            raise ValueError("comparison has <10 common samples")
        origin = poses[1][0].copy()
        self.alignment = {
            "gt_start_world": poses[0][0].tolist(),
            "shared_odom_start_from_wheel": origin.tolist(),
            "window_start_s": float(t[0]),
            "window_end_s": float(t[-1]),
            "max_interpolation_gap_s": 0.15,
        }
        poses = [
            relative(p, poses[0][0].copy() if i == 0 else origin) for i, p in enumerate(poses)
        ]
        columns = [t, t - t[0]]
        header = ["time_s", "elapsed_s"]
        metrics = {"valid_samples": len(t)}
        errs = []
        for name, p in zip(["ground_truth", "wheel", "baseline", "no_yaw"], poses):
            columns.extend(p.T)
            header.extend(name + "_" + s for s in ["x_m", "y_m", "yaw_rad"])
        for name, p in zip(["wheel", "baseline", "no_yaw"], poses[1:]):
            pe = np.linalg.norm(p[:, :2] - poses[0][:, :2], axis=1)
            ye = wrap(p[:, 2] - poses[0][:, 2])
            errs.extend([pe, ye])
            metrics[name] = {
                "position_rmse_mm": float(np.sqrt(np.mean(pe**2)) * 1000),
                "yaw_rmse_deg": float(np.rad2deg(np.sqrt(np.mean(ye**2)))),
                "max_position_mm": float(pe.max() * 1000),
                "max_yaw_deg": float(np.rad2deg(abs(ye).max())),
            }
        for filename, values, h in [
            ("trajectory_aligned.txt", columns, header),
            (
                "errors.txt",
                [t, *errs],
                ["time_s"]
                + [
                    n + "_" + s
                    for n in ["wheel", "baseline", "no_yaw"]
                    for s in ["position_error_m", "yaw_error_rad"]
                ],
            ),
        ]:
            with (path / filename).open("w", newline="", encoding="utf-8") as f:
                w = csv.writer(f, delimiter="\t")
                w.writerow(h)
                w.writerows(np.column_stack(values))
        imu = np.genfromtxt(path / "imu.txt", delimiter="\t", names=True)
        ig = (t >= imu["time_s"][0]) & (t <= imu["time_s"][-1])
        it = t[ig]
        if len(it):
            iy = np.interp(it, imu["time_s"], np.unwrap(imu["yaw_rad"]))
            gy = np.interp(it, arrays[0][:, 0], np.unwrap(arrays[0][:, 3]))
            res = wrap((iy - iy[0]) - (gy - gy[0]))
            metrics["imu_relative_yaw"] = {
                "samples": len(it),
                "rmse_deg": float(np.rad2deg(np.sqrt(np.mean(res**2)))),
            }
        for label, source, column in [
            ("wheel", arrays[1], 5),
            ("baseline", arrays[2], 5),
            ("no_yaw", arrays[3], 5),
        ]:
            rate = np.interp(t, source[:, 0], source[:, column])
            gt_rate = np.interp(t, arrays[0][:, 0], arrays[0][:, 5])
            metrics[label]["angular_rate_vs_gt_rmse_radps"] = float(
                np.sqrt(np.mean((rate - gt_rate) ** 2))
            )
        if len(it):
            gyro = np.interp(it, imu["time_s"], imu["wz_radps"])
            gt_rate = np.interp(it, arrays[0][:, 0], arrays[0][:, 5])
            metrics["gyro_z_vs_gt"] = {
                "samples": len(it),
                "rmse_radps": float(np.sqrt(np.mean((gyro - gt_rate) ** 2))),
            }
        (path / "ekf_baseline.txt").write_bytes((path / "ekf_odom.txt").read_bytes())
        return metrics
