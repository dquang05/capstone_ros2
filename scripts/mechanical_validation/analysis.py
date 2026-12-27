"""Pose-based mechanical measurements with explicit sampling and acceptance rules."""

import csv
import json
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

THRESHOLDS = {
    "longitudinal_tip_m_s2": 3.345,
    "lateral_tip_m_s2": 3.973,
    "lateral_grip_m_s2": 2.888,
}


def read_csv(path):
    with Path(path).open() as handle:
        return list(csv.DictReader(handle))


def circle_fit(x, y):
    """Algebraic least-squares circle, suitable for a measured complete lap."""
    x, y = np.asarray(x), np.asarray(y)
    solution, _, rank, _ = np.linalg.lstsq(
        np.column_stack((2 * x, 2 * y, np.ones_like(x))), x * x + y * y, rcond=None
    )
    if rank < 3:
        raise ValueError("circle fit is degenerate")
    cx, cy, constant = solution
    radius = math.sqrt(constant + cx * cx + cy * cy)
    residual = np.hypot(x - cx, y - cy) - radius
    return {
        "center_x_m": float(cx),
        "center_y_m": float(cy),
        "radius_m": radius,
        "radial_rmse_m": float(np.sqrt(np.mean(residual**2))),
    }


def derive(rows, commands, start, baseline_end):
    """Differentiate 50 Hz 3D poses; retain raw plugin twists and causal commands."""
    t = np.array([row[0] for row in rows])
    if len(t) < 20 or np.any(np.diff(t) <= 0):
        raise ValueError("insufficient or non-monotonic pose timestamps")
    if np.max(np.diff(t)) > 0.041:
        raise ValueError("pose gap exceeds two 50 Hz periods")
    values = np.array(rows, dtype=float)
    rotations = Rotation.from_quat(values[:, 4:8])
    euler = rotations.as_euler("xyz")
    yaw = np.unwrap(euler[:, 2])
    world_velocity = np.gradient(values[:, 1:4], t, axis=0, edge_order=2)
    body_velocity = rotations.inv().apply(world_velocity)
    v = body_velocity[:, 0]
    w = np.gradient(yaw, t, edge_order=2)
    acceleration = np.gradient(v, t, edge_order=2)
    # Five samples at 50 Hz span 0.08 s. Local linear slopes avoid overshoot
    # from a quadratic smoother near ramp corners. Raw maxima remain primary.
    acceleration_filtered = np.array(
        [
            np.polyfit(
                t[max(0, i - 2) : min(len(t), i + 3)] - t[i],
                v[max(0, i - 2) : min(len(t), i + 3)],
                1,
            )[0]
            for i in range(len(t))
        ]
    )
    baseline = (t >= baseline_end - 1) & (t < baseline_end)
    if baseline.sum() < 20:
        raise ValueError("missing one-second stationary baseline")
    roll0, pitch0 = np.median(euler[baseline, :2], axis=0)
    cmd = np.array(commands, dtype=float)
    # Commands apply forward from receipt time, never from a future sample.
    indices = np.searchsorted(cmd[:, 0], t, side="right") - 1
    selected = cmd[np.maximum(indices, 0), 1:]
    selected[indices < 0] = 0
    return {
        "sim_time_s": t,
        "elapsed_s": t - start,
        "x_m": values[:, 1],
        "y_m": values[:, 2],
        "z_m": values[:, 3],
        "qx": values[:, 4],
        "qy": values[:, 5],
        "qz": values[:, 6],
        "qw": values[:, 7],
        "roll_rad": euler[:, 0],
        "pitch_rad": euler[:, 1],
        "yaw_unwrapped_rad": yaw,
        "roll_delta_rad": euler[:, 0] - roll0,
        "pitch_delta_rad": euler[:, 1] - pitch0,
        "v_actual_m_s": v,
        "vy_actual_m_s": body_velocity[:, 1],
        "w_actual_rad_s": w,
        "a_long_raw_m_s2": acceleration,
        "a_long_filtered_m_s2": acceleration_filtered,
        "lateral_vw_m_s2": np.abs(v * w),
        "plugin_vx_m_s": values[:, 8],
        "plugin_vy_m_s": values[:, 9],
        "plugin_vz_m_s": values[:, 10],
        "plugin_wx_rad_s": values[:, 11],
        "plugin_wy_rad_s": values[:, 12],
        "plugin_wz_rad_s": values[:, 13],
        "v_requested_m_s": selected[:, 0],
        "w_requested_rad_s": selected[:, 1],
        "v_limited_m_s": selected[:, 2],
        "w_limited_rad_s": selected[:, 3],
        "wheel_left_m_s": selected[:, 4],
        "wheel_right_m_s": selected[:, 5],
    }, {"roll_rad": float(roll0), "pitch_rad": float(pitch0)}


def write_columns(path, data):
    with Path(path).open("w") as handle:
        writer = csv.writer(handle)
        writer.writerow(data.keys())
        writer.writerows(zip(*data.values()))


def evaluate(output):
    """Regenerate metrics and CSVs using only persisted raw observations."""
    output = Path(output)
    meta = json.loads((output / "metadata.json").read_text())
    rows = [
        [float(value) for value in row.values()] for row in read_csv(output / "ground_truth.csv")
    ]
    commands = [
        [float(value) for value in row.values()] for row in read_csv(output / "commands.csv")
    ]
    target_v = meta.get("targets", {}).get("v_m_s", 0.75)
    target_w = meta.get("targets", {}).get("w_rad_s", 0.8)
    speed_bound = meta["limiter"]["wheel_speed_m_s"]
    events = json.loads((output / "events.json").read_text())
    times = {event["event"]: event["sim_time_s"] for event in events}
    start, end = times["motion_start"], times.get("recording_end", rows[-1][0])
    data, baseline = derive(rows, commands, rows[0][0], start)
    t = data["sim_time_s"]
    moving = (t >= start) & (t <= times.get("stopped", end))
    final = t >= end - 1
    cmd = np.array(commands)
    wheel_peak = float(np.max(np.abs(cmd[:, -2:])))
    wheel_acceleration_peak = float(
        np.max(np.abs(np.diff(cmd[:, -2:], axis=0) / np.diff(cmd[:, 0])[:, None]))
    )
    rotations = Rotation.from_quat(
        np.column_stack([data[key] for key in ("qx", "qy", "qz", "qw")])
    )
    com_heights = (
        data["z_m"]
        + rotations.apply(np.tile(meta["model"]["com_base_footprint_m"], (len(t), 1)))[:, 2]
    )
    summary = {
        "scenario": meta["scenario"],
        "status": "COMPLETE",
        "model": meta["model"],
        "thresholds": THRESHOLDS,
        "baseline": baseline,
        "pose_samples": len(t),
        "maximum_sample_gap_s": float(np.max(np.diff(t))),
        "final_max_abs_speed_m_s": float(np.max(np.abs(data["v_actual_m_s"][final]))),
        "final_max_abs_yaw_rate_rad_s": float(np.max(np.abs(data["w_actual_rad_s"][final]))),
        "final_roll_delta_rad": float(np.median(data["roll_delta_rad"][final])),
        "final_pitch_delta_rad": float(np.median(data["pitch_delta_rad"][final])),
        "max_abs_roll_delta_rad": float(np.max(np.abs(data["roll_delta_rad"][moving]))),
        "max_abs_pitch_delta_rad": float(np.max(np.abs(data["pitch_delta_rad"][moving]))),
        "settled_com_height_world_m": float(
            np.median(com_heights[(t >= start - 1) & (t < start)])
        ),
        "max_limited_wheel_speed_m_s": wheel_peak,
        "max_limited_wheel_acceleration_m_s2": wheel_acceleration_peak,
        "wheel_command_limits_verified": wheel_peak <= speed_bound + 1e-8
        and wheel_acceleration_peak <= 0.5 + 1e-8,
        "warnings": list(meta.get("warnings", [])),
        "contact_state": "UNVERIFIED: no contact-force or individual wheel-lift telemetry",
        "measurement": "3D pose finite differences, central differences internally; local 5-sample linear velocity slope reported separately; SI units",
    }
    settled = (
        summary["final_max_abs_speed_m_s"] < 0.005
        and summary["final_max_abs_yaw_rate_rad_s"] < 0.005
    )
    upright = (
        max(np.max(np.abs(data["roll_rad"][moving])), np.max(np.abs(data["pitch_rad"][moving])))
        < math.pi / 4
    )
    summary["upright_observation_criterion"] = (
        "No recorded absolute roll/pitch >= pi/4; final speed and angular-rate thresholds checked separately. Not a wheel-lift test."
    )
    summary["stationary_after_stop"] = bool(settled)
    summary["overturn_observed"] = bool(not upright)
    if meta["scenario"] == "longitudinal":
        accel = (t >= start) & (t < times.get("brake_start", end))
        brake = (t >= times.get("brake_start", end)) & moving
        summary.update(
            {
                "max_actual_speed_m_s": float(np.max(data["v_actual_m_s"][moving])),
                "target_1m_s_reached": "target_reached" in times,
                "steady_mean_speed_m_s": float(
                    np.mean(
                        data["v_actual_m_s"][
                            (t >= times.get("brake_start", end) - 0.8)
                            & (t < times.get("brake_start", end) - 0.1)
                        ]
                    )
                ),
                "max_acceleration_raw_m_s2": float(np.max(data["a_long_raw_m_s2"][accel])),
                "max_braking_raw_m_s2": (
                    float(-np.min(data["a_long_raw_m_s2"][brake])) if brake.any() else None
                ),
                "max_acceleration_filtered_m_s2": float(
                    np.max(data["a_long_filtered_m_s2"][accel])
                ),
                "max_braking_filtered_m_s2": (
                    float(-np.min(data["a_long_filtered_m_s2"][brake])) if brake.any() else None
                ),
            }
        )
        peak = max(summary["max_acceleration_raw_m_s2"], summary["max_braking_raw_m_s2"] or 0)
        summary["longitudinal_tip_threshold_ratio"] = peak / THRESHOLDS["longitudinal_tip_m_s2"]
        summary["longitudinal_design_acceleration_ratio"] = peak / 0.5
        if peak > 0.5 + 0.01:
            summary["warnings"].append(
                "Measured raw acceleration exceeds 0.50 m/s2; command ramp bounds are not measured-dynamics bounds."
            )
        accepted = summary["target_1m_s_reached"] and settled and upright
    else:
        if "lap_start" not in times or "lap_complete" not in times:
            summary["warnings"].append("No verified complete lap")
            steady = np.zeros_like(t, dtype=bool)
        else:
            steady = (t >= times["lap_start"]) & (t <= times["lap_complete"])
        if steady.sum() >= 20:
            yaw_lap = np.interp(times["lap_complete"], t, data["yaw_unwrapped_rad"]) - np.interp(
                times["lap_start"], t, data["yaw_unwrapped_rad"]
            )
            summary.update(
                {
                    "circle_fit": circle_fit(data["x_m"][steady], data["y_m"][steady]),
                    "lap_yaw_sweep_rad": float(yaw_lap),
                    "lap_duration_s": times["lap_complete"] - times["lap_start"],
                    "lap_mean_speed_m_s": float(np.mean(data["v_actual_m_s"][steady])),
                    "lap_mean_yaw_rate_rad_s": float(np.mean(data["w_actual_rad_s"][steady])),
                    "lap_max_abs_speed_error_m_s": float(
                        np.max(np.abs(data["v_actual_m_s"][steady] - target_v))
                    ),
                    "lap_max_abs_yaw_rate_error_rad_s": float(
                        np.max(np.abs(data["w_actual_rad_s"][steady] - target_w))
                    ),
                    "lap_speed_std_m_s": float(np.std(data["v_actual_m_s"][steady])),
                    "lap_yaw_rate_std_rad_s": float(np.std(data["w_actual_rad_s"][steady])),
                    "lap_speed_min_m_s": float(np.min(data["v_actual_m_s"][steady])),
                    "lap_speed_max_m_s": float(np.max(data["v_actual_m_s"][steady])),
                    "lap_yaw_rate_min_rad_s": float(np.min(data["w_actual_rad_s"][steady])),
                    "lap_yaw_rate_max_rad_s": float(np.max(data["w_actual_rad_s"][steady])),
                }
            )
        summary["complete_lap_verified"] = bool(
            steady.any() and summary["lap_yaw_sweep_rad"] >= 2 * math.pi - 1e-6
        )
        summary["steady_lap_verified"] = bool(
            summary["complete_lap_verified"]
            and "steady_start" in times
            and summary["lap_max_abs_speed_error_m_s"] <= 0.02 * target_v
            and summary["lap_max_abs_yaw_rate_error_rad_s"] <= 0.02 * target_w
        )
        summary["lap_window_note"] = (
            "Fit and lap_* values describe the full constant-command lap window; consult steady_lap_verified before claiming steady target tracking."
        )
        summary["max_lateral_vw_m_s2"] = float(np.max(data["lateral_vw_m_s2"][moving]))
        summary["lateral_tip_threshold_ratio"] = (
            summary["max_lateral_vw_m_s2"] / THRESHOLDS["lateral_tip_m_s2"]
        )
        summary["lateral_grip_threshold_ratio"] = (
            summary["max_lateral_vw_m_s2"] / THRESHOLDS["lateral_grip_m_s2"]
        )
        summary["max_abs_lateral_body_velocity_m_s"] = float(
            np.max(np.abs(data["vy_actual_m_s"][moving]))
        )
        wheel_file = output / "wheel_odom.csv"
        if wheel_file.exists():
            wheel = np.array(
                [[float(value) for value in row.values()] for row in read_csv(wheel_file)]
            )
            mask = (wheel[:, 0] >= times.get("lap_start", end)) & (
                wheel[:, 0] <= times.get("lap_complete", end)
            )
            if mask.any():
                summary["lap_wheel_odom_mean_speed_m_s"] = float(np.mean(wheel[mask, 8]))
                summary["lap_wheel_odom_mean_yaw_rate_rad_s"] = float(np.mean(wheel[mask, 13]))
        if meta.get("targets", {}).get("outer_wheel_rpm") is not None:
            add_joint_metrics(output, meta, data, summary, times)
        if "wheel_steady_start" in times:
            accepted = summary["pivot_lap_verified"] and settled and upright
        else:
            accepted = summary["steady_lap_verified"] and settled and upright
        if not summary["steady_lap_verified"]:
            summary["warnings"].append(
                "Complete commanded lap is not a verified steady target lap within 2% tolerances; do not claim target tracking."
            )
    summary["motion_requirements_met"] = bool(accepted)
    if not summary["wheel_command_limits_verified"]:
        summary["warnings"].append("Wheel command bounds were exceeded")
        accepted = False
        summary["motion_requirements_met"] = False
    if not accepted:
        summary["status"] = "MOTION_REQUIREMENTS_NOT_MET"
        summary["warnings"].append("Target motion or stationary/upright final condition not met")
    write_columns(output / "measurements.csv", data)
    (output / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary, data, times


def add_joint_metrics(output, meta, data, summary, times):
    """Append columns without changing existing MATLAB-compatible column names."""
    radius = meta["targets"]["radius_m"]
    factor = 60 / (2 * math.pi * radius)
    data["wheel_left_command_rpm"] = data["wheel_left_m_s"] * factor
    data["wheel_right_command_rpm"] = data["wheel_right_m_s"] * factor
    joints = read_csv(output / "joint_states.csv")
    jt = np.array([float(row["sim_time_s"]) for row in joints])
    # Join joint measurements causally and reject stale (> two physics ticks) samples.
    indices = (
        np.searchsorted(jt, data["sim_time_s"], side="right") - 1
        if len(jt)
        else np.full(len(data["sim_time_s"]), -1)
    )
    for side in ("left", "right"):
        measured = np.full(len(indices), np.nan)
        if len(jt):
            source = np.array([float(row[side + "_velocity_rad_s"]) for row in joints])
            valid = (indices >= 0) & (
                data["sim_time_s"] - jt[np.maximum(indices, 0)] <= 0.008 + 1e-8
            )
            measured[valid] = source[indices[valid]]
        data["wheel_" + side + "_joint_rad_s"] = measured
        data["wheel_" + side + "_joint_rpm"] = measured * 60 / (2 * math.pi)
    lap = (data["sim_time_s"] >= times.get("lap_start", math.inf)) & (
        data["sim_time_s"] <= times.get("lap_complete", -math.inf)
    )
    target = meta["targets"]["outer_wheel_rpm"]
    if meta["targets"].get("inner_wheel_rpm") == 0:
        summary["inner_wheel_command_peak_abs_rpm"] = float(
            np.max(np.abs(data["wheel_left_command_rpm"]))
        )
        inner = data["wheel_left_joint_rpm"]
        summary["inner_wheel_joint_peak_abs_rpm"] = (
            float(np.nanmax(np.abs(inner))) if np.isfinite(inner).any() else None
        )
    summary["outer_wheel_command_peak_rpm"] = float(np.max(data["wheel_right_command_rpm"]))
    reached = np.abs(data["wheel_right_command_rpm"] - target) < 1e-6
    summary["outer_wheel_command_target_verified"] = bool(reached.any())
    summary["outer_wheel_command_first_target_time_s"] = (
        float(data["sim_time_s"][reached][0]) if reached.any() else None
    )
    # The lap endpoint is also brake_start: its causal command has already begun
    # decelerating. Exclude that boundary only from the constant-command check.
    command_lap = lap & (data["sim_time_s"] < times.get("lap_complete", -math.inf) - 1e-9)
    summary["outer_wheel_command_held_during_lap"] = bool(
        command_lap.any() and np.all(reached[command_lap])
    )
    if "wheel_steady_start" in times:
        tolerance = meta["acceptance"]["joint_tolerance_rpm"]
        summary["pivot_lap_verified"] = bool(
            summary["complete_lap_verified"]
            and summary["outer_wheel_command_held_during_lap"]
            and summary["inner_wheel_command_peak_abs_rpm"] <= 1e-6
            and np.all(np.abs(data["wheel_left_joint_rpm"][lap]) <= tolerance)
            and np.all(np.abs(data["wheel_right_joint_rpm"][lap] - target) <= tolerance)
        )
    summary["body_target_pair_within_2percent"] = bool(
        summary["complete_lap_verified"]
        and summary["lap_max_abs_speed_error_m_s"] <= 0.02 * meta["targets"]["v_m_s"]
        and summary["lap_max_abs_yaw_rate_error_rad_s"] <= 0.02 * meta["targets"]["w_rad_s"]
    )
    summary["body_forward_speed_within_2percent"] = bool(summary["complete_lap_verified"] and summary["lap_max_abs_speed_error_m_s"] <= 0.02*meta["targets"]["v_m_s"])
    summary["body_yaw_rate_within_2percent"] = bool(summary["complete_lap_verified"] and summary["lap_max_abs_yaw_rate_error_rad_s"] <= 0.02*meta["targets"]["w_rad_s"])
    summary["joint_velocity_coverage_lap"] = (
        float(np.mean(np.isfinite(data["wheel_right_joint_rpm"][lap]))) if lap.any() else 0.0
    )
    finite = lap & np.isfinite(data["wheel_right_joint_rpm"])
    summary["outer_wheel_joint_mean_rpm"] = (
        float(np.mean(data["wheel_right_joint_rpm"][finite])) if finite.any() else None
    )
    summary["outer_wheel_joint_peak_rpm"] = (
        float(np.max(data["wheel_right_joint_rpm"][finite])) if finite.any() else None
    )
    if not summary["steady_lap_verified"]:
        summary["warnings"].append(
            "Wheel-command target and measured body target are separate checks; body mismatch is not proof of limiter saturation. Exact contact mechanism UNVERIFIED."
        )
