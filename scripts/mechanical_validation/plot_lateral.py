#!/usr/bin/env python3
"""Export a standalone lateral run without regenerating the longitudinal trial."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import tempfile

os.environ.setdefault("MPLCONFIGDIR", tempfile.mkdtemp(prefix="amr_lateral_mpl_"))
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis import evaluate


def generate(output):
    output = Path(output)
    summary, data, events = evaluate(output)
    meta = json.loads((output / "metadata.json").read_text())
    target = meta["targets"]
    t = data["elapsed_s"]
    lap = (data["sim_time_s"] >= events["lap_start"]) & (
        data["sim_time_s"] <= events["lap_complete"]
    )
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.25})
    fig, axes = plt.subplots(3, 1, figsize=(8, 10), constrained_layout=True)
    axes[0].plot(data["x_m"], data["y_m"], color="0.7", label="Full trial")
    axes[0].plot(data["x_m"][lap], data["y_m"][lap], label="Measured lap")
    fit = summary["circle_fit"]
    angle = np.linspace(0, 2 * math.pi, 300)
    axes[0].plot(
        fit["center_x_m"] + fit["radius_m"] * np.cos(angle),
        fit["center_y_m"] + fit["radius_m"] * np.sin(angle),
        "--",
        label=f"Fit R={fit['radius_m']:.4f} m",
    )
    axes[0].set_aspect("equal", adjustable="datalim")
    axes[0].set(xlabel="World X (m)", ylabel="World Y (m)")
    axes[0].legend(fontsize=8)
    axes[1].plot(t, data["lateral_vw_m_s2"], label="Measured |vω|")
    axes[1].axhline(2.888, ls="--", color="tab:orange", label="Thesis adhesion: 2.888 m/s²")
    axes[1].axhline(3.973, ls="--", color="tab:red", label="Thesis tipping: 3.973 m/s²")
    axes[1].set_ylabel("|vω| (m/s²)")
    axes[1].legend(fontsize=8)
    axes[2].plot(t, data["roll_delta_rad"])
    axes[2].set(xlabel="Simulation elapsed time (s)", ylabel="Roll change (rad)")
    axes[2].ticklabel_format(axis="y", style="sci", scilimits=(-3, 3))
    for ax in axes[1:]:
        for key in ("motion_start", "lap_start", "lap_complete", "stopped"):
            ax.axvline(events[key] - data["sim_time_s"][0], ls=":", color="0.6", lw=0.8)
    fig.suptitle(
        f"Lateral trial: requested v={target['v_m_s']:.2f} m/s, ω={target['w_rad_s']:.6f} rad/s"
    )
    for ext in ("png", "pdf"):
        fig.savefig(output / f"figure2_lateral.{ext}", dpi=300)
    plt.close(fig)
    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True, constrained_layout=True)
    for ax, base, unit in ((axes[0], "v", "m/s"), (axes[1], "w", "rad/s")):
        for suffix, label in (
            ("requested", "Requested"),
            ("limited", "Limited"),
            ("actual", "3D pose"),
        ):
            key = f"{base}_{suffix}_{'m_s' if base=='v' else 'rad_s'}"
            ax.plot(t, data[key], label=label, lw=1)
        ax.set_ylabel(f"{'Forward' if base=='v' else 'Yaw'} velocity ({unit})")
        ax.legend(fontsize=8)
    for side in ("left", "right"):
        axes[2].plot(t, data[f"wheel_{side}_command_rpm"], "--", label=f"{side} command")
        axes[2].plot(t, data[f"wheel_{side}_joint_rpm"], label=f"{side} joint", lw=1)
    axes[2].set(xlabel="Simulation elapsed time (s)", ylabel="Wheel shaft speed (rpm)")
    axes[2].legend(fontsize=8)
    for ext in ("png", "pdf"):
        fig.savefig(output / f"wheel_and_body_tracking.{ext}", dpi=300)
    plt.close(fig)
    with (output / "summary.csv").open("w") as handle:
        writer = csv.writer(handle)
        writer.writerow(["metric_with_unit", "value"])
        for k, v in summary.items():
            if isinstance(v, (str, int, float, bool)):
                writer.writerow([k, v])
        for k, v in fit.items():
            writer.writerow(["circle_fit_" + k, v])
    pivot_metrics = ""
    if target.get("inner_wheel_rpm") == 0:
        pivot_metrics = (
            f"| Pivot lap verified at both shaft targets | {summary.get('pivot_lap_verified', 'UNVERIFIED')} |\n"
            f"| Peak absolute inner command (rpm) | {summary['inner_wheel_command_peak_abs_rpm']} |\n"
            f"| Peak absolute inner joint speed (rpm) | {summary['inner_wheel_joint_peak_abs_rpm']} |\n"
        )
    (output / "RESULTS.md").write_text(f"""# Lateral trial at a {target['outer_wheel_rpm']:g} rpm outer-wheel command

Mass: {meta['model']['mass_kg']} kg. COM: {meta['model']['com_base_footprint_m']} m.
No added payload. Source inertias, contacts, gravity, effective track and
physics timestep are unchanged from the earlier mechanical trial.
Effective DiffDrive and limiter track used: {meta['limiter']['track_m']:.6f} m.
Trial-local track override: {meta['model'].get('trial_drive_track_override_m')}.
Geometric wheel-center separation remains 0.50 m.

Requested body v={target['v_m_s']:.6f} m/s, omega={target['w_rad_s']:.6f} rad/s.
Per-wheel speed bound={meta['limiter']['wheel_speed_m_s']:.9f} m/s;
per-wheel acceleration/deceleration=0.50 m/s². This is a trial-local override.

| Independent check | Result |
|---|---|
| Outer-wheel command reaches target | {summary['outer_wheel_command_target_verified']} |
| Outer command held until braking | {summary['outer_wheel_command_held_during_lap']} |
| Body pair stays within 2% throughout measured lap | {summary['body_target_pair_within_2percent']} |
| At least one complete measured yaw lap | {summary['complete_lap_verified']} |

| Metric | Value |
|---|---:|
{pivot_metrics}| Maximum outer-wheel command (rpm) | {summary['outer_wheel_command_peak_rpm']:.6f} |
| Mean outer-wheel joint speed in lap (rpm) | {summary['outer_wheel_joint_mean_rpm']} |
| Joint sample coverage in lap | {summary['joint_velocity_coverage_lap']:.6f} |
| Lap mean forward speed (m/s) | {summary['lap_mean_speed_m_s']:.6f} |
| Lap mean yaw rate (rad/s) | {summary['lap_mean_yaw_rate_rad_s']:.6f} |
| Fitted radius (m) | {fit['radius_m']:.6f} |
| Radial fit RMSE (m) | {fit['radial_rmse_m']:.6f} |
| Measured yaw sweep (rad) | {summary['lap_yaw_sweep_rad']:.6f} |
| Maximum abs(v*omega) (m/s²) | {summary['max_lateral_vw_m_s2']:.6f} |
| Maximum absolute roll change (rad) | {summary['max_abs_roll_delta_rad']:.9g} |
| Stationary after stopping | {summary['stationary_after_stop']} |
| Body overturn observed | {summary['overturn_observed']} |

Status: {summary['status']}. The 2% check is applied to every pose-derived
velocity sample during the lap, separately from command or joint-speed checks.
The radius fit describes the actual trajectory even if target tracking fails.
Contact force, individual wheel lift and real suspension behavior remain
UNVERIFIED. Near-numerical rigid-model roll is not a real-robot tilt prediction.

Raw joint angular velocity is in joint_states.csv; causal, freshness-checked
joint columns are appended to measurements.csv. Existing MATLAB column names
are preserved. Raw pose/quaternion and raw Gazebo plugin twists remain separate.

Replot: python3 scripts/mechanical_validation/plot_lateral.py --input {output}
""")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    generate(parser.parse_args().input)
