#!/usr/bin/env python3
"""Regenerate two Word-ready scientific figures and a summary from raw trial CSVs."""

import argparse
import csv
import json
import math
import os
from pathlib import Path
import tempfile

os.environ.setdefault("MPLCONFIGDIR", tempfile.mkdtemp(prefix="amr_mechanical_mpl_"))
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from analysis import evaluate


def event_lines(axes, events, offset):
    for name in ("motion_start", "brake_start", "steady_start", "lap_complete", "stopped"):
        if name in events:
            for ax in axes:
                ax.axvline(events[name] - offset, color="0.65", lw=0.7, ls=":")


def generate(output):
    """Use SI labels and export lossless PNG at 300 dpi plus vector PDF."""
    output = Path(output)
    long, d1, e1 = evaluate(output / "longitudinal")
    lateral, d2, e2 = evaluate(output / "lateral")
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": 0.25})
    fig, axes = plt.subplots(3, 1, figsize=(8, 8), sharex=True, constrained_layout=True)
    t = d1["elapsed_s"]
    axes[0].plot(t, d1["v_requested_m_s"], "--", label="Requested", lw=1)
    axes[0].plot(t, d1["v_limited_m_s"], label="Wheel-limited", lw=1.4)
    axes[0].plot(t, d1["v_actual_m_s"], label="Measured (3D pose)", lw=1.2)
    axes[0].set_ylabel("Forward velocity (m/s)")
    axes[0].legend(loc="upper right", fontsize=8)
    axes[1].plot(t, d1["a_long_raw_m_s2"], label="Raw finite differences", alpha=0.75, lw=0.9)
    axes[1].plot(t, d1["a_long_filtered_m_s2"], label="5-sample local velocity slope", lw=1.1)
    axes[1].axhline(0.5, color="tab:red", ls="--", lw=0.8)
    axes[1].axhline(-0.5, color="tab:red", ls="--", lw=0.8)
    axes[1].set_ylabel("Longitudinal acceleration (m/s²)")
    axes[1].text(
        0.02,
        0.05,
        "Design: ±0.50 m/s²; thesis tip threshold: 3.345 m/s²",
        transform=axes[1].transAxes,
        fontsize=8,
    )
    axes[1].legend(fontsize=8, loc="upper right")
    axes[2].plot(t, d1["pitch_delta_rad"], color="tab:purple")
    axes[2].set_ylabel("Pitch change (rad)")
    axes[2].set_xlabel("Simulation elapsed time (s)")
    axes[2].ticklabel_format(axis="y", style="sci", scilimits=(-3, 3))
    event_lines(axes, e1, d1["sim_time_s"][0])
    fig.suptitle("Longitudinal acceleration and braking — 65 kg source model")
    for suffix in ("png", "pdf"):
        fig.savefig(output / f"figure1_longitudinal.{suffix}", dpi=300)
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(8, 10), constrained_layout=True)
    axes[0].plot(d2["x_m"], d2["y_m"], color="0.7", label="Full trial", lw=1)
    if "lap_start" in e2 and "lap_complete" in e2:
        mask = (d2["sim_time_s"] >= e2["lap_start"]) & (d2["sim_time_s"] <= e2["lap_complete"])
        axes[0].plot(d2["x_m"][mask], d2["y_m"][mask], label="Measured constant-command lap")
        fit = lateral["circle_fit"]
        theta = np.linspace(0, 2 * math.pi, 300)
        axes[0].plot(
            fit["center_x_m"] + fit["radius_m"] * np.cos(theta),
            fit["center_y_m"] + fit["radius_m"] * np.sin(theta),
            "--",
            lw=0.8,
            label=f"Circle fit: R = {fit['radius_m']:.4f} m",
        )
    axes[0].set_aspect("equal", adjustable="datalim")
    axes[0].set_xlabel("World X (m)")
    axes[0].set_ylabel("World Y (m)")
    axes[0].legend(fontsize=8, loc="upper right")
    t = d2["elapsed_s"]
    axes[1].plot(t, d2["lateral_vw_m_s2"], label="Measured |vω|")
    axes[1].axhline(0.6, ls="--", color="0.5", label="Target: 0.60 m/s²")
    axes[1].set_ylabel("|vω| (m/s²)")
    axes[1].text(
        0.02,
        0.05,
        "Thesis grip threshold: 2.888 m/s²; tip threshold: 3.973 m/s²",
        transform=axes[1].transAxes,
        fontsize=8,
    )
    axes[1].legend(fontsize=8, loc="upper right")
    axes[2].plot(t, d2["roll_delta_rad"], color="tab:purple")
    axes[2].set_ylabel("Roll change (rad)")
    axes[2].set_xlabel("Simulation elapsed time (s)")
    axes[2].ticklabel_format(axis="y", style="sci", scilimits=(-3, 3))
    event_lines(axes[1:], e2, d2["sim_time_s"][0])
    fig.suptitle("Circular motion — v = 0.75 m/s, ω = 0.80 rad/s requested")
    for suffix in ("png", "pdf"):
        fig.savefig(output / f"figure2_lateral.{suffix}", dpi=300)
    plt.close(fig)
    entries = []
    for name, summary in (("longitudinal", long), ("lateral", lateral)):
        for key, value in summary.items():
            if isinstance(value, (int, float, str, bool)):
                entries.append([name, key, value])
        if "circle_fit" in summary:
            entries.extend(
                [name, "circle_fit_" + key, value] for key, value in summary["circle_fit"].items()
            )
    with (output / "summary.csv").open("w") as handle:
        writer = csv.writer(handle)
        writer.writerow(["scenario", "metric_with_unit", "value"])
        writer.writerows(entries)
    (output / "summary.json").write_text(
        json.dumps({"longitudinal": long, "lateral": lateral}, indent=2) + "\n"
    )
    report = f"""# Mechanical validation results

## Model and scope

Mass: {long['model']['mass_kg']:.3f} kg. Nominal COM in base_footprint:
{long['model']['com_base_footprint_m']} m. Three tray links already total 15 kg;
no additional payload is added. This does not separately model an empty tray
plus food. The source model has rigid spherical casters, no suspension.
Gravity: 9.8 m/s². Physics step: {long['model']['physics_step_s']:.3f} s.
Effective track: 0.55 m; geometric track: 0.50 m; wheel radius: 0.075 m.
3D source: {long['model']['pose_source']}.

## Measured results

| Metric | Longitudinal trial | Circular trial |
|---|---:|---:|
| Status | {long['status']} | {lateral['status']} |
| Mean hold / measured lap speed (m/s) | {long['steady_mean_speed_m_s']:.6f} | {lateral.get('lap_mean_speed_m_s', float('nan')):.6f} |
| Maximum raw forward acceleration (m/s²) | {long['max_acceleration_raw_m_s2']:.6f} | — |
| Maximum raw braking magnitude (m/s²) | {long['max_braking_raw_m_s2']:.6f} | — |
| Maximum absolute pitch change (rad) | {long['max_abs_pitch_delta_rad']:.9g} | — |
| Mean measured lap yaw rate (rad/s) | — | {lateral.get('lap_mean_yaw_rate_rad_s', float('nan')):.6f} |
| Measured lap fitted radius (m) | — | {lateral.get('circle_fit', {}).get('radius_m', float('nan')):.6f} |
| Measured lap yaw sweep (rad) | — | {lateral.get('lap_yaw_sweep_rad', float('nan')):.6f} |
| Maximum measured abs(vω) (m/s²) | — | {lateral['max_lateral_vw_m_s2']:.6f} |
| Maximum absolute roll change (rad) | — | {lateral['max_abs_roll_delta_rad']:.9g} |
| Stationary after stopping | {long['stationary_after_stop']} | {lateral['stationary_after_stop']} |
| Overturn observed | {long['overturn_observed']} | {lateral['overturn_observed']} |

## Interpretation

Full measured lap verified: {lateral['complete_lap_verified']}.
Steady target lap verified within 2% of requested velocities:
{lateral['steady_lap_verified']}. A complete yaw sweep alone does not establish
steady tracking. Full-lap speed range is {lateral['lap_speed_min_m_s']:.6f} to
{lateral['lap_speed_max_m_s']:.6f} m/s; yaw-rate range is
{lateral['lap_yaw_rate_min_rad_s']:.6f} to {lateral['lap_yaw_rate_max_rad_s']:.6f} rad/s.
The circle fit summarizes that actual path, not an imposed perfect circle.

The longitudinal peak acceleration/braking magnitude is
{long['longitudinal_design_acceleration_ratio']:.4f} times the 0.50 m/s² design
value and {long['longitudinal_tip_threshold_ratio']:.4f} times the supplied
3.345 m/s² tip threshold. Raw finite-difference maxima are primary; 5-sample local-linear slope
results are stored separately, never substituted silently.
The circular peak abs(vω) is {lateral['lateral_tip_threshold_ratio']:.4f} times
3.973 m/s² and {lateral['lateral_grip_threshold_ratio']:.4f} times 2.888 m/s².
These supplied thresholds use the thesis assumptions, not the actual model COM.
Mass is 15 kg below the 80 kg sizing case; nominal COM is 0.03288 m above the
SolidWorks 0.28 m value and 0.18712 m below the conservative 0.50 m value.

Body attitudes and final motion support conclusions only for these runs.
No contact-force telemetry is collected, so inner-wheel load/lift, suspension
compression, and hardware overturn or adhesion margins remain unverified.
The abs(vω) metric is the requested kinematic lateral measure, not a direct
measurement of contact forces or a separate certification of no slip.

## Reproducibility

Each scenario directory contains raw quaternion/position/twist CSV, command
CSV, derived measurement CSV, source/model hashes, phase events, run_log.txt,
and unmodified Gazebo stdout/stderr in server.log. Existing configurations
are unchanged. Frames, derivative methods, tolerances and commit identity
are recorded in metadata.json. Script additions are uncommitted at run time;
source hashes identify their exact contents.

Figures: figure1_longitudinal.png and figure2_lateral.png (300 dpi); PDFs
provide vector copies. Replot with:

```bash
python3 scripts/mechanical_validation/plot_results.py --input {output}
```
"""
    (output / "RESULTS.md").write_text(report)
    print(f"Figures and summary saved to {output}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, required=True)
    generate(parser.parse_args().input)
