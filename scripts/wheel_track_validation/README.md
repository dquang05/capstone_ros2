# Effective wheel-track validation

`run_test.py` expands the source robot, converts it to SDF, and starts a private
flat-floor Gazebo world. It retains physical joints, collisions, inertias, and
drive plugins, removing visuals/sensors. Each run has a private `GZ_PARTITION`;
commands go directly to DiffDrive without the ROS bridge, limiter, Nav2, or EKF.

## Controlled comparisons

After sourcing ROS 2 Jazzy, use a new output folder for each trial:

```bash
python3 scripts/wheel_track_validation/run_test.py --track 0.5 \
  --output benchmark/wheel_track/new_baseline
python3 scripts/wheel_track_validation/run_test.py --track 0.55 \
  --output benchmark/wheel_track/new_calibrated
python3 scripts/wheel_track_validation/run_test.py --track 0.5 \
  --collision-width 0.025 --output benchmark/wheel_track/new_width_control
python3 scripts/wheel_track_validation/run_test.py \
  --output benchmark/wheel_track/new_source_config
```

Omitting `--track` tests the source DiffDrive separation. Overrides operate on
a copied model, not the source Xacro. `--collision-width` changes collision
width in that trial only; joint centers and source files remain unchanged.

The runner compares wheel and independent body odometry over matching time
windows. Yaw is unwrapped and endpoints interpolated; missing coverage or
large sample gaps are rejected. It estimates:

```text
b_effective = b_configured * delta_yaw_wheel / delta_yaw_ground_truth
```

Outputs include the generated robot/world, conversion/runtime logs,
`ground_truth.csv`, `wheel.csv`, and `summary.json`. The geometric wheel-center
track is 0.50 m; the current effective drive/limiter track is 0.55 m. See
[calibration evidence and limitations](../../docs/WHEEL_TRACK_VALIDATION.md).

## Tests

```bash
python3 -m unittest discover -s scripts/wheel_track_validation -p 'test_*.py'
```

Tests check source track consistency without moving joints, multiple yaw
wraps, timestamp-grid differences, and missing/insufficient data rejection.
