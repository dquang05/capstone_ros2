# SLAM validation

This directory separates manual mapping capture from offline map evaluation.
A capture marked `COMPLETE` is not automatically an accurate map or a detected
loop closure.

## Manual mapping capture

Use two sourced terminals from the workspace root. Terminal 1:

```bash
ros2 launch "$PWD/scripts/slam_validation/manual_mapping.launch.py" gui:=false
```

This profile combines the main restaurant, base EKF plus `ekf_no_yaw.yaml`,
asynchronous SLAM Toolbox, and its own RViz layout. It differs from standard
`amr_bringup` mapping, which uses the base EKF alone.

Terminal 2 must be interactive:

```bash
python3 scripts/slam_validation/run_mapping.py
```

The runner validates readiness and runtime settings, records data, and owns a
keyboard teleoperation child process with speed 0.15 m/s and turn 0.3 rad/s.
Do not start another teleop process on the same command topic. On finalization
it confirms stop, saves the occupancy grid and serialized pose graph, and
writes metadata in a new `benchmark/slam/run_*/` directory.

`COMPLETE` requires valid recorded/saved data, nonempty map content, successful
map saving and pose-graph serialization, and no recorded finalization errors.
Inspect `metadata.json` for the reason when a session is incomplete.
Trajectory RMSE is not computed by this recorder; returning near the start
is not treated as sufficient loop-closure evidence.

## Offline geometric map evaluation

```bash
python3 scripts/slam_validation/evaluate_map.py --spacing 0.005 \
  --output report/map_quality/new_evaluation
```

The output folder must be new. Defaults use the shipped `restaurant_main`
map, `restaurant_blueprint.world`, and hash-validated
`navigation_validation/world_to_map.json` survey. The evaluator reads inputs;
it does not refit registration, rescale the map, or rewrite the world/map.

It slices world visual primitives at the nominal Xacro LiDAR height, unions
sections, and measures nearest-boundary distances in both directions.
The reverse direction uses reference points in known map cells only.
Outputs include `REPORT.md`, JSON metrics, per-point CSVs, a geometry inventory,
reference raster, overlay, and error distribution.

Interpret boundary error with resolution, registration uncertainty, unknown
coverage, and surface-selection limitations. It is not trajectory error,
loop-closure detection, or a universal SLAM acceptance criterion. The detailed
method and historical example are in [the map report](../../docs/MAP_ACCURACY_REPORT.md).

## Tests

```bash
python3 -m unittest discover -s scripts/slam_validation -p 'test_*.py'
```

The geometry tests cover rotated/transformed shapes, union boundaries, map
origin/image coordinates, cylinder area, and height filtering. Dependencies
are listed in the [tool index](../README.md).
