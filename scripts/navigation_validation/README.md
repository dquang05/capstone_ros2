# Navigation validation: per-mission and per-plan recording

This guide covers `run_benchmark.py navigation`. The dedicated
[kidnapped-recovery workflow](../../docs/AMCL_KIDNAPPED_RECOVERY.md) has its own
controller and acceptance criteria.

## Manual workflow

Terminal 1, from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch "$PWD/scripts/navigation_validation/unified.launch.py" gui:=false
```

Terminal 2:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
python3 scripts/navigation_validation/run_benchmark.py navigation
```

Wait for `READY`, set an RViz Nav2 Goal, wait for its result, and send the next
goal. Keep the logger running between missions. Unified launch routes RViz
through `/benchmark/navigate_to_pose`, preserving upstream goal/feedback/result
and providing accepted/result timestamps and UUIDs to the recorder. Goals sent
directly to `/navigate_to_pose` bypass those events and cannot receive the same
per-mission evaluation. Only individual NavigateToPose goals are supported;
NavigateThroughPoses and automatic waypoint sequences are outside this proxy.

Start a new launch session if a previous recovery run retained the recovery
gate. The navigation recorder does not change command ownership, send goals,
request AMCL resets/updates, publish velocity, or cancel/stop the robot on exit.
`q` + Enter or Ctrl+C ends recording only; use RViz to control/cancel active goals.

The recorder receives AMCL's retained pose through reliable/transient-local QoS,
including when started after initialization while the robot is stationary.
Do not reset the initial pose solely to make the recorder ready. `WAITING`
identifies missing/stale topics or transforms. Required nodes/publishers must
remain valid for 1 wall second; data arriving before graph discovery does not
cause immediate failure. A 120 s readiness timeout includes localization-node
counts and discovered names to distinguish missing from duplicate nodes.

## Three separate error measurements

- `localization_error.txt`: AMCL versus ground truth; independent of replanning.
- `goal_accuracy.txt/json`: body-to-goal error at the action result timestamp.
- `tracking_error.txt`: body-to-global `/plan` and DWB `/local_plan` errors, with
  UUID, plan kind, timestamp, and plan ID.

Every received Path message creates a new plan version, including republishes.
A plan applies from its **receipt simulation time** until the next plan of the
same kind within that mission. Each GT sample is evaluated against the version
active then, never retrospectively against the final path. A new mission cannot
reuse the previous mission's plan before receiving its first path.

Position error is the minimum Euclidean distance from the actual
`base_footprint` center to **polyline segments**, not just waypoints. Heading
error is body heading minus the nearest segment tangent, wrapped to ±pi.
These are not DWB PathDist/PathAlign critic scores. Distances are unsigned;
intersections and self-crossings can make path progress ambiguous.

GT is transformed world→map using the hash-validated survey. Paths in other
frames are transformed using TF at the **Path header timestamp**, not the last
available transform at mission completion. Missing TF/frame, empty paths, or
missing survey produce `UNVERIFIED` with a reason. Local plans older than 0.5 s
by receipt age are `STALE_LOCAL_PLAN`; configure via `--local-plan-max-age`.

Path messages contain no goal UUID. Assignment uses the goal active at receipt;
paths stamped before acceptance are rejected. Unassigned messages remain in raw
logs/events but do not score a mission. This is a receipt-based observation
convention, not proof of when the controller adopted the path. `/plan` is planner
output, not acknowledgment that FollowPath received that exact version.

A local plan is a short prediction usually starting at the estimated robot pose.
Its instantaneous geometric error can therefore be small by construction; it
does not establish time-indexed rollout prediction accuracy. GT-based tracking
also includes localization and world↔map registration effects, so it does not
isolate DWB quality from the rest of Nav2.

## Mean speed per mission

```text
duration = result_sim_s - accepted_sim_s
distance = summed GT XY segment lengths within the mission interval
average_speed_mps = distance / duration
```

This is actual mean translational speed, not mean `cmd_vel`, end-to-end
displacement, or signed mean vx. It includes stops, obstacle waits, and in-place
rotation time within the mission, excluding idle time before the next goal.
Reverse travel adds distance; ideal in-place rotation adds no XY distance.

Each UUID retains its Nav2 status: `4` succeeded, `5` canceled, `6` aborted.
Canceled/aborted runs are recorded separately, not converted to success. GT is
interpolated at acceptance/result boundaries; finalization waits for a GT sample
bracketing the result and never extrapolates. Gaps above `--goal-max-gap` (default
0.10 s), clock resets, jumps above 0.25 m, or yaw jumps above 0.5 rad/sample make
speed `UNVERIFIED`. Missing acceptance/result cannot produce a completed speed.
Partial sessions still retain observed tracking data.

## Outputs

New runs are stored under `benchmark/navigation/run_*/`:

| File | Contents |
|---|---|
| `mission_summary.txt` | One row per goal: time, distance, mean speed, status, tracking RMSE |
| `navigation_missions.json` | Per-goal results and mean/RMSE/P95/max errors by global/local kind and plan ID |
| `tracking_error.txt` | GT samples, UUID, plan kind/ID/time, position/heading error, missing-data reason |
| `plans.txt`, `local_plans.txt` | Path points in their original frame, timestamps, and IDs |
| `plan_points_map.txt` | Transformed map-frame points for reproducibility |
| `events.jsonl` | `kind=tracking_plan_update`, `plan_kind=global/local`, UUID, ID, frame, transform status |

The console prints `NAVIGATION mission ... average_speed=...` after each mission.
Summaries/errors are flushed at finalization; closing also saves incomplete
missions. Raw bags/TXT continue throughout the session. Statistics weight GT
samples, not plans equally; plans without observations are listed with count 0.

## Regression tests and other tools

```bash
python3 -m unittest discover -s scripts/navigation_validation -p 'test_*.py'
```

Tests cover consecutive missions, idle exclusion, replans, local/global paths,
timestamped TF, missing GT/reset/jumps, partial sessions, and recorder ownership.
`test_runtime_ros.py` is a separate mock-action integration probe.

`calibrate_map_geometry.py` recomputes the checked world-to-map survey and writes
`world_to_map.json` plus evidence under `report/`; it intentionally executes its
survey at module load and should be run as a script, not imported as a library.
Create the generated-output parent directory first:

```bash
mkdir -p report
python3 scripts/navigation_validation/calibrate_map_geometry.py
```
`smoke_probe.py` is a diagnostic that publishes `/initialpose`; it is not a
passive recorder and must not be used during kidnapped-recovery evaluation.
The legacy `run_benchmark.py kidnapped` mode remains available but uses different
acceptance thresholds from `run_kidnapped.py`; see the recovery guide.
