# Graduation thesis simulation results

These measurements come from Chapter 4 of *Design of an Autonomous Food
Delivery Robot for a Pizza Restaurant*. They describe the experimental setup
used in the thesis. The supplementary analysis uses retained recordings
that can be matched to individual trials.

## Occupancy-grid mapping

In Section 4.3.1, an operator manually drove the robot through the simulated
restaurant. SLAM Toolbox built a 0.05 m/cell occupancy grid from LiDAR and
odometric motion. After aligning the map to the Gazebo reference, the
experiment measured the distance from each evaluated map obstacle boundary
point to the nearest reference boundary at LiDAR scan height.

The [map evaluation record](MAP_ACCURACY_REPORT.md#quantitative-results)
already preserves the full mapping table. Its **Map → world** column contains
the three thesis metrics for this map. The additional reverse-direction and
coverage statistics are reported in that record. The directional measurements
describe boundary placement for this environment and alignment.

## Autonomous navigation

Section 4.3.2, Table 4.3 compares the final Gazebo ground-truth pose with the
requested goal. Acceptance required final position error **below 100 mm** and
heading error **below 5°**. Tracking error was evaluated against the latest
recorded global path available at each measurement time.

| Trial | Mean speed (m/s) | Max angular speed (rad/s) | Tracking RMSE (mm) | Final position error (mm) | Final heading error (°) |
|---:|---:|---:|---:|---:|---:|
| 1 | 0.235 | 0.600 | 62.7 | 58.4 | 4.35 |
| 2 | 0.253 | 0.844 | 36.0 | 94.2 | 3.00 |
| 3 | 0.200 | 0.529 | 70.3 | 20.8 | 3.80 |
| 4 | 0.220 | 0.302 | 43.5 | 20.6 | 3.50 |
| 5 | 0.138 | 0.861 | 55.0 | 2.2 | 4.13 |

All **5/5** trials met the criteria. Maximum final errors were **94.2 mm**
and **4.35°**. Global-path tracking RMSE ranged from **36.0 to 70.3 mm**.

A separate scenario introduced a stationary obstacle after mapping. The
simulated robot detected it, updated the costmap, and replanned around it.

## Recovery from an incorrect initial pose

In Section 4.3.3, Table 4.4, the robot started at a different simulated
location from its assumed Home pose. It rotated slowly in place to gather
LiDAR observations. AMCL updated its pose hypotheses against the saved map.
The estimated pose was evaluated independently against Gazebo ground truth.

Acceptance required final position error **below 50 mm**, heading error
**below 5°**, and recovery within **120 s**.

| Trial | Recovery completion time (s) | Accumulated rotation (°) | Final position error (mm) | Final heading error (°) |
|---:|---:|---:|---:|---:|
| 1 | 20.192 | 184.18 | 36.21 | 0.466 |
| 2 | 34.192 | 328.40 | 16.28 | 0.405 |
| 3 | 21.920 | 199.38 | 40.12 | 0.871 |
| 4 | 20.828 | 194.70 | 32.64 | 0.091 |
| 5 | 21.596 | 197.78 | 41.18 | 0.030 |

All **5/5** trials met the criteria before accumulating a full rotation.
Mean recovery took **23.75 s**, with a **34.192 s** maximum. Maximum final
position and heading errors were **41.18 mm** and **0.871°**. These trials
characterize recovery from a wrong starting pose under the recorded conditions.

### Initial convergence and recovery completion

Figure 4.14, the historical Trial 1 plot, shows position error of about
5.4 m at 3 s. In the first recorded trial, AMCL reduced the initial position
error from approximately 16 m to around 0.1 m within the first
5 seconds. The recovery procedure continued to refine the pose
estimate and satisfy the convergence requirements. Trial 1 completed at
20.192 s. The plot supports an approximate position-only observation.

Raw recordings could be matched to Trials 3–5 by their reported completion
times and both final pose errors. No matching raw recording was identified
for Trial 1 or 2. The supplementary times below are simulation seconds
elapsed from the recorded `recovery_start_sim_s`, after the global AMCL
reinitialization request completed. The endpoint is the last sample in
each run's recorded stationary validation window.

| Trial | First position < 100 mm (s) | Position later ≥ 100 mm | Sustained position < 100 mm (s) | First position < 100 mm and heading < 5° (s) | Both thresholds sustained (s) |
|---:|---:|---|---:|---:|---:|
| 1 | — | — | — | — | — |
| 2 | — | — | — | — | — |
| 3 | 5.788 | No | 5.788 | 5.788 | 5.788 |
| 4 | 15.400 | No | 15.400 | 15.400 | 15.400 |
| 5 | 5.664 | Yes, 105.4 mm at 6.264 s | 6.864 | 5.664 | 6.864 |
| Mean (3 matched trials) | 8.951 | — | 9.351 | 8.951 | 9.351 |

The analysis compared each map-frame AMCL sample with Gazebo ground truth
transformed by the run's recorded world-to-map survey. It used the
[benchmark's interpolation method](../scripts/navigation_validation/goal_accuracy.py)
with exact timestamps or brackets of at most 0.10 s. The recomputed
stationary errors matched the archived validation rows. The archived world
hash differs from the current checkout. The calculation uses the registration
recorded with the trials.

**Sustained** is the start of the final uninterrupted series of qualifying
samples through the validation endpoint, spanning at least 5 s with at least
five observations and gaps of at most 1.5 s. The time is the first qualifying
sample in that series. Values between sample times are unobserved.

The 100 mm crossing is a supplementary position metric. The recovery
procedure uses internal localization evidence to decide when to stop
rotating. Independent ground-truth evaluation checks accuracy after that
decision. The historical acceptance thresholds and the five-trial completion
statistics remain as reported above.

## Current workspace and experimental evidence

| Area | Current checkout |
|---|---|
| State estimation | The thesis documents the default `robot_localization` process noise covariance Q. The current [base EKF YAML](../src/amr_localization/config/ekf.yaml) sets Q explicitly, with 10 diagonal entries differing from the default in version 3.8.3. The runtime parameter snapshots for the three matched recovery runs contain the same Q as the current base YAML. Q for the other two runs is unverified. Selected validation launches apply a [no-yaw overlay](../src/amr_localization/config/ekf_no_yaw.yaml). |
| Navigation limits | [Current DWB and velocity-smoother YAML](../src/amr_navigation/config/nav2_params.yaml) sets a 0.80 rad/s command limit. The larger historical peak measurements in trials 2 and 5 are preserved. Command limits and measured robot motion are different quantities. |
| Recovery workflows | The [optional integrated supervisor](../src/amr_navigation/README.md#optional-automatic-relocalization) makes decisions from robot observations. The [current dedicated benchmark](AMCL_KIDNAPPED_RECOVERY.md) uses an operator-triggered mid-session relocation and evaluates a new stationary window after internal convergence. These workflows have their own profiles and acceptance rules. |
| Evidence in Git | The saved [maps](../src/amr_navigation/maps/), Gazebo [worlds](../src/amr_gazebo/worlds/), [world-to-map survey](../scripts/navigation_validation/world_to_map.json), recorded engineering notes, and [validation code](../scripts/README.md) are available in the repository. |
| Historical inputs | The original thesis PDF, flowchart, per-trial raw bags and CSVs, exact per-trial configuration snapshots, and video evidence are outside the tracked repository. Current tools generate new run artifacts under ignored `benchmark/` and `report/` directories. |

## Scope and limitations

Validation was simulation-based. The Gazebo robot uses simplified contacts
and inertial models, without a full suspension mechanism or detailed motor
and driver transients. Wheel slip and traction are incompletely characterized.
Sensor noise assumptions lack calibration against physical robot measurements.
The experiments cover a stationary obstacle and a wrong initial pose. Pedestrian
avoidance, broader mid-mission recovery, and full-scale hardware operation
remain unevaluated by these thesis trials. The mission interface uses ROS
actions and CLI input. Touchscreen HMI was outside the implementation.
