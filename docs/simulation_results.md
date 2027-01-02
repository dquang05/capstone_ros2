# Graduation thesis simulation results

These measurements come from Chapter 4 of *Design of an Autonomous Food
Delivery Robot for a Pizza Restaurant*. The recovery analysis uses recorded
samples from all five thesis trials. The screenshots are from the thesis
simulation study.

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

![Gazebo restaurant layout beside the reconstructed occupancy grid in RViz](assets/images/restaurant-mapping.jpeg)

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

| Original route | Replanned route |
|---|---|
| ![Gazebo and RViz showing the original route before the stationary obstacle](assets/images/navigation-before-obstacle.jpeg) | ![Gazebo and RViz showing the route around the newly introduced obstacle](assets/images/navigation-replanned.jpeg) |

## Recovery from an incorrect initial pose

In Section 4.3.3, Table 4.4, the robot started at a different simulated
location from its assumed Home pose. It rotated slowly in place to gather
LiDAR observations. AMCL updated its pose hypotheses against the saved map.
The estimated pose was evaluated independently against Gazebo ground truth.
The archived runs record an operator relocation marker before global AMCL
reinitialization, then a separate internal convergence and stop confirmation.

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
Mean recovery completion was **23.746 s** from the recordings (**23.75 s** in
the thesis summary), with a **34.192 s** maximum. Maximum final position and
heading errors were **41.18 mm** and **0.871°**.

| Initial pose mismatch | Global AMCL particle distribution | Recovered pose |
|---|---|---|
| ![Gazebo robot position and the initial AMCL estimate in RViz](assets/images/recovery-initial-pose.jpeg) | ![RViz shows AMCL particles distributed across the occupancy grid](assets/images/recovery-particle-cloud.jpeg) | ![The localized robot pose in RViz after recovery](assets/images/recovery-localized.jpeg) |

### Initial convergence and recovery completion

Times are elapsed simulation seconds from `recovery_start_sim_s`, after
the global AMCL reinitialization request completed. The evaluation ends at
`validation_window_end_sim_s`. Each crossing is the first recorded sample
that meets the strict threshold. **Sustained** is the earliest qualifying
sample after which all remaining valid samples through that endpoint also
meet the threshold. Crossing times use sample timestamps directly.

| Trial | First position < 100 mm (s) | Sustained position < 100 mm (s) | First position < 50 mm and heading < 5° (s) | Recovery completion (s) |
|---:|---:|---:|---:|---:|
| 1 | 6.964 | 6.964 | 13.264 | 20.192 |
| 2 | 26.968 | 26.968 | 29.668 | 34.192 |
| 3 | 5.788 | 5.788 | 8.488 | 21.920 |
| 4 | 15.400 | 15.400 | 19.100 | 20.828 |
| 5 | 5.664 | 6.864 | 12.864 | 21.596 |
| **Mean** | **12.157** | **12.397** | **16.677** | **23.746** |

The median first crossing below 100 mm was **6.964 s**. Trial 5 was the
only trial that crossed back above 100 mm, reaching **105.4 mm at 6.264 s**.
In Trial 1, position error fell from about 16 m to **116.1 mm at 4.564 s**
before the strict 100 mm crossing at **6.964 s**.

![Horizontal dot plot comparing the first 100 mm crossing, first simultaneous 50 mm and 5° crossing, and recovery completion](assets/plots/recovery_timing.svg)

Recovery completion records the controller's internal convergence decision.
For example, Trial 1 completed at **20.192 s** and confirmed standstill at
**20.692 s**. Independent ground-truth validation then checks the stationary
window against the historical acceptance thresholds.

![Trial 1 full position-error history and convergence detail with distinct completion and confirmed-stop markers](assets/plots/recovery_trial_1.svg)

![Absolute heading error for all five recovery trials with a 5° reference line](assets/plots/recovery_heading.svg)

### Reproduce the recovery figures

The [sample CSV](assets/data/recovery_samples.csv) contains **246** in-window
samples from the five original runs in `kidnap.zip`. It records trial ID,
elapsed simulation time, position error in millimeters, and absolute heading
error in degrees. The [event CSV](assets/data/recovery_events.csv) contains the
controller completion and confirmed-stop times from `metadata.json`.

The extraction uses the same `localization_error.txt` time window as the
thesis MATLAB analysis. Every included row was independently verified
against `amcl_pose.txt` and `ground_truth_odom.txt` using the run's stored
world-to-map registration. Ground truth was interpolated at AMCL timestamps
with brackets up to 0.20 s, following the recorder's synchronization
limit. The 55 stationary rows in `recovery_validation.txt` were checked
using the tighter 0.10 s benchmark limit, and the final values matched
`metadata.json`. The recorded world hash differs from the current checkout,
so the calculation uses the archived registration.

From the repository root, with Python 3 and Matplotlib installed, run:

```bash
python3 scripts/navigation_validation/plot_recovery.py
```

The script uses the two derived CSVs to regenerate all four SVGs, including
the [five-trial position convergence plot](assets/plots/recovery_convergence.svg)
shown in the README. The original archive is needed only to repeat the
extraction and alignment checks.

## Current workspace and experimental evidence

| Area | Current checkout |
|---|---|
| State estimation | The thesis appendix describes the upstream default process noise covariance Q. All 225 entries in each of the five recorded `runtime_parameters.yaml` snapshots match the explicit Q in the current [base EKF YAML](../src/amr_localization/config/ekf.yaml). Ten diagonal entries differ from the upstream `robot_localization` 3.8.3 default. Selected validation launches apply a [no-yaw overlay](../src/amr_localization/config/ekf_no_yaw.yaml). |
| Navigation limits | [Current DWB and velocity-smoother YAML](../src/amr_navigation/config/nav2_params.yaml) sets a 0.80 rad/s command limit. The larger historical peak measurements in trials 2 and 5 are preserved. Command limits and measured robot motion are different quantities. |
| Recovery workflows | The [optional integrated supervisor](../src/amr_navigation/README.md#optional-automatic-relocalization) makes decisions from robot observations. The [current dedicated benchmark](AMCL_KIDNAPPED_RECOVERY.md) uses an operator-triggered mid-session relocation and evaluates a new stationary window after internal convergence. These workflows have their own profiles and acceptance rules. |
| Evidence in Git | The saved [maps](../src/amr_navigation/maps/), Gazebo [worlds](../src/amr_gazebo/worlds/), [current world-to-map survey](../scripts/navigation_validation/world_to_map.json), [derived recovery samples](assets/data/recovery_samples.csv), and [validation code](../scripts/README.md) are available in the repository. |

## Scope and limitations

Validation was simulation-based. The Gazebo robot uses simplified contacts
and inertial models, without a full suspension mechanism or detailed motor
and driver transients. Wheel slip and traction are incompletely characterized.
Sensor noise assumptions lack calibration against physical robot measurements.
The experiments cover a stationary obstacle and a wrong initial pose. Pedestrian
avoidance, broader mid-mission recovery, and full-scale hardware operation
remain unevaluated by these thesis trials. The mission interface uses ROS
actions and CLI input. Touchscreen HMI was outside the implementation.
