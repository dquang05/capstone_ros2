# Navigation algorithms in the current implementation

This guide explains how the configured components interact. Executable
settings live in [Nav2 YAML](../src/amr_navigation/config/nav2_params.yaml),
[EKF YAML](../src/amr_localization/config/ekf.yaml), and
[SLAM YAML](../src/amr_navigation/config/slam_toolbox.yaml).
For numerical settings see [simulation specifications](AMR_SIMULATION_SPECIFICATIONS.md).

## State estimation: EKF

Wheel odometry supplies forward velocity and yaw rate. The base EKF also fuses
IMU yaw, yaw rate, and forward acceleration. Its state order is:

```text
[x, y, z, roll, pitch, yaw, vx, vy, vz, vroll, vpitch, vyaw, ax, ay, az]
```

The filter predicts state/covariance and corrects them with timestamped sensor
measurements. `two_d_mode=true` constrains planar operation; the configured
output rate is 50 Hz. `use_control=false`, so `/cmd_vel` is not an EKF control
input. `imu0_relative` sets a relative orientation reference; gravity removal
is controlled separately by `imu0_remove_gravitational_acceleration`.

The base filter publishes `odom → base_footprint` and `/odometry/filtered`.
The validation profile overlays `ekf_no_yaw.yaml` to disable direct yaw fusion.
Do not describe these two measurement selections as identical. Q and initial
P are estimator matrices, distinct from sensor-message covariance. Small
covariance alone does not prove accurate localization.

## Mapping: SLAM Toolbox

The mapping launch includes SLAM Toolbox's asynchronous online launch. It
combines laser scans with odometric motion information, matches scans,
maintains a pose graph, and can add loop constraints when its tests pass.
Ceres optimizes that graph using the selected sparse linear solver and
Levenberg–Marquardt trust-region strategy.

The configured minimum translation/heading thresholds are both 0.10 in m/rad;
scan buffering and correlation/loop parameters are in the SLAM YAML. These
thresholds and the incoming 10 Hz LiDAR do not establish a fixed graph-update
rate. Saving a nonempty map or returning near the start does not prove loop
closure; that needs separate evidence.

## Saved-map localization: AMCL

AMCL uses `nav2_amcl::DifferentialMotionModel` to propagate pose hypotheses
and `likelihood_field` to compare scan endpoints with the static map. Adaptive
sampling varies the particle count within the configured 500–3000 range.
Measurement updates depend on scan arrival and the 0.15 m / 0.10 rad movement
thresholds, not `save_pose_rate`.

The YAML also contains model-specific settings: beam skipping belongs to a
different likelihood-field variant, and z_short/z_max/lambda_short are beam-
model settings. Their presence does not mean every parameter participates in
the selected likelihood-field calculation. Similarly, not every motion model
uses all five alpha coefficients.

AMCL supplies `map → odom`. Changes in that transform correct odometric drift
or relocalization jumps while the odometry frame remains locally continuous.
A stable transform can still correspond to the wrong location; recovery tests
therefore separate internal convergence from ground-truth accuracy.

## Global planning and smoothing

SmacPlanner2D searches the global 2D costmap using cost-aware grid planning.
Obstacle and inflation layers influence route selection; the configured cost
travel multiplier is 5.0. This is a 2D planner, not a configured Hybrid-A* or
lattice planner with a minimum turning radius.

The planner's internal smoother balances data adherence (`w_data=0.2`) with
smoothness (`w_smooth=0.3`). A separate `smoother_server` is also configured;
its existence does not prove a behavior tree calls its SmoothPath action.
`expected_planner_frequency=10` is an expected frequency, not an automatic
10 Hz replanning timer. Actual planning requests come from the active behavior tree.

Planner tolerance (0.5 m) and controller goal tolerance (0.05 m / 5°) serve
different stages; do not substitute one for the other.

## Local control: Rotation Shim and DWB

For each new goal, Rotation Shim samples the path 0.50 m ahead. If the initial
heading error exceeds 45 degrees, it requests an in-place turn until the error
falls below 10 degrees. The target rate is 0.80 rad/s with a 1.818 rad/s²
acceleration limit and a 1 s collision projection. Replanning to the same
goal does not restart this alignment. DWB handles final goal orientation.

DWB evaluates candidate velocity trajectories against the local costmap and
transformed global path. The configured sampling counts are 20 forward,
1 lateral, and 25 angular, giving 500 nominal combinations before validity
filtering. Rollouts use a 1.5 s horizon and 0.05 m / 0.025 rad discretization.
The server runs at a configured 10 Hz.

The YAML does not explicitly select a trajectory-generator plugin. Do not
assume a one-control-period, textbook dynamic window merely because DWB is
used. Generator behavior and defaults depend on the installed Nav2 version.
Likewise, `FollowPath.stateful` is not the same setting as the explicitly
selected SimpleGoalChecker's `stateful` parameter.

Critics are evaluated in the configured order:

| Critic | Scale | Role |
|---|---:|---|
| RotateToGoal | 14.0 | Goal-region orientation behavior |
| Oscillation | 0.2 | Reject oscillatory command patterns |
| BaseObstacle | 0.08 | Costmap obstacle scoring |
| ObstacleFootprint | 0.05 | Polygon footprint collision scoring |
| GoalAlign | 0.0 | Disabled alignment score |
| PathAlign | 12.0 | Path-alignment preference, forward point 0.20 m |
| PathDist | 14.0 | Distance-to-path preference |
| GoalDist | 10.0 | Goal-progress preference |

RotateToGoal uses a slowing factor of 5 and lookahead time -1. Critic scales
are algorithm weights, not physical clearances or universal safety margins.
Short-circuit evaluation is enabled. Geometry-based collision rejection and
critic preference must not be confused with a hardware safety controller.

## Execution and evaluation

Commands pass through velocity smoothing, collision monitoring, and the
wheel-space limiter before Gazebo. Independent linear/angular acceleration
bounds do not encode the full combined wheel constraint; the final limiter
can change the command relative to a DWB rollout.

The [validation tools](../scripts/README.md) record complete missions and
version global/local plans by receipt time. Geometric path error is not a DWB
critic score or a time-indexed rollout prediction error. Ground truth is used
for evaluation, never supplied as a localization correction.
