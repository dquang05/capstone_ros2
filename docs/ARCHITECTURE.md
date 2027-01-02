# Workspace architecture

## Ownership and composition

Five `ament_python` packages separate robot assets, simulation, estimation,
navigation, and orchestration. The `ament_cmake` package
[`amr_bt_nodes`](../src/amr_bt_nodes/) builds the optional C++ localization guard.

`amr_bringup` includes a Gazebo launch, `amr_localization/ekf.launch.py`, and
either `amr_navigation/navigation.launch.py` or `slam.launch.py`. It also owns
integrated RViz layouts. Individual package launches remain useful for inspection.

| Entry point | Role |
|---|---|
| `amr_bringup/amr_navigation.launch.py` | Gazebo + EKF + saved-map AMCL/Nav2 + optional RViz |
| `amr_bringup/amr_navigation.launch.py auto_relocalization:=true` | Adds localization supervisor, BT guard, and single-pose action relay |
| `amr_bringup/amr_slam.launch.py` | Gazebo + EKF + asynchronous SLAM Toolbox + optional RViz |
| `amr_description/display.launch.py` | Robot-only RViz and joint-state GUI, without Gazebo |
| `amr_gazebo/restaurant_main.launch.py` | Blueprint world, optional robot/bridge, wheel limiter |
| `amr_gazebo/restaurant_test.launch.py` | Simplified rectangular test environment |

The legacy `restaurant_world.launch.py` forwards to the test launch;
`view_restaurant_blueprint.launch.py` forwards to the main launch without a robot.
The standalone dispatch script is a wrapper around the installed Python module,
not a second implementation.

## Frames and sensor data

Use SI units with X forward, Y left, and Z up. Each transform has one owner:
AMCL or SLAM supplies `map → odom`, EKF supplies `odom → base_footprint`,
and robot state publisher supplies the robot-description transforms.

```text
map                       AMCL in navigation / SLAM Toolbox in mapping
 └── odom                 EKF supplies the continuous robot transform
      └── base_footprint
           └── base_link  Robot state publisher supplies URDF transforms
                ├── laser_frame
                ├── imu_link
                └── structure and wheel links
```

| Topic | Producer | Consumer / purpose |
|---|---|---|
| `/clock` | Gazebo bridge | Simulation-time ROS nodes |
| `/scan` | Simulated LiDAR via bridge | AMCL/SLAM, costmaps, collision monitor |
| `/imu/data` | Simulated IMU via bridge | EKF |
| `/wheel/odom` | Gazebo DiffDrive via bridge | EKF |
| `/odometry/filtered` | EKF | Navigation odometry, optional supervisor, and evaluation |
| `/joint_states` | Gazebo joint-state system via bridge | Robot state publisher |
| `/ground_truth/odom` | Gazebo OdometryPublisher via bridge | Independent evaluation |

The base EKF configuration fuses wheel forward velocity/yaw rate and IMU
yaw/yaw rate/forward acceleration. `ekf_no_yaw.yaml` is an overlay for validation tooling; standard integrated bringup loads `ekf.yaml` alone.
Do not describe these as the same estimator profile.

Table goals use map coordinates. Independent goal and recovery evaluation
transforms Gazebo world coordinates with a fixed, hash-checked
[world-to-map survey](../scripts/navigation_validation/world_to_map.json).

## Velocity-command ownership

RViz and `dispatch_table` request NavigateToPose actions. The dispatcher reads
map-frame table poses, waits for results, and tries configured fallback IDs.
Table arrivals require CLI confirmation. Home is a map-frame goal.

For standard integrated navigation, controller/behavior commands pass through
Nav2's velocity smoother and collision monitor, then reach `/cmd_vel`.
`wheel_limiter` consumes `/cmd_vel`, publishes `/cmd_vel_limited`, and emits
`/wheel_limiter/command_stamped` for inspection. The bridge remaps its ROS
command subscription to `/cmd_vel_limited`; Gazebo still receives `cmd_vel`.

The limiter constrains tangential wheel velocity and wheel acceleration;
[motion limits](MOTION_LIMITS.md) explains conversion, coupling, and timeout
behavior. Avoid simultaneous teleoperation and Nav2 command publishers.

### Optional automatic relocalization

Automatic relocalization defaults to `false`. With
`auto_relocalization:=true`, the supervisor reads `/cmd_vel_smoothed`
and sends `/cmd_vel_supervised` to the collision monitor. It gates Nav2
commands and can supply a rotation command while recovering. It evaluates
timestamped scan/TF and odometry freshness, map endpoint fit, AMCL covariance,
and particle concentration. Sustained scan disagreement can trigger a stop,
global AMCL reinitialization and bounded rotation. The scan-based clearance
test covers visible returns from the front LiDAR, so checking the full swept
region is part of simulation setup.

The [navigation launch](../src/amr_navigation/launch/navigation.launch.py)
wraps the main subtree of each installed default Nav2 tree, or the configured
replacement defaults, in a `LocalizationGuard`. It writes launch-scoped XML
and YAML. The [table dispatcher](../src/amr_navigation/amr_navigation/dispatch_table.py)
submits goals with the default tree. An expired or invalid
`localization_permit` halts the child tree while the decorator continues
reporting `RUNNING`. Include `LocalizationGuard` in a per-goal custom tree
when it needs the same execution control. The supervisor interlocks velocity
independently of the tree as long as the supervised topic routing is preserved.
After internal convergence, it clears both costmaps before releasing
navigation. Assistance mode waits for a manual initial pose.

The action relay owns public `/navigate_to_pose` and forwards to
`/nav2_internal/navigate_to_pose`. It retains a single map-frame destination
in memory across a managed Nav2 deactivation and can resend it after
reactivation with fresh permission. Multi-pose goals can use the decorated
default tree, with single-goal replay scoped to `NavigateToPose`.

### Validation command gate

The unified validation profile adds `scripts/navigation_validation/runtime.py`
between Nav2 and the limiter:

```text
Nav2 -> /benchmark/nav_cmd_vel --------> runtime gate
recovery -> /benchmark/recovery_cmd_vel -> runtime gate
runtime gate -> /benchmark/owned_cmd_vel -> wheel limiter
wheel limiter -> /cmd_vel_limited -> bridge
```

The gate selects one command owner, rejects new proxied goals while recovery
owns commands, and outputs zero for stale or conflicting input. Gate freshness
uses wall time; wheel-limiter integration uses ROS time. The navigation recorder
observes missions and does not acquire command ownership. See the
[validation tools](../scripts/README.md) for the individual workflows.

The [dedicated recovery runner](AMCL_KIDNAPPED_RECOVERY.md) uses this gate
with an operator-triggered relocation. It cancels the active goals before
recovery, rotates under its own convergence policy and independently scores
ground truth after stopping. It finishes with the recovery gate held.
The locally excluded video demo uses an independent monitor to reseed AMCL
while Nav2 retains motion control. It is a separate workflow from both
tracked profiles.

## Implementation and verification map

| Capability | Ownership and source | Activation | Existing checks or evidence |
|---|---|---|---|
| Differential-drive conversion, wheel speed and acceleration constraints | Custom [limiter](../src/amr_gazebo/amr_gazebo/wheel_limiter.py) and [ROS node](../src/amr_gazebo/amr_gazebo/wheel_limiter_node.py). Upstream [Gazebo DiffDrive](../src/amr_description/urdf/gazebo.xacro) drives the simulated joints. | Integrated mapping and navigation | [Limiter unit tests](../src/amr_gazebo/test/test_wheel_limiter.py), [configuration regression](../scripts/navigation_validation/test_motion_limits.py), [wheel-track record](WHEEL_TRACK_VALIDATION.md) |
| Model and simulation integration | Custom [CAD-derived Xacro](../src/amr_description/urdf/amr.urdf.xacro) with primitive collisions and [analytical inertia](../src/amr_description/urdf/macros_inertia.xacro). [World launch](../src/amr_gazebo/launch/restaurant_main.launch.py) isolates Gazebo Transport and bridges the world clock. | Main and test simulation worlds | [Model specifications](AMR_SIMULATION_SPECIFICATIONS.md), [clock tests](../src/amr_gazebo/test/test_world_clock.py), [mechanical analysis tests](../scripts/mechanical_validation/test_analysis.py) |
| Loss detection, observation freshness, velocity interlock and rotation clearance | Custom [supervisor](../src/amr_navigation/amr_navigation/localization_supervisor.py) checks sustained scan mismatch, timestamps, odometry, TF, and visible clearance before allowing recovery rotation. | Opt-in integrated navigation | [Supervisor unit tests](../src/amr_navigation/test/test_localization_supervisor.py) cover loss detection, covariance, clearance, and early release behavior. |
| Scan-to-map fit and bounded state transitions | Custom [evidence and policy](../src/amr_navigation/amr_navigation/kidnapped_policy.py) scores endpoints against an occupancy distance field and combines fit, covariance, particle concentration, and TF stability. | Opt-in supervisor and dedicated benchmark, with different settings | [Policy regressions](../scripts/navigation_validation/test_kidnapped_policy.py), [recovery evaluation tests](../scripts/navigation_validation/test_kidnapped_evaluation.py) |
| AMCL services and costmap clearing | Custom [supervisor orchestration](../src/amr_navigation/amr_navigation/localization_supervisor.py) calls upstream AMCL global reinitialization and no-motion update services, then Nav2 costmap clearing services. | Opt-in integrated navigation. The dedicated runner calls AMCL services in its benchmark profile. | Policy and helper coverage. The full service sequence requires a live integration trial. |
| Planner interlock and goal replay | Custom [C++ decorator](../src/amr_bt_nodes/src/localization_guard.cpp) and [Python relay](../src/amr_navigation/amr_navigation/mission_relay.py), integrated into Nav2 at launch. | Opt-in integrated navigation | [Mocked relay tests](../src/amr_navigation/test/test_mission_relay.py) exercise replay, cancellation, replacement, and ordinary failure. No dedicated C++ test is tracked. |
| Dispatch, fallback and terminal confirmation | Custom [CLI](../src/amr_navigation/amr_navigation/dispatch_table.py) on Nav2 Simple Commander with a [table catalog](../src/amr_navigation/config/restaurant_tables.yaml). | Invoked by operator after navigation starts | [Dispatcher tests](../src/amr_navigation/test/test_dispatch_confirmation.py) cover fallback confirmation, Home, and interrupted input. |
| Benchmarking and independent evaluation | Custom [navigation recorder](../scripts/navigation_validation/run_benchmark.py), [command gate](../scripts/navigation_validation/runtime.py), [goal scorer](../scripts/navigation_validation/goal_accuracy.py), [recovery runner](../scripts/navigation_validation/run_kidnapped.py), and [map evaluator](../scripts/slam_validation/evaluate_map.py). | Separate source-tree validation workflows | [Regression suites](../scripts/README.md#regression-tests), [map record](MAP_ACCURACY_REPORT.md), and [historical thesis results](simulation_results.md). |
| EKF, scan matching and loop closure, AMCL, path planning and local control | Upstream algorithms integrated through [EKF](../src/amr_localization/config/ekf.yaml), [SLAM](../src/amr_navigation/config/slam_toolbox.yaml), and [Nav2](../src/amr_navigation/config/nav2_params.yaml) settings. | EKF is shared. Mapping uses SLAM Toolbox. Saved-map navigation uses AMCL and Nav2. | [EKF](../scripts/ekf_validation/README.md), [SLAM](../scripts/slam_validation/README.md), and [navigation](../scripts/navigation_validation/README.md) measurement workflows. |

## Configuration boundaries

- Geometry, inertial properties, sensor definitions: `amr_description/urdf/`.
- Main/test worlds and spawn defaults: `amr_gazebo/worlds/` and `launch/`.
- Wheel limiter constructor defaults: `amr_gazebo/amr_gazebo/wheel_limiter.py`.
- EKF state selection and noise matrices: `amr_localization/config/`.
- AMCL, costmaps, Smac, DWB, smoothing: `amr_navigation/config/nav2_params.yaml`.
- SLAM scan matching/graph settings: `amr_navigation/config/slam_toolbox.yaml`.
- Table poses, group membership, fallback IDs: `restaurant_tables.yaml`.

Integrated navigation prefers `restaurant_main.yaml`; standalone navigation
uses `restaurant.yaml` unless overridden. The integrated `world_type` argument
does not select the corresponding map automatically. Table poses are tied to
their map frame and should not be reused with an unrelated map.

Gazebo spawns `robot_description` expanded from `amr.urdf.xacro`. The package
share and existing resource paths provide the meshes and other model assets.
