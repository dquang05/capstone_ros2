# Workspace architecture

## Ownership and composition

The five `ament_python` packages already separate robot assets, simulation,
estimation, navigation, and orchestration. Keep this layout: moving launch
files or assets would affect package-share lookup and downstream commands.

`amr_bringup` includes a Gazebo launch, `amr_localization/ekf.launch.py`, and
either `amr_navigation/navigation.launch.py` or `slam.launch.py`. It also owns
integrated RViz layouts. Individual package launches remain useful for inspection.

| Entry point | Role |
|---|---|
| `amr_bringup/amr_navigation.launch.py` | Gazebo + EKF + saved-map AMCL/Nav2 + optional RViz |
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
| `/odometry/filtered` | EKF | Navigation odometry and evaluation |
| `/joint_states` | Gazebo joint-state system via bridge | Robot state publisher |
| `/ground_truth/odom` | Gazebo OdometryPublisher via bridge | Evaluation; not EKF input |

The base EKF configuration fuses wheel forward velocity/yaw rate and IMU
yaw/yaw rate/forward acceleration. `ekf_no_yaw.yaml` is an overlay for validation tooling; standard integrated bringup loads `ekf.yaml` alone.
Do not describe these as the same estimator profile.

Table goals use map coordinates. Ground-truth evaluation uses a separate,
hash-checked world-to-map survey; world coordinates are not map coordinates.
Do not align each recorded trajectory to ground truth, as that can conceal
localization error. Configured rates and covariance values are not measurements
of achieved frequency or accuracy.

## Velocity-command ownership

RViz and `dispatch_table` request NavigateToPose actions. The dispatcher reads
map-frame table poses, waits for results, and tries configured fallback IDs.
It does not implement motor control or a physical charging handshake.

For standard integrated navigation, controller/behavior commands pass through
Nav2's velocity smoother and collision monitor, then reach `/cmd_vel`.
`wheel_limiter` consumes `/cmd_vel`, publishes `/cmd_vel_limited`, and emits
`/wheel_limiter/command_stamped` for inspection. The bridge remaps its ROS
command subscription to `/cmd_vel_limited`; Gazebo still receives `cmd_vel`.

The limiter constrains tangential wheel velocity and wheel acceleration;
[motion limits](MOTION_LIMITS.md) explains conversion, coupling, and timeout
behavior. Avoid simultaneous teleoperation and Nav2 command publishers.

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

Ground truth is an evaluation stream, not localization feedback. This repository
does not implement an STM32 motor driver, bumper-triggered emergency stop,
battery/BMS interface, physical charging protocol, or caster suspension.
Software command gating and configured collision avoidance do not establish
certified safety or payload performance.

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

`amr.urdf.xacro` is the active robot model. The empty `model.sdf` is a legacy
placeholder and is not the spawned model. Preserve it until compatibility
with external model-browser workflows has been checked.
