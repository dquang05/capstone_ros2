# Simulation model and configured parameters

This reference describes the current source model, not a hardware datasheet.
Values below are declared or derived from the linked files; frequencies are
configured rates rather than measured throughput. Launch overrides and installed
plugin defaults must be considered when interpreting a running system.

## Geometry and drive calibration

Source: [properties.xacro](../src/amr_description/urdf/properties.xacro),
[drive wheels](../src/amr_description/urdf/drive_wheels.xacro), and
[caster wheels](../src/amr_description/urdf/caster_wheels.xacro).

| Quantity | Source value | Meaning |
|---|---:|---|
| Chassis / housing XY envelope | 0.60 × 0.60 m | Square base dimensions |
| Chassis plate thickness | 0.010 m | Primitive plate collision |
| Chassis ground clearance | 0.027 m | Nominal bottom elevation |
| Summed URDF inertial mass | 65.0 kg | Model mass, not a measured payload rating |
| Drive-wheel radius / collision width | 0.075 / 0.050 m | Simulated cylinder. The mechanical design specifies a nominal width of 0.040 m. |
| Wheel-center Y positions | ±0.250 m | Geometric separation 0.500 m |
| Separation multiplier | 1.10 | Simulation adjustment for observed turning behavior |
| Effective DiffDrive / limiter track | 0.550 m | Command/odometry conversion |
| Caster radius | 0.025 m | Four fixed-joint spheres |
| Caster XY positions | X=±0.193, Y=±0.225 m | Relative to `base_link` |

The 0.500 m center separation sets the wheel joint locations. DiffDrive
uses the 0.550 m effective separation for command conversion and wheel
odometry, and the wheel limiter uses the same effective parameter. This
adjustment applies to the simulated setup. See the
[wheel-track validation record](WHEEL_TRACK_VALIDATION.md).

The casters are frictionless sphere approximations, not explicit swivel-wheel
or suspension mechanisms. Drive-wheel `mu1/mu2` are 1.0/1.0; caster values are
0.0/0.0. URDF contact extensions do not establish how every physics backend
interprets stiffness/damping. Visual CAD meshes and collision primitives serve
different purposes.

## Motion commands

Sources: [wheel limiter](../src/amr_gazebo/amr_gazebo/wheel_limiter.py),
[Gazebo plugins](../src/amr_description/urdf/gazebo.xacro), and
[Nav2 YAML](../src/amr_navigation/config/nav2_params.yaml).

| Limit / rate | Value |
|---|---:|
| DWB and smoother maximum forward body speed | 0.30 m/s |
| DWB and smoother maximum angular speed | 0.80 rad/s |
| Per-wheel tangential speed limit | 1.0 m/s |
| Per-wheel tangential acceleration/deceleration | 0.50 m/s² |
| Straight-motion body acceleration maximum | 0.50 m/s² |
| Pure-spin angular acceleration maximum | 1.818181818 rad/s² |
| Wheel-limiter timer | 0.02 s |
| Wheel-limiter command timeout / maximum step interval | 0.50 / 0.10 s |

The per-axis extrema cannot both be used simultaneously: wheel limits require
`|a| + 0.275|alpha| <= 0.50`. See [motion limits](MOTION_LIMITS.md).
The timeout ramps down; it is not an emergency-stop interface.

## Physics and sensors

Both shipped worlds declare `max_step_size=0.004 s` and target
`real_time_factor=1.0`. This does not guarantee real-time performance.

### LiDAR

Source: [lidar.xacro](../src/amr_description/urdf/lidar.xacro).

| Property | Configuration |
|---|---|
| Type / topic / frame | `gpu_lidar` / `/scan` / `laser_frame` |
| Update rate | 10 Hz |
| Horizontal field of view | Approximately 150°, ±1.3089969 rad |
| Samples / horizontal resolution multiplier | 360 / 1 |
| Range / range resolution | 0.15–12.0 m / 0.01 m |
| Gaussian noise mean / standard deviation | 0 / 0.00324037 m |
| Nominal optical-plane height | 0.107 m above `base_footprint` ground plane |

360 samples does not mean 360° coverage. Hardware model names in old CAD
comments do not establish the specifications of a physical device.

### IMU

Source: [imu.xacro](../src/amr_description/urdf/imu.xacro).
The simulated `imu` publishes `/imu/data` in `imu_link` at 100 Hz. Gaussian
noise means are zero; configured standard deviations are:

| Axis | Angular velocity (rad/s) | Linear acceleration (m/s²) |
|---|---:|---:|
| X | 0.00115758 | 0.01090871 |
| Y | 0.00212838 | 0.01170470 |
| Z | 0.00126886 | 0.01292285 |

No separate magnetometer topic is implemented. Noise settings are not proof
of the covariance values carried by bridged ROS messages.

### Odometry

DiffDrive publishes wheel odometry at 50 Hz with `odom/base_footprint` frames.
A separate OdometryPublisher publishes planar model ground truth at 50 Hz
with `world/base_footprint` frames. JointStatePublisher selects the two drive
joints; its rate is not explicitly configured. See [architecture](ARCHITECTURE.md)
for bridge routes and TF ownership.

## Navigation configuration

Source: [nav2_params.yaml](../src/amr_navigation/config/nav2_params.yaml).

| Component | Selected settings |
|---|---|
| AMCL | DifferentialMotionModel, `likelihood_field`, 500–3000 particles, 120 beams |
| Global costmap | `map`, 0.05 m resolution, update/publish 1 Hz, static + obstacle + inflation |
| Local costmap | `odom`, rolling 4 × 4 m, 0.05 m resolution, update 5 Hz / publish 2 Hz |
| Footprint | Four vertices at (±0.30, ±0.30) m in both costmaps |
| Inflation | Global 0.45 m / factor 3.5 m⁻¹; local 0.36 m / factor 5.0 m⁻¹ |
| Scan obstacle marking / ray clearing maximum | 10.0 / 12.0 m |
| SmacPlanner2D | Cost multiplier 5.0, goal tolerance 0.5 m, planning-time limit 2.0 s |
| Smac internal smoother | Weights 0.3 smooth / 0.2 data, 1000 iterations, tolerance 1e-10 |
| DWB | 10 Hz; 20 × 1 × 25 velocity samples; 1.5 s rollout horizon |
| Goal checker | Position tolerance 0.05 m; yaw tolerance 0.0872664626 rad (5°) |
| Progress checker | Required displacement 0.15 m within 15 s |
| Velocity smoother | 20 Hz, open-loop feedback, timeout 0.5 s |
| Collision monitor | Footprint approach action, 0.6 s collision horizon |

Footprint padding is not explicitly set here; do not equate the YAML polygon
with a measured published/padded footprint without inspecting the active node.
Docking/waypoint sections exist in the YAML, but the table dispatcher only
sends navigation goals. A home goal does not perform physical charging.

## Estimator and SLAM profiles

[ekf.yaml](../src/amr_localization/config/ekf.yaml) configures 50 Hz planar
fusion, `sensor_timeout=0.1 s`, wheel vx/yaw-rate, and IMU yaw/yaw-rate/ax.
`use_control=false`. Validation overlays disable direct IMU yaw while keeping
yaw-rate and ax. Standard bringup does not apply that overlay.

The thesis appendix describes the default process noise covariance Q.
All five recorded recovery trials used the explicit Q in the current base
configuration. Ten diagonal entries differ from the defaults in
`robot_localization` 3.8.3. See the
[historical results and configuration notes](simulation_results.md#current-workspace-and-experimental-evidence).

[slam_toolbox.yaml](../src/amr_navigation/config/slam_toolbox.yaml) selects
asynchronous mapping through launch, 0.05 m map resolution, 0.15–12 m scan
range, 0.10 m/rad motion thresholds, 2 s map updates, and 0.02 s TF publication.
Loop closure is enabled with a 4 m search distance. Ceres is configured with
`SPARSE_NORMAL_CHOLESKY` and Levenberg–Marquardt. These are separate from the
AMCL settings used in saved-map navigation.
