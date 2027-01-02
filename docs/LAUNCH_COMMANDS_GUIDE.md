# Launch and operation guide

Run commands from the workspace root. Source both environments in every terminal:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
```

Build after changing metadata, executables, or installed assets:

```bash
colcon build --base-paths src --symlink-install
source install/setup.bash
```

## Standard navigation

```bash
ros2 launch amr_bringup amr_navigation.launch.py
# Alternative: keep RViz, disable only the Gazebo window
ros2 launch amr_bringup amr_navigation.launch.py gui:=false
```

Run alternatives separately. `rviz:=false` controls RViz independently.
Standard bringup composes Gazebo, robot state publisher, sensor bridge,
wheel limiter, base EKF, AMCL, Nav2, and RViz. Wait for activation and check
localization before using RViz Nav2 Goal. Use 2D Pose Estimate when an initial
localization correction is needed.

```bash
ros2 launch amr_bringup amr_navigation.launch.py \
  map:="$PWD/src/amr_navigation/maps/restaurant_main.yaml"
```

Integrated navigation prefers `restaurant_main.yaml`; standalone
`amr_navigation/navigation.launch.py` defaults to `restaurant.yaml`.
Selecting `world_type:=test` changes the world only; also pass a map surveyed
for that environment. The main restaurant spawn is `(8.85, -3.80, 3.14159)`
in world coordinates, not a map-frame goal.

### Optional automatic relocalization

Start a separate navigation session with the integrated supervisor:

```bash
ros2 launch amr_bringup amr_navigation.launch.py auto_relocalization:=true
```

The option defaults to `false`. Check the full swept region before exercising
recovery because the front LiDAR covers approximately 150°. Use **2D Pose
Estimate** if the supervisor requests assistance. For command routing, action
ownership, and limits, see the
[navigation package guide](../src/amr_navigation/README.md#optional-automatic-relocalization).
For an operator-triggered trial with independent ground-truth scoring, use
the [dedicated benchmark](AMCL_KIDNAPPED_RECOVERY.md) in its own session.

## Table missions

In a separate sourced terminal with navigation already active:

```bash
ros2 run amr_navigation dispatch_table --list
ros2 run amr_navigation dispatch_table 12
ros2 run amr_navigation dispatch_table --home
ros2 run amr_navigation dispatch_table --help
```

The installed module is the implementation; the source-tree script is only a
wrapper. The dispatcher loads `restaurant_tables.yaml`, submits map-frame goals,
and tries configured fallback IDs after failures. After arriving at a table,
type `s` and press Enter to confirm food collection. The dispatcher then waits
three seconds before returning success. `--wait` changes the delay after
confirmation. Arrival at the configured home destination (default ID 0)
completes immediately. To serve two tables and then return home:

```bash
ros2 run amr_navigation dispatch_table 1 && \
ros2 run amr_navigation dispatch_table 2 && \
ros2 run amr_navigation dispatch_table --home
```

Confirm each delivery in the same terminal, including at fallback stops.
The catalog lists configured positions, not live table-occupancy detection.

### Configured table catalog

Source: [restaurant_tables.yaml](../src/amr_navigation/config/restaurant_tables.yaml).
Coordinates below are map-frame x/y/yaw, with yaw converted to degrees for display.

| ID | Code | Position (m) | Yaw (°) | Fallback IDs |
|---|---|---|---:|---|
| 0 | `HOME_DOCK` | (0.00, 0.00) | 0.0 | [] |
| 1 | `CIRC_SE_NORTH` | (8.96, -3.37) | 30.5 | [2, 3] |
| 2 | `CIRC_SE_SW` | (11.75, 0.64) | 180.0 | [1, 3] |
| 3 | `CIRC_SE_SE` | (8.75, 1.53) | -160.1 | [1, 2] |
| 4 | `CENTER_NORTH` | (11.92, -6.28) | 59.5 | [5, 6, 7] |
| 5 | `CENTER_SOUTH` | (12.30, -1.06) | -149.5 | [4, 6, 7] |
| 6 | `CENTER_EAST` | (9.50, -3.43) | -59.5 | [4, 5, 7] |
| 7 | `CENTER_WEST` | (14.75, -3.66) | 180.0 | [4, 5, 6] |
| 8 | `CIRC_N_SW` | (15.46, -7.94) | 119.7 | [9, 10] |
| 9 | `CIRC_N_SE` | (10.49, -7.16) | -69.8 | [8, 10] |
| 10 | `CIRC_N_SOUTH` | (12.83, -6.86) | -98.5 | [8, 9] |
| 11 | `G02_NE_NORTH` | (7.35, -7.74) | 8.5 | [12, 13] |
| 12 | `G02_NE_SW` | (9.35, -4.05) | -135.0 | [11, 13] |
| 13 | `G02_NE_SE` | (6.44, -4.56) | -69.8 | [11, 12] |
| 14 | `G02_SW_NORTH` | (16.47, -2.98) | 30.5 | [15, 16] |
| 15 | `G02_SW_SW` | (14.80, 0.40) | -150.0 | [14, 16] |
| 16 | `G02_SW_SE` | (14.99, 0.45) | -69.8 | [14, 15] |
| 17 | `WEST_ROW_NORTH` | (14.58, -6.13) | -49.1 | [18] |
| 18 | `WEST_ROW_SOUTH` | (14.58, -4.75) | -49.1 | [17] |
| 19 | `GROUP_01_SE` | (8.66, 1.50) | -159.9 | [3] |
| 20 | `AREA_08_BAR` | (-1.55, 0.50) | 180.0 | [] |

Keep the table YAML paired with its map. A new map registration can require
new goal poses even when the restaurant geometry looks unchanged.

## Mapping

Stop the navigation session before starting a mapping session:

```bash
ros2 launch amr_bringup amr_slam.launch.py gui:=false
```

From another sourced terminal with `teleop_twist_keyboard` installed:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel
```

Save to a new location:

```bash
mkdir -p report/maps
ros2 run nav2_map_server map_saver_cli -f "$PWD/report/maps/restaurant_new" \
  --ros-args -p use_sim_time:=true
```

Use the saved YAML with `map:=<absolute-path>` for a later navigation session.
Standard mapping uses the base EKF. Recorded mapping with the no-yaw overlay
is a distinct workflow described in [SLAM validation](../scripts/slam_validation/README.md).

## Standalone inspection

```bash
ros2 launch amr_description display.launch.py
ros2 launch amr_gazebo restaurant_main.launch.py spawn_robot:=false
ros2 launch amr_gazebo restaurant_test.launch.py
rviz2 -d "$PWD/src/amr_bringup/rviz/nav2.rviz" --ros-args -p use_sim_time:=true
```

These are independent inspection options, not a sequence to run together.
Robot-only display uses a joint-state GUI; do not start it alongside Gazebo's
joint-state source. `restaurant_world.launch.py` is a compatibility alias for
the test world. `view_restaurant_blueprint.launch.py` is an alias for the main
world without spawning a robot.

## Diagnostics and ownership

```bash
ros2 topic hz /scan
ros2 topic hz /imu/data
ros2 topic hz /odometry/filtered
ros2 topic echo /cmd_vel_limited
ros2 run tf2_ros tf2_echo map base_footprint
```

Configured rates are scan 10 Hz, IMU 100 Hz, and EKF 50 Hz. Check actual
throughput with topic measurements. Default command flow is Nav2 smoother/collision monitor
→ `/cmd_vel` → wheel limiter → `/cmd_vel_limited` → bridge → Gazebo `cmd_vel`.
Avoid competing teleop/navigation publishers.

For a package-not-found error, confirm the working directory, build result,
and overlay sourcing. For missing map/TF, check the selected mode, lifecycle
activation, initial pose, and `/clock`. A test world with the main map is not
a valid localization setup merely because both files load.

## Validation workflows

[Scripts index](../scripts/README.md) separates the available tools:

- [Navigation recording](../scripts/navigation_validation/README.md): manually
  issued RViz goals, separate per-mission speed and causal global/local plan errors.
- [Kidnapped recovery](AMCL_KIDNAPPED_RECOVERY.md): bounded active rotation and
  independent stationary validation; different from the passive recorder.
- [EKF validation](../scripts/ekf_validation/README.md): controlled motion and
  optional parallel filter comparison.
- [SLAM validation](../scripts/slam_validation/README.md): manual mapping capture
  and offline geometric map evaluation.
- [Wheel-track validation](../scripts/wheel_track_validation/README.md): isolated
  copied-model calibration trials.

Use one workflow at a time. Unified validation has its own runtime gate and
EKF overlay; its command routing and metrics should not be attributed to a
standard bringup session that does not include them.
