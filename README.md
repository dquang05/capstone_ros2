# Food Delivery AMR · ROS 2 Simulation

A differential-drive autonomous mobile robot for restaurant food delivery,
built with **ROS 2 Jazzy**, **Gazebo Harmonic**, and **Nav2**. The workspace
combines a modular CAD-based robot, a restaurant blueprint environment,
sensor fusion, mapping, localization, and table-based mission dispatch.

## What the project includes

- Modular URDF/Xacro with visual meshes, analytical inertia, and primitive collisions.
- Main restaurant and simplified test worlds, with simulated LiDAR and IMU.
- Wheel odometry and IMU fusion through `robot_localization` EKF.
- Online mapping with SLAM Toolbox; saved-map localization with AMCL.
- Smac Planner 2D, DWB local control, layered costmaps, and velocity smoothing.
- Wheel-space speed/acceleration limiting and a table-dispatch CLI with fallback destinations.
- RViz configurations and engineering notes on calibration and validation.

This repository contains the simulation stack. Reported simulation results
are not hardware performance guarantees.

## Architecture

```mermaid
flowchart LR
    G[Gazebo Harmonic] -->|wheel odometry + IMU| E[EKF]
    G -->|LiDAR| L[SLAM Toolbox or AMCL]
    E -->|odom to base_footprint| L
    L -->|map to odom| N[Nav2: Smac 2D + DWB]
    T[Table dispatcher / RViz goal] --> N
    N --> S[Velocity smoother + collision monitor]
    S --> W[Wheel-space limiter]
    W -->|limited velocity via ROS–Gazebo bridge| G
```

Mapping and saved-map navigation are separate launch modes. The TF chain is
`map → odom → base_footprint → base_link → sensors`.
Ground-truth odometry is published for evaluation, separately from EKF inputs.
See [Architecture](docs/ARCHITECTURE.md) for topic ownership and configuration boundaries.

## Workspace layout

| Package | Responsibility | Entry points / assets |
|---|---|---|
| [amr_description](src/amr_description/README.md) | Robot geometry, frames, and inertia | `urdf/`, `meshes/visual/`, `display.launch.py` |
| [amr_gazebo](src/amr_gazebo/README.md) | Worlds, spawning, bridge, wheel limiting | `restaurant_main.launch.py`, `restaurant_test.launch.py` |
| [amr_localization](src/amr_localization/README.md) | EKF sensor fusion | `config/ekf.yaml`, `ekf.launch.py` |
| [amr_bt_nodes](src/amr_bt_nodes/) | Optional Nav2 localization guard | `src/localization_guard.cpp` |
| [amr_navigation](src/amr_navigation/README.md) | SLAM, Nav2, maps, mission dispatch | `config/`, `maps/`, `dispatch_table` |
| [amr_bringup](src/amr_bringup/README.md) | Integrated launch orchestration and RViz | `amr_navigation.launch.py`, `amr_slam.launch.py` |

`docs/` holds engineering documentation. `build/`, `install/`, `log/`,
`benchmark/`, and `report/` are local generated outputs. The tracked [scripts/](scripts/README.md) directory contains validation runners,
metric calculations, and regression suites. Generated trial data stays outside
version control.

## Build

Use Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic installed. Install the
ROS development tools `ros-dev-tools` and the Jazzy ROS–Gazebo integration
`ros-jazzy-ros-gz` if they are not already present. Run from the workspace root:

```bash
git clone https://github.com/dquang05/capstone_ros2.git
cd capstone_ros2
source /opt/ros/jazzy/setup.bash
# On a new machine, initialize rosdep once: sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --base-paths src --symlink-install
source install/setup.bash
```

The `--base-paths src` option keeps reference source trees in local reports
out of package discovery; Git ignore rules alone do not do this.

In **every new terminal**, change into the workspace and source both
`/opt/ros/jazzy/setup.bash` and `install/setup.bash`. Rebuild after adding
files, changing package metadata, or changing installed assets.

## Run navigation

```bash
ros2 launch amr_bringup amr_navigation.launch.py
```

This starts the main restaurant, robot, bridge, wheel limiter, EKF, AMCL,
Nav2, and RViz. Wait for Nav2 activation and check that the robot pose matches
the map before sending an RViz **Nav2 Goal**. Use **2D Pose Estimate** if the
initial localization needs correction.

Keep RViz while disabling the Gazebo window:

```bash
ros2 launch amr_bringup amr_navigation.launch.py gui:=false
```

For neither visualization window, add `rviz:=false`. Simulation still runs.

| Argument | Default | Purpose |
|---|---|---|
| `world_type` | `main` | `main` blueprint or `test` rectangular world |
| `gui` | `true` | Gazebo GUI |
| `rviz` | `true` | RViz window |
| `use_sim_time` | `true` | Use `/clock` |
| `map` | Installed `restaurant_main.yaml`, with `restaurant.yaml` fallback | Saved map to load |

When selecting `world_type:=test`, also select a map surveyed for that world;
changing the world argument alone does not switch the map.

### Table missions

In another sourced terminal:

```bash
ros2 run amr_navigation dispatch_table --list
ros2 run amr_navigation dispatch_table 12
ros2 run amr_navigation dispatch_table --home
```

The dispatcher uses map-frame poses in `restaurant_tables.yaml` (IDs 0–20).
If a destination fails, it attempts configured fallback tables in that group.
At a table, type `s` and press Enter to confirm food collection. The dispatcher
waits three seconds after confirmation before completing the delivery. Home
arrival completes without confirmation.
The home command navigates to ID 0; it does not implement physical charging
or contact docking. See [Operation guide](docs/LAUNCH_COMMANDS_GUIDE.md).

## Build a map

Stop the navigation launch before starting mapping:

```bash
ros2 launch amr_bringup amr_slam.launch.py gui:=false
```

In a separate sourced terminal, drive with `teleop_twist_keyboard` if installed:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel
```

Save to a new output location from another terminal:

```bash
mkdir -p report/maps
ros2 run nav2_map_server map_saver_cli --ros-args -p use_sim_time:=true \
  -f "$PWD/report/maps/restaurant_new"
```

Load the saved YAML using `map:=<absolute-path>`. Mapping and navigation must
not simultaneously publish competing `map → odom` transforms.

## Verify changes

Fast, ROS-independent wheel-limiter checks:

```bash
PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=src/amr_gazebo \
  python3 -m pytest src/amr_gazebo/test/test_wheel_limiter.py -q -p no:cacheprovider
```

After building, run the package suites:

```bash
colcon test --base-paths src
colcon test-result --verbose
```

Package suites include `ament_flake8`, `ament_pep257`, and copyright checks;
they are separate from the wheel-limiter numerical tests. Simulation
validation requires recording the world, map, launch profile, and parameters.
Tool regression commands are listed in [scripts/README.md](scripts/README.md).
Recorded results and their limits are indexed in [docs/README.md](docs/README.md).

## Documentation and contribution

- [Documentation index](docs/README.md): operation, calibration, design references.
- [Contributor guide](CONTRIBUTING.md): ownership, checks, and review expectations.
- [Validation tools](scripts/README.md): EKF, navigation, mapping, and wheel-track workflows.

## License

Original project code, configuration, documentation, and the author's STL
designs are licensed under [MIT](LICENSE). Inherited ROS/ament test templates
retain Apache-2.0. See [third-party notices](THIRD_PARTY_NOTICES.md) for file
scope and attribution. External dependencies retain their upstream licenses.
