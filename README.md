# Food Delivery AMR — ROS 2 Autonomous Navigation

![ROS 2 Jazzy](https://img.shields.io/badge/ROS%202-Jazzy-22314E)
![Gazebo Harmonic](https://img.shields.io/badge/Gazebo-Harmonic-22314E)
![Nav2](https://img.shields.io/badge/Navigation-Nav2-22314E)
![Python and C++](https://img.shields.io/badge/Code-Python%20%2B%20C%2B%2B-22314E)

This differential-drive autonomous mobile robot (AMR) maps a simulated pizza
restaurant, localizes on a saved map, and drives to configured delivery tables.
The software includes a wheel-space command limiter, an optional localization
supervisor that can pause motion and resume planning, and benchmark tools that
measure performance against Gazebo ground truth.

The workspace is the control software and simulation for *Design of an
Autonomous Food Delivery Robot for a Pizza Restaurant*, a Mechatronics
Engineering graduation thesis in the Talented Engineer Program at Ho Chi Minh
City University of Technology (HCMUT), Vietnam National University Ho Chi Minh
City. The wider thesis covers the drive wheels, casters, suspension, motors and
gearboxes, power distribution, battery sizing, embedded compute, LiDAR, and IMU
selection. This repository includes a SolidWorks-derived robot model and the
ROS 2 stack. Detailed mechanical and electrical designs are documented outside
this workspace.

## Simulation assets

Explore the [restaurant world](src/amr_gazebo/worlds/restaurant_blueprint.world),
its [saved occupancy grid](src/amr_navigation/maps/restaurant_main.pgm) and
[map metadata](src/amr_navigation/maps/restaurant_main.yaml), and the
[robot model](src/amr_description/urdf/amr.urdf.xacro). The quick start opens
Gazebo and RViz with the robot and map loaded.

## Engineering contributions

| Component | Project implementation |
|---|---|
| Differential-drive command limiting | Convert body commands to left/right tangential speeds, apply coupled speed and acceleration limits, then return a bounded body command to the Gazebo bridge. Includes command timeout handling. [Limiter](src/amr_gazebo/amr_gazebo/wheel_limiter.py) · [ROS node](src/amr_gazebo/amr_gazebo/wheel_limiter_node.py) |
| Localization supervision | Check scan endpoints against the saved map and combine fit with AMCL and TF evidence. Gate Nav2 velocity, check the visible swept area, and coordinate bounded rotation and AMCL service calls. Opt-in. [Supervisor](src/amr_navigation/amr_navigation/localization_supervisor.py) · [Evidence and policy](src/amr_navigation/amr_navigation/kidnapped_policy.py) |
| Mission continuity | A C++ behavior-tree decorator pauses child execution when localization permission expires. A ROS action relay can retain and resend a single map-frame goal across a managed Nav2 deactivation. Opt-in. [Decorator](src/amr_bt_nodes/src/localization_guard.cpp) · [Action relay](src/amr_navigation/amr_navigation/mission_relay.py) |
| Table delivery workflow | Resolve table IDs to map-frame poses, try configured fallback IDs on navigation failure, and wait for terminal confirmation of collection. [Dispatcher](src/amr_navigation/amr_navigation/dispatch_table.py) · [Table catalog](src/amr_navigation/config/restaurant_tables.yaml) |
| Simulation and measurement | Model geometry and link inertial properties in Xacro using SolidWorks STL visuals and primitive collisions. Register Gazebo geometry and poses to the map for independent evaluation. [Robot parameters](src/amr_description/urdf/properties.xacro) · [Validation tools](scripts/README.md) |

The stack integrates Gazebo DiffDrive and simulated sensors, the
`robot_localization` EKF, SLAM Toolbox, and Nav2. AMCL, Smac Planner 2D,
Rotation Shim, DWB, the layered costmaps, the velocity smoother, and the
collision monitor are upstream components configured in this workspace.
The [architecture guide](docs/ARCHITECTURE.md) maps each contribution to its
launch profile and available checks.

## Graduation thesis simulation results

| Experiment | Sample count | Recorded results |
|---|---:|---|
| Occupancy-grid mapping at 0.05 m/cell | 1 mapped environment | Map-to-world obstacle boundary deviation of **2.44 cm mean**, **5.65 cm P95**, and **8.15 cm maximum** |
| Autonomous navigation | 5 trials | **5/5** met the final pose criteria. Maximum final errors were **94.2 mm** and **4.35°**. Global-path tracking RMSE ranged from **36.0 to 70.3 mm**. |
| Recovery from an incorrect initial pose | 5 trials | **5/5** met the recovery criteria. Mean recovery completion time was **23.75 s**, with a **34.192 s** maximum. Maximum independently measured localization errors were **41.18 mm** and **0.871°**. |

These are historical Chapter 4 results for the thesis experiment configuration.
A separate scenario demonstrated costmap updates and replanning around a
stationary obstacle introduced after mapping. The [full trial tables and
measurement methods](docs/simulation_results.md) include an analysis of when
position error first fell below 100 mm in the three matched recordings.

## System architecture

The two launch modes share the simulated sensors, EKF, and drive pipeline.
Start one mode at a time.

```mermaid
flowchart LR
    subgraph Shared["Shared simulation and estimation"]
        G["Gazebo Harmonic and ROS–Gazebo bridge"]
        E["robot_localization EKF"]
        W["Wheel-space limiter"]
        G -->|"Wheel odometry and IMU"| E
        W -->|"Limited Twist"| G
    end
    subgraph Mapping["Mode A · Mapping"]
        S["SLAM Toolbox"]
        T["Keyboard teleoperation"]
        S -->|"Occupancy grid"| M["Map saver"]
    end
    subgraph Navigation["Mode B · Saved-map navigation"]
        A["AMCL and map server"]
        N["Nav2 · costmaps, Smac 2D, Rotation Shim + DWB"]
        V["Velocity smoother"]
        C["Collision monitor"]
        Q["RViz or table dispatcher"]
        H["Optional localization supervisor"]
        Q -->|"NavigateToPose"| N
        A -->|"map → odom and saved grid"| N
        N --> V
        V -->|"Default"| C
        V -->|"With auto relocalization"| H
        H --> C
        H -->|"Permission to BT guard and mission relay"| N
    end
    G -->|"LiDAR"| S
    G -->|"LiDAR"| A
    G -->|"LiDAR"| N
    G -->|"LiDAR"| C
    E -->|"odom → base_footprint"| S
    E -->|"Odometry TF"| A
    E -->|"Odometry and TF"| N
    T --> W
    C --> W
    G -->|"Ground-truth odometry"| B["Independent benchmark evaluation"]
```

SLAM Toolbox publishes `map → odom` in mapping mode. AMCL owns it in saved-map
navigation. The EKF publishes `odom → base_footprint`, and
`robot_state_publisher` supplies the remaining robot and sensor transforms.
The optional supervisor also reads LiDAR, map, EKF odometry, TF, and AMCL
outputs. The optional mission relay handles the public single-pose action.
See [topic ownership and validation profiles](docs/ARCHITECTURE.md).

## Workspace layout

| Package | Responsibility |
|---|---|
| [amr_description](src/amr_description/README.md) | Robot [Xacro](src/amr_description/urdf/), STL meshes, inertial model, and sensor definitions |
| [amr_gazebo](src/amr_gazebo/README.md) | [Restaurant worlds](src/amr_gazebo/worlds/), spawning, bridge, clock, and wheel limiting |
| [amr_localization](src/amr_localization/README.md) | [EKF configuration](src/amr_localization/config/) and launch |
| [amr_navigation](src/amr_navigation/README.md) | [Nav2 and SLAM configuration](src/amr_navigation/config/), saved maps, table dispatch, and optional localization supervision |
| [amr_bt_nodes](src/amr_bt_nodes/) | C++ BehaviorTree.CPP plugin for guarding Nav2 execution |
| [amr_bringup](src/amr_bringup/README.md) | Integrated [launch profiles](src/amr_bringup/launch/) and RViz layouts |

## Quick start

Use Ubuntu 24.04 with ROS 2 Jazzy and Gazebo Harmonic installed. Install
`ros-dev-tools` and `ros-jazzy-ros-gz` if needed.

```bash
git clone https://github.com/dquang05/capstone_ros2.git
cd capstone_ros2
source /opt/ros/jazzy/setup.bash
# Initialize rosdep once on a new machine: sudo rosdep init
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -r -y
colcon build --base-paths src --symlink-install
source install/setup.bash
```

In every new terminal, source the Jazzy underlay and the workspace overlay.
`--base-paths src` limits Colcon package discovery to the project packages.

### Navigate on the saved restaurant map

```bash
ros2 launch amr_bringup amr_navigation.launch.py
```

Wait for Nav2 activation and check the pose in RViz. Use **2D Pose Estimate**
if the starting pose needs correction, then send a **Nav2 Goal**. Use
`gui:=false` to hide Gazebo or `rviz:=false` to hide RViz. The main restaurant
and its saved map are the defaults. When using `world_type:=test`, also pass
a matching map with `map:=<absolute-path>`.

In another sourced terminal:

```bash
ros2 run amr_navigation dispatch_table --list
ros2 run amr_navigation dispatch_table 12
ros2 run amr_navigation dispatch_table --home
```

At a delivery stop, type `s` and press Enter to confirm collection. The
default wait after confirmation is three seconds. `--home` sends a goal to
table ID 0 and completes on arrival.

To try automatic relocalization, start navigation with
`auto_relocalization:=true` in a separate simulation run. Check that the
swept area is clear before testing recovery. See the
[operation guide](docs/LAUNCH_COMMANDS_GUIDE.md).

### Build a map by teleoperation

Stop navigation and start the mapping launch:

```bash
ros2 launch amr_bringup amr_slam.launch.py gui:=false
```

In a separate sourced terminal, with `ros-jazzy-teleop-twist-keyboard` installed:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel
```

From another sourced terminal, save the map to a new location:

```bash
mkdir -p report/maps
ros2 run nav2_map_server map_saver_cli -f "$PWD/report/maps/restaurant_new" \
  --ros-args -p use_sim_time:=true
```

Stop mapping before loading the new YAML with `map:=<absolute-path>` in the
navigation launch. Table destinations are tied to the original map frame.

## Testing and validation

```bash
PYTHONPATH=src/amr_gazebo python3 -m pytest src/amr_gazebo/test/test_wheel_limiter.py -q
colcon test --base-paths src
colcon test-result --verbose
```

Package checks include unit tests for wheel limiting, clock routing, table
confirmation, localization helpers, and the mission relay, plus ament lint
tests. The [validation tools](scripts/README.md) include numerical regression
suites and separate Gazebo workflows for EKF, navigation, recovery, mapping,
wheel-track calibration, and mechanical response. Ground-truth checks use
time-aligned Gazebo data and, where required, a surveyed world-to-map transform.
Record the world, map, launch profile, and parameters when running live trials.

## Limitations

Validation is simulation-only. The model simplifies suspension, traction,
and motor/driver dynamics, and sensor noise is based on simulation
assumptions. Moving obstacles and pedestrians are outside the reported
experiments. Delivery is controlled through ROS actions and a terminal CLI.
See the [experimental scope](docs/simulation_results.md#scope-and-limitations).

## Documentation and license

- [Engineering documentation](docs/README.md)
- [Launch and operation guide](docs/LAUNCH_COMMANDS_GUIDE.md)
- [Contributor guide](CONTRIBUTING.md)
- [MIT license](LICENSE) for original code, configuration, documentation, and authored STL assets. The inherited ROS/ament tests retain Apache-2.0. [Third-party notices](THIRD_PARTY_NOTICES.md)
