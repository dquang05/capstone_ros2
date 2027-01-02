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

This repository contains the control software and simulation for *Design of an
Autonomous Food Delivery Robot for a Pizza Restaurant*, a Mechatronics
Engineering graduation thesis in the Talented Engineer Program at Ho Chi Minh
City University of Technology (HCMUT), Vietnam National University Ho Chi Minh
City. The thesis also covers mechanical and electrical system design.

## Robot model

<table align="center">
  <tr><th>SolidWorks assembly</th><th>Gazebo model</th></tr>
  <tr>
    <td align="center"><img src="docs/assets/images/robot-solidworks.jpeg" height="235" alt="SolidWorks assembly showing the chassis, drive wheels, and three serving trays"></td>
    <td align="center"><img src="docs/assets/images/robot-gazebo.png" height="235" alt="Food delivery robot spawned in Gazebo with the CAD-derived body and trays"></td>
  </tr>
</table>

The [Xacro model](src/amr_description/urdf/amr.urdf.xacro) uses SolidWorks-derived
visual meshes, primitive collision geometry, and analytical link inertias.

## Engineering contributions

| Component | Project implementation |
|---|---|
| Differential-drive command limiting | Convert body commands to left/right tangential speeds, apply coupled speed and acceleration limits, then return a bounded body command to the Gazebo bridge. Includes command timeout handling. [Limiter](src/amr_gazebo/amr_gazebo/wheel_limiter.py) · [ROS node](src/amr_gazebo/amr_gazebo/wheel_limiter_node.py) |
| Localization supervision | Check scan endpoints against the saved map and combine fit with AMCL and TF evidence. An opt-in recovery state machine gates Nav2 velocity, checks the visible swept area, and coordinates bounded rotation and AMCL service calls. [Supervisor](src/amr_navigation/amr_navigation/localization_supervisor.py) · [Evidence and policy](src/amr_navigation/amr_navigation/kidnapped_policy.py) |
| Mission continuity | A C++ behavior-tree decorator pauses child execution when localization permission expires. A ROS action relay can retain and resend a single map-frame goal across a managed Nav2 deactivation. Opt-in. [Decorator](src/amr_bt_nodes/src/localization_guard.cpp) · [Action relay](src/amr_navigation/amr_navigation/mission_relay.py) |
| Table delivery workflow | Resolve table IDs to map-frame poses, try configured fallback IDs on navigation failure, and wait for terminal confirmation of collection. [Dispatcher](src/amr_navigation/amr_navigation/dispatch_table.py) · [Table catalog](src/amr_navigation/config/restaurant_tables.yaml) |
| Independent validation | Register Gazebo geometry and ground-truth poses to the map for independent scoring. Automated regression suites cover measurement, pose alignment, and recovery policy. [Validation tools](scripts/README.md) |

The stack integrates Gazebo DiffDrive and simulated sensors, the
`robot_localization` EKF, SLAM Toolbox, and Nav2. AMCL, Smac Planner 2D,
Rotation Shim, DWB, the layered costmaps, the velocity smoother, and the
collision monitor are upstream components configured in this workspace.
The [architecture guide](docs/ARCHITECTURE.md) maps each contribution to its
launch profile and available checks.

## Autonomous navigation

![The restaurant in Gazebo beside RViz, where Nav2 displays a revised route around a stationary obstacle](docs/assets/images/navigation-replanned.jpeg)

Gazebo shows the restaurant geometry. RViz shows the saved map and revised
route after a stationary obstacle was added. The [simulation study](docs/simulation_results.md#autonomous-navigation)
includes the original path and the replanned path.

## Graduation thesis simulation results

| Experiment | Sample count | Recorded results |
|---|---:|---|
| Occupancy-grid mapping at 0.05 m/cell | 1 mapped environment | Map-to-world obstacle boundary deviation of **2.44 cm mean**, **5.65 cm P95**, and **8.15 cm maximum** |
| Autonomous navigation | 5 trials | **5/5** met the final pose criteria. Maximum final errors were **94.2 mm** and **4.35°**. Global-path tracking RMSE ranged from **36.0 to 70.3 mm**. |
| Recovery from an incorrect initial pose | 5 trials | **5/5** met the recovery criteria. Median first position error below **100 mm** was at **6.964 s**. Mean recovery completion was **23.75 s**. Maximum final localization errors were **41.18 mm** and **0.871°**. |

These are historical Chapter 4 results. See the [trial tables and measurement
methods](docs/simulation_results.md) for the experiment configuration and per-trial data.

## Localization recovery

![Five recorded position-error curves on a logarithmic scale, with reference lines at 100 mm and 50 mm](docs/assets/plots/recovery_convergence.svg)

Position error was measured independently against Gazebo ground truth.
The [recovery analysis](docs/simulation_results.md#initial-convergence-and-recovery-completion)
reports first crossing, sustained convergence, internal completion, and
post-stop validation.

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
git clone https://github.com/dquang05/ros2-food-delivery-amr.git
cd ros2-food-delivery-amr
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
