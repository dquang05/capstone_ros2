"""Existing physical model and Nav2 settings, isolated benchmark command ownership."""

from pathlib import Path
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    ExecuteProcess,
    GroupAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    root = Path(__file__).resolve().parents[2]
    share = lambda p: Path(get_package_share_directory(p))
    include = lambda p, a: IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(p)), launch_arguments=a.items()
    )
    params = str(root / "src/amr_navigation/config/nav2_params.yaml")
    actions = [
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("kidnapped_profile", default_value="false"),
        GroupAction(
            [
                SetRemap(src="wheel_limiter:/cmd_vel", dst="/benchmark/owned_cmd_vel"),
                include(
                    share("amr_gazebo") / "launch/restaurant_main.launch.py",
                    {
                        "world": str(root / "src/amr_gazebo/worlds/restaurant_blueprint.world"),
                        "gui": LaunchConfiguration("gui"),
                        "use_sim_time": "true",
                    },
                ),
            ]
        ),
        Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_filter_node",
            parameters=[
                str(share("amr_localization") / "config/ekf.yaml"),
                str(root / "src/amr_localization/config/ekf_no_yaw.yaml"),
                {"use_sim_time": True},
            ],
        ),
        Node(
            package="nav2_map_server",
            executable="map_server",
            name="map_server",
            parameters=[
                params,
                {
                    "use_sim_time": True,
                    "yaml_filename": str(root / "src/amr_navigation/maps/restaurant_main.yaml"),
                },
            ],
        ),
        Node(
            package="nav2_amcl",
            executable="amcl",
            name="amcl",
            parameters=[
                params,
                {
                    "use_sim_time": True,
                    "set_initial_pose": ParameterValue(
                        LaunchConfiguration("auto_initial_pose"), value_type=bool
                    ),
                },
            ],
        ),
        ExecuteProcess(
            cmd=[sys.executable, str(root / "scripts/navigation_validation/runtime.py")],
            output="screen",
        ),
    ]
    # Keep the original Nav2 command pipeline, putting the output of collision_monitor behind the gate.
    for pkg, exe, name, remaps in [
        (
            "nav2_controller",
            "controller_server",
            "controller_server",
            [("cmd_vel", "cmd_vel_nav")],
        ),
        ("nav2_planner", "planner_server", "planner_server", []),
        ("nav2_smoother", "smoother_server", "smoother_server", []),
        ("nav2_behaviors", "behavior_server", "behavior_server", [("cmd_vel", "cmd_vel_nav")]),
        ("nav2_bt_navigator", "bt_navigator", "bt_navigator", []),
        (
            "nav2_velocity_smoother",
            "velocity_smoother",
            "velocity_smoother",
            [("cmd_vel", "cmd_vel_nav")],
        ),
        (
            "nav2_collision_monitor",
            "collision_monitor",
            "collision_monitor",
            [("cmd_vel", "/benchmark/nav_cmd_vel")],
        ),
    ]:
        actions.append(
            Node(
                package=pkg,
                executable=exe,
                name=name,
                parameters=[params, {"use_sim_time": True, "enable_stamped_cmd_vel": False}],
                remappings=remaps,
                output="screen",
            )
        )
    actions += [
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="lifecycle_manager_benchmark",
            parameters=[
                {
                    "use_sim_time": True,
                    "autostart": True,
                    "node_names": [
                        "map_server",
                        "amcl",
                        "controller_server",
                        "planner_server",
                        "smoother_server",
                        "behavior_server",
                        "velocity_smoother",
                        "collision_monitor",
                        "bt_navigator",
                    ],
                }
            ],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", str(share("amr_bringup") / "rviz/nav2.rviz")],
            parameters=[{"use_sim_time": True}],
            remappings=[("navigate_to_pose", "/benchmark/navigate_to_pose")],
            condition=IfCondition(LaunchConfiguration("rviz")),
        ),
    ]
    # Profile selection is applied by a separate optional YAML layer, never to original files.
    # Replace AMCL parameters with a profile layer selected through launch conditions.
    from launch.conditions import UnlessCondition

    actions[6] = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        parameters=[
            params,
            {
                "use_sim_time": True,
                "set_initial_pose": ParameterValue(
                    LaunchConfiguration("auto_initial_pose"), value_type=bool
                ),
            },
        ],
        condition=UnlessCondition(LaunchConfiguration("kidnapped_profile")),
    )
    actions.insert(
        7,
        Node(
            package="nav2_amcl",
            executable="amcl",
            name="amcl",
            parameters=[
                params,
                str(root / "scripts/navigation_validation/kidnapped_amcl.yaml"),
                {
                    "use_sim_time": True,
                    "set_initial_pose": ParameterValue(
                        LaunchConfiguration("auto_initial_pose"), value_type=bool
                    ),
                },
            ],
            condition=IfCondition(LaunchConfiguration("kidnapped_profile")),
        ),
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "auto_initial_pose",
                default_value="true",
                description="Initialize AMCL from initial_pose in nav2_params.yaml; false for manual benchmark initialization",
            )
        ]
        + actions
    )
