"""Dedicated manual mapping bringup; launch directly by absolute filename."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    root = Path(__file__).resolve().parents[2]
    share = lambda p: Path(get_package_share_directory(p))
    include = lambda path, args: IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(path)), launch_arguments=args.items()
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("gui", default_value="true"),
            DeclareLaunchArgument("rviz", default_value="true"),
            include(
                share("amr_gazebo") / "launch/restaurant_main.launch.py",
                {"gui": LaunchConfiguration("gui"), "use_sim_time": "true"},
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
                output="screen",
            ),
            include(share("amr_navigation") / "launch/slam.launch.py", {"use_sim_time": "true"}),
            Node(
                package="rviz2",
                executable="rviz2",
                name="rviz2",
                arguments=["-d", str(root / "scripts/slam_validation/manual_mapping.rviz")],
                parameters=[{"use_sim_time": True}],
                condition=IfCondition(LaunchConfiguration("rviz")),
            ),
        ]
    )
