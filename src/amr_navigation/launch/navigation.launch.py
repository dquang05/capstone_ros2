"""
Launch saved-map Nav2.

Integrated bringup overrides the standalone map default.
"""

import os
from pathlib import Path
from tempfile import TemporaryDirectory
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.actions import OpaqueFunction, RegisterEventHandler, SetLaunchConfiguration
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetRemap
import yaml


def configure_guard(context):
    """Decorate both installed default trees in a launch-scoped directory."""
    directory = TemporaryDirectory(prefix='amr_guard_')
    folder = Path(directory.name)
    source = Path(LaunchConfiguration('params_file').perform(context))
    config = yaml.safe_load(source.read_text())
    bt = config['bt_navigator']['ros__parameters']
    # Allow FollowPath cancellation to span several controller cycles.
    bt['default_cancel_timeout'] = max(500, bt.get('default_cancel_timeout', 0))
    bt.setdefault('plugin_lib_names', []).append('amr_localization_guard')
    trees = Path(get_package_share_directory('nav2_bt_navigator')) / 'behavior_trees'
    for kind in ('to_pose', 'through_poses'):
        key = f'default_nav_{kind}_bt_xml'
        default = trees / f'navigate_{kind}_w_replanning_and_recovery.xml'
        tree = ET.parse(bt.get(key) or default)
        root = tree.getroot()
        main = root.find("BehaviorTree[@ID='%s']" % root.get('main_tree_to_execute', 'MainTree'))
        child = main[0]
        main.remove(child)
        ET.SubElement(main, 'LocalizationGuard').append(child)
        bt[key] = str(folder / default.name)
        tree.write(bt[key])
    config['collision_monitor']['ros__parameters']['cmd_vel_in_topic'] = 'cmd_vel_supervised'
    output = folder / 'nav2.yaml'
    output.write_text(yaml.safe_dump(config))
    cleanup = OpaqueFunction(function=lambda _: directory.cleanup())
    return [RegisterEventHandler(OnShutdown(on_shutdown=[cleanup])),
            SetLaunchConfiguration('params_file', str(output))]


def generate_launch_description():
    pkg_amr_navigation = get_package_share_directory('amr_navigation')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    # Default paths
    default_map_file = os.path.join(pkg_amr_navigation, 'maps', 'restaurant.yaml')
    default_params_file = os.path.join(pkg_amr_navigation, 'config', 'nav2_params.yaml')

    # Launch configuration variables
    use_sim_time = LaunchConfiguration('use_sim_time')
    map_yaml_file = LaunchConfiguration('map')
    params_file = LaunchConfiguration('params_file')
    autostart = LaunchConfiguration('autostart')
    use_composition = LaunchConfiguration('use_composition')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time', default_value='true', description='Use simulation (Gazebo) clock if true'
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map', default_value=default_map_file, description='Full path to map yaml file to load'
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=default_params_file,
        description='Full path to the ROS2 parameters file to use for all launched nodes',
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart', default_value='true', description='Automatically startup the nav2 stack'
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        'use_composition', default_value='False', description='Whether to use composed bringup'
    )

    # Include Nav2 bringup launch
    nav2_bringup_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_yaml_file,
            'use_sim_time': use_sim_time,
            'params_file': params_file,
            'autostart': autostart,
            'use_composition': use_composition,
        }.items(),
    )

    return LaunchDescription(
        [
            declare_use_sim_time_cmd,
            declare_map_yaml_cmd,
            declare_params_file_cmd,
            declare_autostart_cmd,
            declare_use_composition_cmd,
            DeclareLaunchArgument('auto_relocalization', default_value='false'),
            OpaqueFunction(
                function=configure_guard,
                condition=IfCondition(LaunchConfiguration('auto_relocalization')),
            ),
            Node(
                package='amr_navigation',
                executable='localization_supervisor',
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
                condition=IfCondition(LaunchConfiguration('auto_relocalization')),
            ),
            Node(
                package='amr_navigation',
                executable='mission_relay',
                parameters=[{'use_sim_time': use_sim_time}],
                output='screen',
                condition=IfCondition(LaunchConfiguration('auto_relocalization')),
            ),
            GroupAction(actions=[
                SetRemap(
                    src='navigate_to_pose', dst='nav2_internal/navigate_to_pose',
                    condition=IfCondition(LaunchConfiguration('auto_relocalization')),
                ),
                nav2_bringup_cmd,
            ]),
        ]
    )
