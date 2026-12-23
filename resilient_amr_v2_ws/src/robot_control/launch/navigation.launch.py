"""Launch Nav2 localization (map_server + AMCL) and navigation stack."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_ctrl = get_package_share_directory('robot_control')
    params_file = os.path.join(pkg_ctrl, 'config', 'nav2_params.yaml')
    map_yaml = LaunchConfiguration('map').perform(context)
    cmd_vel_out = LaunchConfiguration('nav_cmd_vel_topic').perform(context)
    use_raw = LaunchConfiguration('use_raw_sensors').perform(context).lower() == 'true'

    scan_remaps = [('/sensors/scan', '/raw/scan')] if use_raw else []

    lifecycle_nodes = [
        'map_server',
        'amcl',
        'controller_server',
        'planner_server',
        'behavior_server',
        'bt_navigator',
        'velocity_smoother',
    ]

    return [
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[params_file, {'yaml_filename': map_yaml}],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            parameters=[params_file],
            remappings=scan_remaps,
        ),
        Node(
            package='nav2_controller',
            executable='controller_server',
            name='controller_server',
            output='screen',
            parameters=[params_file],
            remappings=scan_remaps + [('cmd_vel', 'cmd_vel_unsmoothed')],
        ),
        Node(
            package='nav2_planner',
            executable='planner_server',
            name='planner_server',
            output='screen',
            parameters=[params_file],
            remappings=scan_remaps,
        ),
        Node(
            package='nav2_behaviors',
            executable='behavior_server',
            name='behavior_server',
            output='screen',
            parameters=[params_file],
            remappings=scan_remaps + [('cmd_vel', 'cmd_vel_unsmoothed')],
        ),
        Node(
            package='nav2_bt_navigator',
            executable='bt_navigator',
            name='bt_navigator',
            output='screen',
            parameters=[params_file],
        ),
        Node(
            package='nav2_velocity_smoother',
            executable='velocity_smoother',
            name='velocity_smoother',
            output='screen',
            parameters=[params_file],
            remappings=[
                ('cmd_vel', 'cmd_vel_unsmoothed'),
                ('cmd_vel_smoothed', cmd_vel_out),
            ],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'autostart': True,
                'bond_timeout': 10.0,
                'node_names': lifecycle_nodes,
            }],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to map YAML file'),
        DeclareLaunchArgument(
            'nav_cmd_vel_topic',
            default_value='/cmd_vel_nav',
            description='Output velocity topic from Nav2 velocity_smoother',
        ),
        DeclareLaunchArgument(
            'use_raw_sensors',
            default_value='false',
            description='If true, Nav2 consumes /raw/scan directly (without fault_injector)',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
