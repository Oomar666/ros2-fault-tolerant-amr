"""Phase 3 baseline navigation bringup (Sim + ros2_control + EKF + twist_mux + Nav2)."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    pkg_sim = get_package_share_directory('robot_simulation')
    pkg_ctrl = get_package_share_directory('robot_control')
    pkg_bringup = get_package_share_directory('robot_bringup')

    headless = LaunchConfiguration('headless')
    controllers_yaml = os.path.join(pkg_ctrl, 'config', 'diff_drive_controllers.yaml')
    map_yaml = os.path.join(pkg_bringup, 'maps', 'resilient_warehouse.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_sim, 'launch', 'simulation.launch.py')
            ),
            launch_arguments={
                'headless': headless,
                'controllers_file': controllers_yaml,
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ctrl, 'launch', 'control.launch.py')
            ),
            launch_arguments={'use_raw_sensors': 'true'}.items(),
        ),
        # Start Nav2 once Gazebo clock + EKF TF are live
        TimerAction(
            period=5.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(pkg_ctrl, 'launch', 'navigation.launch.py')
                    ),
                    launch_arguments={
                        'map': map_yaml,
                        'nav_cmd_vel_topic': '/cmd_vel_safe',
                        'use_raw_sensors': 'true',
                    }.items(),
                ),
            ],
        ),
    ])
