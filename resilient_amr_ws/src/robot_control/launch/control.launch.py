"""Launch ros2_control spawners, robot_localization EKF, and twist_mux."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_ctrl = get_package_share_directory('robot_control')
    ekf_cfg = os.path.join(pkg_ctrl, 'config', 'ekf.yaml')
    mux_cfg = os.path.join(pkg_ctrl, 'config', 'twist_mux.yaml')

    use_raw = LaunchConfiguration('use_raw_sensors').perform(context).lower() == 'true'
    ekf_remaps = []
    if use_raw:
        ekf_remaps = [
            ('/sensors/odom', '/raw/odom'),
            ('/sensors/imu', '/raw/imu'),
        ]

    # Wait briefly for gz_ros2_control controller_manager inside Gazebo to come up
    spawners = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
                output='screen',
            ),
            Node(
                package='controller_manager',
                executable='spawner',
                arguments=['diff_drive_controller', '--controller-manager', '/controller_manager'],
                output='screen',
            ),
        ],
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[ekf_cfg],
        remappings=ekf_remaps,
    )

    twist_mux_node = Node(
        package='twist_mux',
        executable='twist_mux',
        name='twist_mux',
        output='screen',
        parameters=[mux_cfg],
        remappings=[('cmd_vel_out', '/diff_drive_controller/cmd_vel_unstamped')],
    )

    return [spawners, ekf_node, twist_mux_node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_raw_sensors',
            default_value='false',
            description='If true, EKF consumes /raw/* directly (used only without fault_injector)',
        ),
        OpaqueFunction(function=_launch_setup),
    ])
