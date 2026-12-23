"""Launch Gazebo Fortress world, robot spawn, ros_gz_bridge, and battery simulator."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    SetEnvironmentVariable,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_sim = get_package_share_directory('robot_simulation')
    pkg_desc = get_package_share_directory('robot_description')
    pkg_ros_gz = get_package_share_directory('ros_gz_sim')

    headless = LaunchConfiguration('headless').perform(context).lower() == 'true'
    world_file = LaunchConfiguration('world').perform(context)
    controllers_file = LaunchConfiguration('controllers_file').perform(context)
    spawn_x = LaunchConfiguration('spawn_x').perform(context)
    spawn_y = LaunchConfiguration('spawn_y').perform(context)
    spawn_yaw = LaunchConfiguration('spawn_yaw').perform(context)

    gz_args = f'-r -s {world_file}' if headless else f'-r {world_file}'
    bridge_cfg = os.path.join(pkg_sim, 'config', 'gz_bridge.yaml')

    return [
        # Ensure reliable Gazebo Fortress Ogre gpu_lidar depth rendering on WSL2 DXG
        SetEnvironmentVariable('LIBGL_ALWAYS_SOFTWARE', '1'),
        # 1. Robot State Publisher
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_desc, 'launch', 'description.launch.py')
            ),
            launch_arguments={
                'use_sim_time': 'true',
                'controllers_file': controllers_file,
            }.items(),
        ),
        # 2. Gazebo Fortress Simulator
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ros_gz, 'launch', 'gz_sim.launch.py')
            ),
            launch_arguments={'gz_args': gz_args}.items(),
        ),
        # 3. Spawn resilient_amr from /robot_description
        Node(
            package='ros_gz_sim',
            executable='create',
            name='spawn_resilient_amr',
            output='screen',
            arguments=[
                '-name', 'resilient_amr',
                '-topic', 'robot_description',
                '-x', spawn_x,
                '-y', spawn_y,
                '-z', '0.02',
                '-Y', spawn_yaw,
            ],
        ),
        # 4. Gazebo <-> ROS 2 Topic Bridge (/clock, /raw/scan, /raw/imu, /ground_truth/odom)
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            output='screen',
            parameters=[{
                'config_file': bridge_cfg,
                'use_sim_time': True,
            }],
        ),
        # 5. Battery discharge & charging simulator
        Node(
            package='robot_simulation',
            executable='battery_sim_node.py',
            name='battery_sim_node',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
    ]


def generate_launch_description():
    pkg_sim = get_package_share_directory('robot_simulation')
    default_world = os.path.join(pkg_sim, 'worlds', 'resilient_warehouse.sdf')

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('controllers_file', default_value=''),
        DeclareLaunchArgument('spawn_x', default_value='-3.2'),
        DeclareLaunchArgument('spawn_y', default_value='-3.2'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        OpaqueFunction(function=_launch_setup),
    ])
