"""Full-stack launch for Fault-Tolerant Self-Healing AMR (resilient_amr_ws).

Brings up:
  - Gazebo Fortress simulation + ros_gz_bridge + battery_sim_node
  - fault_injector_node (/raw/* -> /sensors/* isolation)
  - ros2_control (diff_drive_controller, joint_state_broadcaster) + EKF + twist_mux
  - C++ safety_supervisor_node (velocity clamp + /e_stop_lock + lifecycle verifier)
  - health_monitor_node + diagnostic_aggregator
  - recovery_manager_node
  - Nav2 stack (map_server, AMCL, planner, controller, bt_navigator, velocity_smoother)
  - mission_manager_node (ROS 2 Lifecycle Node)
  - Optional RViz2 visualization dashboard
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_setup(context, *args, **kwargs):
    pkg_sim = get_package_share_directory('robot_simulation')
    pkg_ctrl = get_package_share_directory('robot_control')
    pkg_hm = get_package_share_directory('robot_health_monitor')
    pkg_rm = get_package_share_directory('robot_recovery_manager')
    pkg_mm = get_package_share_directory('robot_mission_manager')
    pkg_bringup = get_package_share_directory('robot_bringup')

    headless = LaunchConfiguration('headless').perform(context)
    use_rviz = LaunchConfiguration('use_rviz').perform(context).lower() == 'true'
    enable_mission = LaunchConfiguration('enable_mission').perform(context).lower() == 'true'
    default_seed = int(LaunchConfiguration('seed').perform(context))

    controllers_yaml = os.path.join(pkg_ctrl, 'config', 'diff_drive_controllers.yaml')
    map_yaml = os.path.join(pkg_bringup, 'maps', 'resilient_warehouse.yaml')
    hm_yaml = os.path.join(pkg_hm, 'config', 'health_monitor.yaml')
    agg_yaml = os.path.join(pkg_hm, 'config', 'diagnostic_aggregator.yaml')
    rm_yaml = os.path.join(pkg_rm, 'config', 'recovery_policy.yaml')
    mm_yaml = os.path.join(pkg_mm, 'config', 'mission.yaml')
    rviz_cfg = os.path.join(pkg_bringup, 'rviz', 'resilient_amr_demo.rviz')

    actions = [
        # 1. Gazebo Fortress + Robot State Publisher + Bridge + Battery Sim
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_sim, 'launch', 'simulation.launch.py')
            ),
            launch_arguments={
                'headless': headless,
                'controllers_file': controllers_yaml,
            }.items(),
        ),
        # 2. Explicit Fault Injection Proxy (/raw/* -> /sensors/*)
        Node(
            package='fault_injection',
            executable='fault_injector_node',
            name='fault_injector_node',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'default_seed': default_seed,
            }],
        ),
        # 3. Adaptive C++ EKF Sensor Fusion Gate (/sensors/{odom,imu} -> /ekf_in/{odom,imu})
        Node(
            package='robot_control',
            executable='ekf_sensor_gate_node',
            name='ekf_sensor_gate_node',
            output='screen',
            parameters=[{'use_sim_time': True}],
        ),
        # 4. ros2_control spawners + EKF + twist_mux (consuming gated /ekf_in/*)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(pkg_ctrl, 'launch', 'control.launch.py')
            ),
            launch_arguments={'use_raw_sensors': 'false'}.items(),
        ),
        # 4. Always-On C++ Safety Supervisor (clamps /cmd_vel_nav -> /cmd_vel_safe, owns /e_stop_lock)
        Node(
            package='robot_control',
            executable='safety_supervisor_node',
            name='safety_supervisor_node',
            output='screen',
            parameters=[{
                'use_sim_time': True,
                'nominal_max_linear_vel': 0.50,
                'nominal_max_angular_vel': 1.20,
                'health_watchdog_timeout_sec': 3.5,
                'supervised_lifecycle_node': 'mission_manager_node',
                'enable_lifecycle_supervision': enable_mission,
            }],
        ),
        # 5. Always-On Health Monitor + Standard ROS 2 Diagnostic Aggregator
        Node(
            package='robot_health_monitor',
            executable='health_monitor_node',
            name='health_monitor_node',
            output='screen',
            parameters=[hm_yaml],
        ),
        Node(
            package='diagnostic_aggregator',
            executable='aggregator_node',
            name='diagnostic_aggregator',
            output='screen',
            parameters=[agg_yaml],
        ),
        # 6. Always-On Recovery Policy Manager
        Node(
            package='robot_recovery_manager',
            executable='recovery_manager_node',
            name='recovery_manager_node',
            output='screen',
            parameters=[rm_yaml],
        ),
        # 7. Nav2 Localization + Navigation Stack (delayed 5s for Gazebo + EKF settle)
        TimerAction(
            period=5.0,
            actions=[
                IncludeLaunchDescription(
                    PythonLaunchDescriptionSource(
                        os.path.join(pkg_ctrl, 'launch', 'navigation.launch.py')
                    ),
                    launch_arguments={
                        'map': map_yaml,
                        'nav_cmd_vel_topic': '/cmd_vel_nav',
                        'use_raw_sensors': 'false',
                    }.items(),
                ),
            ],
        ),
    ]

    if enable_mission:
        actions.append(
            TimerAction(
                period=9.0,
                actions=[
                    Node(
                        package='robot_mission_manager',
                        executable='mission_manager_node',
                        name='mission_manager_node',
                        output='screen',
                        parameters=[mm_yaml],
                    ),
                ],
            )
        )

    if use_rviz:
        actions.append(
            Node(
                package='rviz2',
                executable='rviz2',
                name='rviz2',
                output='screen',
                arguments=['-d', rviz_cfg],
                parameters=[{'use_sim_time': True}],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_rviz', default_value='true'),
        DeclareLaunchArgument('enable_mission', default_value='true'),
        DeclareLaunchArgument('seed', default_value='42'),
        OpaqueFunction(function=_launch_setup),
    ])
