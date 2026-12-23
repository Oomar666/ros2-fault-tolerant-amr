import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    gazebo_pkg = get_package_share_directory('ft_robot_gazebo')

    sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg, 'launch', 'sim_headless.launch.py')
        ),
    )

    fault_injector = Node(
        package='ft_fault_system',
        executable='fault_injector_node',
        name='fault_injector_node',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )

    health_watchdog = Node(
        package='ft_fault_system',
        executable='health_watchdog_node',
        name='health_watchdog_node',
        output='screen',
        parameters=[{'use_sim_time': True, 'auto_activate': True}],
    )

    resilient_navigator = TimerAction(
        period=3.0,
        actions=[
            Node(
                package='ft_fault_system',
                executable='resilient_navigator_node',
                name='resilient_navigator_node',
                output='screen',
                parameters=[{'use_sim_time': True}],
            )
        ],
    )

    return LaunchDescription([
        sim_headless,
        fault_injector,
        health_watchdog,
        resilient_navigator,
    ])
