import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    desc_pkg = get_package_share_directory('ft_robot_description')
    gazebo_pkg = get_package_share_directory('ft_robot_gazebo')
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')

    default_world = os.path.join(gazebo_pkg, 'worlds', 'warehouse_corridor.world')
    rviz_config = os.path.join(desc_pkg, 'rviz', 'demo.rviz')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Path to Gazebo Classic world file',
    )

    sim_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg, 'launch', 'sim_headless.launch.py')
        ),
        launch_arguments={'world': LaunchConfiguration('world')}.items(),
    )

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, 'launch', 'gzclient.launch.py')
        ),
    )

    rviz2 = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config],
        parameters=[{'use_sim_time': True}],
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
        world_arg,
        sim_headless,
        gzclient,
        rviz2,
        fault_injector,
        health_watchdog,
        resilient_navigator,
    ])
