import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    desc_pkg = get_package_share_directory('ft_robot_description')
    gazebo_pkg = get_package_share_directory('ft_robot_gazebo')
    gazebo_ros_pkg = get_package_share_directory('gazebo_ros')

    default_world = os.path.join(gazebo_pkg, 'worlds', 'warehouse_corridor.world')
    xacro_file = os.path.join(desc_pkg, 'urdf', 'ft_robot.urdf.xacro')

    world_arg = DeclareLaunchArgument(
        'world',
        default_value=default_world,
        description='Path to Gazebo Classic world file',
    )
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation clock',
    )

    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_pkg, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'verbose': 'false',
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'robot_description': robot_description,
        }],
    )

    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_ft_robot',
        output='screen',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'ft_robot',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.05',
        ],
    )

    return LaunchDescription([
        world_arg,
        use_sim_time_arg,
        gzserver,
        robot_state_publisher,
        spawn_entity,
    ])
