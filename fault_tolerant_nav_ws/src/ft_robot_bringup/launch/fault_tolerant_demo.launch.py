import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    gazebo_pkg = get_package_share_directory('ft_robot_gazebo')

    demo_gui = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_pkg, 'launch', 'demo_gui.launch.py')
        ),
    )

    return LaunchDescription([demo_gui])
