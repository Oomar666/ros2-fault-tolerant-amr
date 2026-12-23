from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'robot_mission_manager'

setup(
    name=package_name,
    version='2.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Omar Mwafy',
    maintainer_email='omarmwafy2006@gmail.com',
    description='Lifecycle-managed autonomous patrol and charging-dock mission manager.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_manager_node = robot_mission_manager.mission_manager_node:main',
        ],
    },
)
