from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'robot_recovery_manager'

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
    description='Autonomous fault classification and recovery policy manager for resilient_amr.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'recovery_manager_node = robot_recovery_manager.recovery_manager_node:main',
        ],
    },
)
