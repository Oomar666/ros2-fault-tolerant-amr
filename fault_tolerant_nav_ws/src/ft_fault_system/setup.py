from setuptools import find_packages, setup

package_name = 'ft_fault_system'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Robotics Engineer',
    maintainer_email='robotics@example.com',
    description='Fault injection, lifecycle health watchdog, resilient navigator, and benchmark suite.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fault_injector_node = ft_fault_system.fault_injector_node:main',
            'health_watchdog_node = ft_fault_system.health_watchdog_node:main',
            'resilient_navigator_node = ft_fault_system.resilient_navigator_node:main',
            'benchmark_runner = ft_fault_system.benchmark_runner:main',
        ],
    },
)
