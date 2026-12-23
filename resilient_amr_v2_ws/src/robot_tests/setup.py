from setuptools import find_packages, setup

package_name = 'robot_tests'

setup(
    name=package_name,
    version='2.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Omar Mwafy',
    maintainer_email='omarmwafy2006@gmail.com',
    description='Automated reliability benchmark and unit test suite for resilient_amr v2.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'reliability_benchmark = robot_tests.reliability_benchmark:main',
            'physical_slip_test = robot_tests.physical_slip_test:main',
            'generate_plots = robot_tests.generate_plots:main',
        ],
    },
)
