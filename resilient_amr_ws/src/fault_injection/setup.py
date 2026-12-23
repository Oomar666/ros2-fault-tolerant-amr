from setuptools import find_packages, setup

package_name = 'fault_injection'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Omar Mwafy',
    maintainer_email='omarmwafy2006@gmail.com',
    description='Controlled ROS 2 fault injection node for resilient_amr.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'fault_injector_node = fault_injection.fault_injector_node:main',
        ],
    },
)
