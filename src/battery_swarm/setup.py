from glob import glob
from setuptools import find_packages, setup

package_name = 'battery_swarm'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/web', glob('battery_swarm/web/*.html')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='cloudties',
    maintainer_email='info@cloudties.in',
    description='Battery-aware multi-robot task allocation over ROS 2.',
    license='MIT',
    entry_points={
        'console_scripts': [
            'robot_node = battery_swarm.robot_node:main',
            'allocator_node = battery_swarm.allocator_node:main',
            'dashboard_node = battery_swarm.dashboard_node:main',
        ],
    },
)
