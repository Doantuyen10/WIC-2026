from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'uav_iot_relay'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='doantuyen',
    maintainer_email='doantuyen@example.com',
    description='3-UAV Relay Network for 12 Ground IoT Stations using ROS 2, NS-3, and Gazebo',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'iot_network_node = uav_iot_relay.iot_network_node:main',
            'uav_fleet_controller = uav_iot_relay.uav_fleet_controller:main',
            'ns3_co_sim_bridge = uav_iot_relay.ns3_co_sim_bridge:main',
            'ppo_policy_node = uav_iot_relay.ppo_policy_node:main',
            'live_dashboard_node = uav_iot_relay.live_dashboard_node:main',
        ],
    },
)
