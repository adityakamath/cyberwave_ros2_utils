from glob import glob
from setuptools import find_packages, setup

package_name = 'cyberwave_ros2_utils'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.py')),
        ('share/' + package_name + '/service', glob('service/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Aditya Kamath (Kamath Robotics)',
    maintainer_email='adityakamath@live.com',
    description='Utilities for connecting a ROS 2 stack to a Cyberwave twin',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'cyberwave_bridge = cyberwave_ros2_utils.cyberwave_bridge:main',
            'costmap_overlay = cyberwave_ros2_utils.costmap_overlay:main',
            'agent_node = cyberwave_ros2_utils.agent_node:main',
            'agent_chat = cyberwave_ros2_utils.agent_chat:main',
            'bridge_supervisor = cyberwave_ros2_utils.bridge_supervisor:main',
        ],
    },
)
