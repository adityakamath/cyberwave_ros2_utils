"""Everything Cyberwave needs next to a stack with Nav2 and SLAM: the bridge and the map layers. The agent runs on its own (agent_node, a service)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context):
    sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower() in ('true', '1')
    bridge = {'use_sim_time': sim_time, 'command_aliases': ['take_photo:map_image']}
    anchor = LaunchConfiguration('anchor').perform(context).strip()
    overlay = {'use_sim_time': sim_time}
    if anchor:
        bridge['anchor'] = overlay['anchor'] = [float(value) for value in anchor.strip('[]').split(',')]
    return [
        Node(package='cyberwave_ros2_utils', executable='cyberwave_bridge', output='screen', parameters=[bridge]),
        Node(package='cyberwave_ros2_utils', executable='costmap_overlay', output='screen', parameters=[overlay]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', description='Use /clock from a simulator.'),
        DeclareLaunchArgument('anchor', default_value='',
                              description='"[x, y, yaw]" of the map origin in the environment; empty: taken from the twin once and saved.'),
        OpaqueFunction(function=launch_setup),
    ])
