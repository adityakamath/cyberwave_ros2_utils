import importlib.util
import pathlib

from launch import LaunchContext
from launch_ros.actions import Node

PATH = pathlib.Path(__file__).parents[1] / 'launch' / 'cyberwave.launch.py'
SPEC = importlib.util.spec_from_file_location('cyberwave_launch', PATH)
LAUNCH = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(LAUNCH)


def executables(anchor):
    context = LaunchContext()
    context.launch_configurations.update(use_sim_time='true', anchor=anchor)
    return [a.node_executable for a in LAUNCH.launch_setup(context) if isinstance(a, Node)]


def test_every_cyberwave_node_starts_with_and_without_an_anchor():
    for anchor in ('[1.0, 2.0, 0.5]', ''):
        assert executables(anchor) == ['cyberwave_bridge', 'costmap_overlay']


def test_the_service_templates_have_only_documented_placeholders():
    import pathlib
    import re
    root = pathlib.Path(__file__).parents[1]
    readme = (root / 'README.md').read_text()
    for name, expected in (('cyberwave-bridge', {'USER', 'DOMAIN', 'RMW', 'ENV_FILE', 'ROS_DISTRO', 'WORKSPACE'}),
                           ('cyberwave-agent', {'USER', 'DOMAIN', 'RMW', 'ENV_FILE', 'ROS_DISTRO', 'WORKSPACE'}),
                           ('cyberwave-chat', {'USER', 'ENV_FILE', 'ROS_DISTRO', 'WORKSPACE'})):
        text = (root / 'service' / f'{name}.service').read_text()
        assert set(re.findall(r'@([A-Z_]+)@', text)) == expected, name
        assert all(f'@{value}@' in readme for value in expected), name
