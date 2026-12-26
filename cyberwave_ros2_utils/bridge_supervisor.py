#!/usr/bin/env python3
"""Run the Cyberwave bridge while a robot stack is up, for a simulation or for the real robot.

The settings file is sourced at each start, so a change applies to the next stack. Environment:
    CYBERWAVE_BRIDGE_ENV    settings file with CYBERWAVE_API_KEY and CYBERWAVE_TWIN_UUID (~/.config/cyberwave.env)
    CYBERWAVE_STACK_TOPIC   a topic that only a running robot stack publishes (/odometry/filtered)
The settings file can also set CYBERWAVE_ANCHOR="[x, y, yaw]", the map origin in the environment (see the README).
"""
import os
import signal
import subprocess
import time

import rclpy

CONFIG = os.path.expanduser(os.environ.get('CYBERWAVE_BRIDGE_ENV', '~/.config/cyberwave.env'))
STACK_TOPIC = os.environ.get('CYBERWAVE_STACK_TOPIC', '/odometry/filtered')
BRIDGE = ('set -a; source "$1"; set +a; exec ros2 launch cyberwave_ros2_utils cyberwave.launch.py '
          'use_sim_time:="$2" ${CYBERWAVE_ANCHOR:+anchor:="$CYBERWAVE_ANCHOR"}')


def stack(node):
    """None with no stack, else (simulated, publisher ids); a restarted stack gets new ids."""
    stack_publishers = node.get_publishers_info_by_topic(STACK_TOPIC)
    if not stack_publishers:
        return None
    clock = node.get_publishers_info_by_topic('/clock')
    return bool(clock), tuple(sorted(bytes(p.endpoint_gid) for p in stack_publishers))


def stop(bridge):
    if bridge and bridge.poll() is None:
        bridge.send_signal(signal.SIGINT)   # 'ros2 launch' passes it on; a group signal arrives twice
        try:
            bridge.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(bridge.pid, signal.SIGKILL)


def main(args=None):
    rclpy.init(args=args)
    node = rclpy.create_node('cyberwave_bridge_supervisor')
    node.get_logger().info(f'settings file {CONFIG}, stack topic {STACK_TOPIC}')
    bridge, running, previous = None, None, None
    try:
        while rclpy.ok():
            end = time.monotonic() + 3.0
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=0.5)
            seen = stack(node)
            settled, previous = seen == previous, seen
            if bridge and bridge.poll() is not None:
                node.get_logger().warning(f'the bridge stopped (exit {bridge.returncode})')
                bridge, running = None, None
            if not settled or seen == running:
                continue
            if bridge:
                node.get_logger().info('stack stopped or changed: stopping the bridge')
                stop(bridge)
                bridge, running = None, None
            elif seen and 'cyberwave_bridge' not in node.get_node_names() and os.path.isfile(CONFIG):
                node.get_logger().info(f"starting the bridge for the {'simulation' if seen[0] else 'real robot'}")
                bridge = subprocess.Popen(['bash', '-c', BRIDGE, 'bridge', CONFIG, str(seen[0]).lower()],
                                          start_new_session=True)
                running = seen
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        stop(bridge)


if __name__ == '__main__':
    main()
