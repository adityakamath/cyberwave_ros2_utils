#!/usr/bin/env python3
"""
cyberwave_bridge - connect this ROS 2 stack to a Cyberwave twin.

Use it instead of Cyberwave's own UGV driver, not next to it: both would publish the twin's pose.

Cyberwave -> ROS 2
    cyberwave/twin/{uuid}/command           stop, upload_map,
                                            move_forward, move_backward, turn_left, turn_right
                                            (keyboard driving, on cmd_vel_teleop),
                                            (text is answered by agent_node, which runs on its own)
    cyberwave/twin/{uuid}/navigate/command  goto, stop (Nav2 goal in the map frame)

ROS 2 -> Cyberwave
    TF map -> base_frame            twin position and rotation
    /scan                           cyberwave/twin/{uuid}/pointcloud (the laser in the 3D view, XYZRGB around the robot)
    agent/show_map                  event map_image, whenever agent_node says a request asked for the map
    agent/status                    only to send the map picture when the agent is idle (agent_node does the rest)
    /map, when the agent is idle    event map_image (small PNG, base64) if the map changed; command map_image forces it
    Nav2 result of a goto           cyberwave/twin/{uuid}/navigate/status
    /map, when it changed           the one occupancy grid of the twin (REST), overwritten each time

Environment: CYBERWAVE_API_KEY and CYBERWAVE_TWIN_UUID. Needs `pip install cyberwave`.

Parameters:
    twin_uuid         overrides CYBERWAVE_TWIN_UUID
    source_type       stamp on what is sent: 'sim' with use_sim_time, else 'edge'
    accept_sources    command source types obeyed: ['sim_tele', 'tele'] in sim, else ['tele']
    command_aliases   extra names, e.g. ['take_photo:map_image'] to use a catalog command
    anchor            [x, y, yaw] of the map origin in the environment; default: the saved one, else
                      taken from the twin's pose when the first robot pose arrives, and saved
    pose_rate         Hz (5.0)
    teleop_linear     m/s for a movement key (0.3)
    teleop_angular    rad/s for a turn key (1.0)
    upload_map        keep one occupancy grid of the twin equal to /map: made once, then overwritten (true)
    map_period        seconds between two uploads of a changed map (30)
    scan_topic        LaserScan sent to the 3D view as the twin's pointcloud topic ('scan'; '' = off)
    scan_rate         Hz of that stream (2.0)
    map_frame, base_frame
"""
import base64
import json
import math
import os
import queue
import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TwistStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
import numpy as np
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from std_srvs.srv import SetBool, Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from cyberwave_ros2_utils.cyberwave_frames import (compose, inverse, lidar_height, occupancy_to_pgm, save_anchor,
                                                  saved_anchor, yaw_of)

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
ANY = ParameterDescriptor(dynamic_typing=True)


def create_map(api, **fields):
    """
    POST /api/v1/maps. cyberwave 0.7.6 hands the float form fields of its own create_map to urllib3
    as floats, which raises TypeError, so the request is built by the SDK and the numbers made text.
    """
    empty = dict.fromkeys(('twin_uuid', 'environment_uuid', 'metadata', 'file', 'resolution', 'origin_x',
                           'origin_y', 'origin_z', 'origin_roll', 'origin_pitch', 'origin_yaw'))
    method, url, headers, body, form = api._src_app_api_maps_create_map_serialize(
        **{**empty, **fields}, _request_auth=None, _content_type=None, _headers=None, _host_index=0)
    form = [(key, str(value) if isinstance(value, float) else value) for key, value in form]
    response = api.api_client.call_api(method, url, headers, body, form)
    response.read()
    return api.api_client.response_deserialize(
        response_data=response, response_types_map={'200': 'MapDataSchema', '201': 'MapDataSchema'}).data


def replace_map(api, record, metadata, file, geometry):
    """New data for the map *record* (the same uuid); built by hand for the reason given at create_map."""
    fields = dict.fromkeys(('resolution', 'origin_x', 'origin_y', 'origin_z', 'origin_roll', 'origin_pitch',
                            'origin_yaw'))
    fields.update(geometry)
    method, url, headers, body, form = api._src_app_api_maps_finalize_stream_map_serialize(
        uuid=record, metadata=metadata, file=file, **fields,
        _request_auth=None, _content_type=None, _headers=None, _host_index=0)
    form = [(key, str(value) if isinstance(value, float) else value) for key, value in form]
    response = api.api_client.call_api(method, url, headers, body, form)
    response.read()
    if response.status >= 300:
        raise RuntimeError(f'HTTP {response.status}')


LASER_COLOUR = (139, 0, 0)   # dark red, in the 0-255 scale of XYZRGB clouds
MAP_NAME = 'SLAM map'
MOVES = {'move_forward': (1, 0), 'move_backward': (-1, 0), 'turn_left': (0, 1), 'turn_right': (0, -1)}
KEY_TIMEOUT = 0.5  # s without a repeat before a key counts as released
MAP_IMAGE_MIN_CELLS = 100    # cells of new known area before the chat gets another map picture
MAP_IMAGE_MIN_GROWTH = 0.05  # ... and at least this fraction of the area of the last picture


def map_grew(known, sent):
    """Whether a map with *known* cells is worth a new picture after one with *sent* cells (None: no picture yet)."""
    if sent is None:
        return known >= MAP_IMAGE_MIN_CELLS
    return known - sent >= max(MAP_IMAGE_MIN_CELLS, MAP_IMAGE_MIN_GROWTH * sent)


def scan_points(ranges, angle_min, step, low, high, sensor, z, anchor):
    """The valid returns of a LaserScan as an N x 3 float32 array in the environment frame.

    *sensor* is the scan frame's (x, y, yaw) in the map, *z* its height and *anchor* the map's (x, y, yaw) there.
    """
    r = np.asarray(ranges, dtype=np.float64)
    angle = angle_min + step * np.arange(len(r))
    ok = np.isfinite(r) & (r >= low) & (r <= high)
    r, angle = r[ok], angle[ok]
    c, s = math.cos(sensor[2]), math.sin(sensor[2])
    x = sensor[0] + c * r * np.cos(angle) - s * r * np.sin(angle)
    y = sensor[1] + s * r * np.cos(angle) + c * r * np.sin(angle)
    ca, sa = math.cos(anchor[2]), math.sin(anchor[2])
    return np.stack([anchor[0] + ca * x - sa * y, anchor[1] + sa * x + ca * y, np.full(len(r), z)], 1).astype(np.float32)


def key_velocity(pressed, now):
    """(linear, angular) directions in -1..1 from {command: time last received}."""
    held = [MOVES[command] for command, stamp in pressed.items() if now - stamp < KEY_TIMEOUT]
    return tuple(max(-1, min(1, sum(move[axis] for move in held))) for axis in (0, 1))


def cloud_message(points, origin, source_type, stamp):
    """The viewer's pointcloud payload: it places the cloud at *origin* and does not turn it, so the N x 3 *points*
    are relative to *origin* along the environment's axes."""
    cloud = np.hstack([points - np.asarray(origin, np.float32),
                       np.tile(np.array(LASER_COLOUR, np.float32), (len(points), 1))]).astype(np.float32)
    return {'type': 'pointcloud', 'frame': 'robot', 'robot_origin': [float(v) for v in origin],
            'data': base64.b64encode(cloud.tobytes()).decode(), 'rows': len(cloud), 'cols': 6, 'point_stride': 6,
            'source_type': source_type, 'source_subtype': source_type,
            'timestamp': stamp, 'timestamp_us': int(stamp * 1e6)}


class CyberwaveBridge(Node):
    def __init__(self):
        super().__init__('cyberwave_bridge')
        sim = self.get_parameter('use_sim_time').value
        for name, value in (('twin_uuid', os.environ.get('CYBERWAVE_TWIN_UUID', '')),
                            ('source_type', 'sim' if sim else 'edge'),
                            ('accept_sources', ['sim_tele', 'tele'] if sim else ['tele']),
                            ('pose_rate', 5.0), ('upload_map', True), ('map_period', 30.0),
                            ('scan_topic', 'scan'), ('scan_rate', 2.0),
                            ('teleop_linear', 0.3), ('teleop_angular', 1.0),
                            ('map_frame', 'map'), ('base_frame', 'base_footprint')):
            self.declare_parameter(name, value)
        self.declare_parameter('command_aliases', [''], ANY)
        self.declare_parameter('anchor', [math.nan] * 3, ANY)

        self._uuid = self.get_parameter('twin_uuid').value
        if not self._uuid or not os.environ.get('CYBERWAVE_API_KEY'):
            raise SystemExit('Set CYBERWAVE_API_KEY and CYBERWAVE_TWIN_UUID first.')
        self._aliases = dict(a.split(':', 1) for a in self.get_parameter('command_aliases').value if ':' in a)
        anchor = list(self.get_parameter('anchor').value)
        self._anchor = saved_anchor(self._uuid) if any(math.isnan(v) for v in anchor) else tuple(float(v) for v in anchor)

        from cyberwave import Cyberwave  # a pip package, so not needed by the rest of the workspace
        self._cw = Cyberwave(source_type=self.get_parameter('source_type').value)
        try:
            twin = self._cw.api.src_app_api_twins_get_twin(self._uuid)
        except Exception as error:
            raise SystemExit(f'cannot read twin {self._uuid} from Cyberwave: {str(error).splitlines()[0]}')
        self._environment = twin.environment_uuid
        self._twin_pose = (twin.position_x, twin.position_y,
                           yaw_of(twin.rotation_w, twin.rotation_x, twin.rotation_y, twin.rotation_z))
        self._z = twin.position_z   # the twin stands on the floor, so this is the floor height
        try:   # the laser is drawn at the lidar of the robot model, which may sit higher than in ROS
            self._lidar_z = lidar_height(self._cw.api.src_app_api_assets_get_asset(twin.asset_uuid).universal_schema)
        except Exception as error:
            self._lidar_z = None
            self.get_logger().warning(f'no lidar height from the robot model: {str(error).splitlines()[0]}')

        self._inbox = queue.Queue()  # MQTT callbacks run on another thread; ROS work happens in _tick
        self._map = None
        self._map_sent = None
        self._map_uploaded = None   # digest of the grid in Cyberwave
        self._map_time = 0.0
        self._map_busy = threading.Lock()
        self._record = None
        self._goto = None            # (action_id, ticket) of the running goto
        self._handle = None
        self._ticket = 0
        self._pressed = {}           # movement command -> monotonic time last received
        self._driving = False
        self._drive = self.create_publisher(TwistStamped, 'cmd_vel_teleop', 10)

        self._tf = Buffer()
        TransformListener(self._tf, self)
        self._nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._switch = self.create_client(SetBool, 'twist_switch')
        self._agent_stop = self.create_client(Trigger, 'agent/stop')
        self.create_subscription(String, 'agent/status', self._on_agent_status, LATCHED)
        self.create_subscription(Empty, 'agent/show_map', lambda _: self._send_map_image(force=True), 10)
        self.create_subscription(OccupancyGrid, 'map', self._on_map, LATCHED)
        self.create_service(Trigger, 'cyberwave/upload_map', self._on_upload_service)

        self._cw.mqtt.connect()
        prefix = self._cw.mqtt.topic_prefix
        self._topic = f'{prefix}cyberwave/twin/{self._uuid}'
        for kind in ('command', 'navigate/command'):
            self._cw.mqtt.subscribe(f'{self._topic}/{kind}',
                                    lambda data, kind=kind: self._inbox.put((kind, data)))
        self.create_timer(1.0 / self.get_parameter('pose_rate').value, self._send_pose)
        self._scan = None
        topic = self.get_parameter('scan_topic').value
        if topic:
            self.create_subscription(LaserScan, topic, lambda m: setattr(self, '_scan', m), qos_profile_sensor_data)
            self.create_timer(1.0 / self.get_parameter('scan_rate').value, self._send_scan)
        self.create_timer(0.1, self._tick)
        self.create_timer(5.0, self._sync_map)
        self.get_logger().info(f'connected to Cyberwave twin {self._uuid}')

    # ---- ROS -> Cyberwave -----------------------------------------------------
    def _publish(self, kind, payload):
        payload = {'source_type': self.get_parameter('source_type').value, 'timestamp': time.time(), **payload}
        self._cw.mqtt.publish(f'{self._topic}/{kind}', payload)

    def _event(self, event_type, data):
        self._publish('event', {'event_type': event_type, 'source': 'edge_node', 'data': data})

    def _robot_in_map(self):
        """The robot's (x, y, yaw) in the map frame, or None while TF has no answer."""
        try:
            t = self._tf.lookup_transform(self.get_parameter('map_frame').value,
                                          self.get_parameter('base_frame').value,
                                          rclpy.time.Time()).transform
        except TransformException:
            return None
        q = t.rotation
        return t.translation.x, t.translation.y, yaw_of(q.w, q.x, q.y, q.z)

    def _send_scan(self):
        """The newest LaserScan as the twin's pointcloud topic, relative to the robot so that it moves with it."""
        scan, self._scan = self._scan, None
        pose = self._robot_in_map()
        if scan is None or pose is None or self._anchor is None:
            return
        try:
            t = self._tf.lookup_transform(self.get_parameter('map_frame').value, scan.header.frame_id,
                                          rclpy.time.Time()).transform
        except TransformException:
            return
        q = t.rotation
        points = scan_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
                             (t.translation.x, t.translation.y, yaw_of(q.w, q.x, q.y, q.z)), self._z + (t.translation.z if self._lidar_z is None else self._lidar_z),
                             self._anchor)
        if len(points):
            x, y, _ = compose(self._anchor, pose)
            self._publish('pointcloud', cloud_message(points, (x, y, self._z),
                                                      self.get_parameter('source_type').value, time.time()))

    def _send_pose(self):
        pose = self._robot_in_map()
        if pose is None:
            return
        if self._anchor is None:
            self._anchor = compose(self._twin_pose, inverse(pose))
            save_anchor(self._uuid, self._anchor)
            self.get_logger().info('map origin in the environment saved: [{:.3f}, {:.3f}, {:.3f}]'.format(*self._anchor))
        x, y, yaw = compose(self._anchor, pose)
        self._cw.mqtt.update_twin_position(self._uuid, {'x': x, 'y': y, 'z': self._z})
        self._cw.mqtt.update_twin_rotation(
            self._uuid, {'w': math.cos(yaw / 2), 'x': 0.0, 'y': 0.0, 'z': math.sin(yaw / 2)})

    def _on_map(self, message):
        self._map = message
        if self._map_sent is None:   # the first map is the baseline: only growth after it sends a picture
            self._map_sent = sum(1 for v in message.data if v >= 0)

    def _digest(self):
        return hash(bytes(bytearray(v & 0xFF for v in self._map.data)))

    def _on_agent_status(self, message):
        if message.data == 'idle':
            self._send_map_image(force=False)   # the agent may just have finished a map

    def _send_map_image(self, force):
        """Event map_image: the SLAM map with the robot's position and heading as a small PNG, when the known area
        grew since the last one (or *force*)."""
        from cyberwave_ros2_utils.costmap_overlay import map_picture, png   # imported here: costmap_overlay imports this module
        if self._map is None:
            if force:
                self._event('command_result', {'command': 'map_image', 'success': False, 'message': 'no map yet'})
            return
        info = self._map.info
        known = sum(1 for v in self._map.data if v >= 0)
        if not force and not map_grew(known, self._map_sent):
            return
        self._map_sent = known
        picture = map_picture(self._map.data, info.width, info.height, info.resolution,
                              info.origin.position.x, info.origin.position.y, self._robot_in_map())
        self._event('map_image', {'png': base64.b64encode(png(picture)).decode(), 'width': info.width,
                                  'height': info.height, 'resolution': info.resolution})


    def _find_record(self):
        """The one occupancy grid of this bridge in the environment, if an earlier run made it."""
        for record in self._cw.api.src_app_api_maps_list_environment_maps(self._environment):
            if (record.metadata or {}).get('producer') == 'cyberwave_ros2_utils' and record.map_type == 'occupancy_grid':
                return record.uuid
        return None

    def _sync_map(self):
        """Upload the SLAM map when it changed, at most every map_period seconds; the upload runs in a thread."""
        if self._map is None or not self.get_parameter('upload_map').value or self._anchor is None:
            return
        if time.time() - self._map_time < self.get_parameter('map_period').value or self._map_busy.locked():
            return
        if self._digest() != self._map_uploaded:
            threading.Thread(target=self._upload_map, daemon=True).start()

    def _upload_map(self):
        """Write /map to the one occupancy grid of the twin: it is made once and then overwritten."""
        if self._map is None:
            return False, 'no map yet'
        if not self._map_busy.acquire(blocking=False):
            return False, 'an upload is running'
        try:
            digest, info = self._digest(), self._map.info
            q = info.origin.orientation
            x, y, yaw = compose(self._anchor or (0.0, 0.0, 0.0),
                                (info.origin.position.x, info.origin.position.y, yaw_of(q.w, q.x, q.y, q.z)))
            geometry = {'resolution': float(info.resolution), 'origin_x': float(x), 'origin_y': float(y),
                        'origin_yaw': float(yaw)}
            metadata = json.dumps({'producer': 'cyberwave_ros2_utils', 'map_name': MAP_NAME, 'anchor': self._anchor})
            file = ('map.pgm', occupancy_to_pgm(self._map.data, info.width, info.height))
            try:  # blocks for the upload
                if self._record is None:
                    self._record = self._find_record()
                if self._record is None:
                    self._record = create_map(self._cw.api, map_type='occupancy_grid',   # no twin: a map of the twin would take the navigation anchor
                                              environment_uuid=self._environment, metadata=metadata, file=file,
                                              **geometry).uuid
                else:
                    replace_map(self._cw.api, self._record, metadata, file, geometry)
            except Exception as error:
                self.get_logger().error(f'map upload failed: {str(error).splitlines()[0]}')
                self._map_time = time.time()
                return False, 'upload failed'
            self._map_uploaded, self._map_time = digest, time.time()
            self.get_logger().info(f'map {self._record} written ({info.width}x{info.height})')
            self._event('map_uploaded', {'map_uuid': self._record})
            return True, f'map {self._record} written'
        finally:
            self._map_busy.release()

    def _on_upload_service(self, request, response):
        response.success, response.message = self._upload_map()
        return response

    # ---- Cyberwave -> ROS -----------------------------------------------------
    def _tick(self):
        while not self._inbox.empty():
            kind, data = self._inbox.get()
            if not isinstance(data, dict) or not isinstance(data.get('command'), str):
                continue
            if data.get('source_type') not in self.get_parameter('accept_sources').value:
                continue
            try:   # the data comes from the network: a bad value must not end the node
                (self._on_navigate if kind == 'navigate/command' else self._on_command)(data)
            except (AttributeError, TypeError, ValueError) as error:
                self.get_logger().warning(f'bad {kind} ignored: {error}')
        self._teleop()

    def _on_key(self, command):
        """A movement key: take over from a goto, then drive while it repeats."""
        if not self._driving:
            self._end_goto('keyboard driving')
            if self._switch.service_is_ready():
                self._switch.call_async(SetBool.Request(data=False))
            self._driving = True
        opposite = next(k for k, v in MOVES.items() if v == (-MOVES[command][0], -MOVES[command][1]))
        self._pressed.pop(opposite, None)
        self._pressed[command] = time.monotonic()

    def _teleop(self):
        """Publish the held keys; one zero command when the last one is released."""
        if not self._driving:
            return
        linear, angular = key_velocity(self._pressed, time.monotonic())
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = 'base_link'
        message.twist.linear.x = linear * float(self.get_parameter('teleop_linear').value)
        message.twist.angular.z = angular * float(self.get_parameter('teleop_angular').value)
        self._drive.publish(message)
        self._driving = bool(linear or angular)

    def _on_command(self, data):
        command = self._aliases.get(data['command'], data['command'])
        if command in MOVES:
            self._on_key(command)
            return
        if command == 'stop':
            self._pressed.clear()
        if command == 'stop' and self._agent_stop.service_is_ready():
            self._agent_stop.call_async(Trigger.Request())   # a request that Claude still works on ends too
        if command == 'text':
            pass   # agent_node answers it, with or without a stack
        elif command == 'stop':
            self._end_goto('stopped')
        elif command == 'upload_map':
            self._upload_map()
        elif command == 'map_image':
            self._send_map_image(force=True)
        else:
            self.get_logger().info(f'ignoring command {command!r}')

    def _nav_status(self, action_id, status, message=''):
        self._publish('navigate/status', {'action_id': action_id, 'status': status, 'message': message})

    def _end_goto(self, reason):
        self._ticket += 1
        if self._handle is not None:
            self._handle.cancel_goal_async()
            self._handle = None
        if self._goto is not None:
            self._nav_status(self._goto, 'cancelled', reason)
            self._goto = None

    def _on_navigate(self, data):
        command = data['command'].lower()
        action_id = str(data.get('action_id') or 'nav')
        if command == 'stop':
            self._end_goto('stopped')
            self._nav_status(action_id, 'completed', 'stopped')
            return
        if command != 'goto':
            self._nav_status(action_id, 'failed', f'unsupported command: {command}')
            return
        frame = data.get('coordinate_frame') or {}
        position = data.get('position')
        if frame.get('kind', 'cartesian') != 'cartesian' or not isinstance(position, dict):
            self._nav_status(action_id, 'failed', 'needs a cartesian position')
            return
        if not self._nav.server_is_ready():
            self._nav_status(action_id, 'failed', 'Nav2 is not ready')
            return
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.get_parameter('map_frame').value
        goal.pose.pose.position.x = float(position.get('x', 0.0))
        goal.pose.pose.position.y = float(position.get('y', 0.0))
        rotation = data.get('rotation')
        yaw = (yaw_of(*(rotation.get(k, 0.0) for k in 'wxyz')) if isinstance(rotation, dict)
               else float(data.get('yaw') or 0.0))
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        self._end_goto('replaced by a new goal')
        if self._switch.service_is_ready():
            self._switch.call_async(SetBool.Request(data=True))
        self._goto, ticket = action_id, self._ticket
        self._nav.send_goal_async(goal).add_done_callback(lambda f: self._accepted(f, ticket))

    def _accepted(self, future, ticket):
        handle = future.result()
        if ticket != self._ticket:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            self._nav_status(self._goto, 'failed', 'Nav2 rejected the goal')
            self._goto = None
            return
        self._handle = handle
        self._nav_status(self._goto, 'running')
        handle.get_result_async().add_done_callback(lambda f: self._finished(f, ticket))

    def _finished(self, future, ticket):
        if ticket != self._ticket:
            return
        succeeded = future.result().status == GoalStatus.STATUS_SUCCEEDED
        self._nav_status(self._goto, 'completed' if succeeded else 'failed')
        self._goto, self._handle = None, None


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CyberwaveBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node:
            node._cw.mqtt.disconnect()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
