#!/usr/bin/env python3
"""
costmap_overlay: show the Nav2 costmaps, the laser and the robot as live layers in a Cyberwave environment.

Cyberwave has no costmap layer and shows one map layer at a time, so everything goes into one coloured picture of the
floor, uploaded as an occupancy grid in environment coordinates: a few kilobytes, where a point cloud of the same content
is hundreds. It is linked to the environment, not to a twin, and one record is created and then updated in place.

Colours: pale blue = mapped floor, near-black = walls, magenta = lethal or inscribed (the robot's centre must not go
there), blue to orange = rising inflation cost, green = the robot with a yellow heading line, clear = not mapped yet.

Environment: CYBERWAVE_API_KEY, CYBERWAVE_TWIN_UUID.
Parameters:
    anchor   "[x, y, yaw]" of the map origin in the environment (default: the saved one; waits for it)
    format   both (default): the picture and, in the 3D view, a point cloud of the costmaps only (the bridge streams the
             laser, and the twin shows the robot);
             image: only the picture; points: the older point cloud with the SLAM map in it
    period   seconds between updates of the picture (default 2; an unchanged picture is not re-sent)
    points_period  seconds between checks of the costmap point cloud (default 10); it is uploaded only when it changed,
             and the viewer reloads the layer then
    map_period  format points only: seconds between updates of the flat SLAM picture (default 10)
    height   points and both:  z of the global layer in metres; the local layer sits 2 cm above
"""
import io
import json
import math
import os
import signal
import struct
import zlib

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from tf2_ros import Buffer, TransformException, TransformListener

from cyberwave_ros2_utils.cyberwave_bridge import create_map, replace_map, scan_points
from cyberwave_ros2_utils.cyberwave_frames import compose, yaw_of, saved_anchor

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
LAYER_NAME = 'Live costmaps + laser'
METADATA = json.dumps({'producer': 'costmap_overlay', 'map_name': LAYER_NAME,
                       'frame': 'environment', 'units': 'm', 'up_axis': '+Z'})


def costmap_points(data, width, resolution, origin, z):
    """N x 6 float32 (x, y, z, r, g, b) for the non-free cells of a costmap, origin = (x, y, yaw)."""
    cost = np.asarray(data, dtype=np.int16)
    index = np.flatnonzero(cost > 0)
    cost = cost[index].astype(np.float32)
    local_x = (index % width + 0.5) * resolution
    local_y = (index // width + 0.5) * resolution
    c, s = math.cos(origin[2]), math.sin(origin[2])
    points = np.empty((index.size, 6), dtype=np.float32)
    points[:, 0] = origin[0] + c * local_x - s * local_y
    points[:, 1] = origin[1] + s * local_x + c * local_y
    points[:, 2] = z
    points[:, 3] = 2.5 * cost
    points[:, 4] = 80.0
    points[:, 5] = 255.0 - 2.5 * cost
    points[cost >= 99, 3:] = (255.0, 0.0, 200.0)
    return points


MAP_METADATA = json.dumps({'producer': 'costmap_overlay', 'map_name': 'Live SLAM map'})
PICTURE_NAME = 'Live costmap'
PICTURE_METADATA = json.dumps({'producer': 'costmap_overlay', 'map_name': PICTURE_NAME})
MAP_SCALE = 4      # picture pixels per map cell
ROBOT_RADIUS = 0.16


def png(rgb):
    """An H x W x 3 uint8 array as PNG bytes."""
    height, width, channels = rgb.shape
    rows = b''.join(b'\x00' + row.tobytes() for row in rgb)

    def chunk(tag, data):
        return struct.pack('>I', len(data)) + tag + data + struct.pack('>I', zlib.crc32(tag + data))

    return (b'\x89PNG\r\n\x1a\n' + chunk(b'IHDR', struct.pack('>IIBBBBB', width, height, 8, 6 if channels == 4 else 2, 0, 0, 0))
            + chunk(b'IDAT', zlib.compress(rows)) + chunk(b'IEND', b''))


def map_picture(data, width, height, resolution, origin_x, origin_y, robot):
    """The SLAM grid as a north-up picture, with the robot (x, y, yaw) in red, or without it if None."""
    cells = np.asarray(data, dtype=np.int16).reshape(height, width)
    grey = np.full(cells.shape, 205, np.uint8)
    grey[cells >= 0] = 254
    grey[cells >= 65] = 0
    grey = np.repeat(np.repeat(grey[::-1], MAP_SCALE, 0), MAP_SCALE, 1)
    rgb = np.dstack([grey] * 3)
    if robot is not None:
        x, y, yaw = robot
        pixel = resolution / MAP_SCALE
        column = (x - origin_x) / pixel
        row = height * MAP_SCALE - (y - origin_y) / pixel
        rows, columns = np.mgrid[:rgb.shape[0], :rgb.shape[1]]
        radius = ROBOT_RADIUS / pixel
        rgb[(columns - column) ** 2 + (rows - row) ** 2 <= radius ** 2] = (220, 30, 30)
        for step in np.linspace(0.0, 2.0 * radius, 60):
            c = int(column + step * math.cos(yaw))
            r = int(row - step * math.sin(yaw))
            if 1 <= r < rgb.shape[0] - 1 and 1 <= c < rgb.shape[1] - 1:
                rgb[r - 1:r + 2, c - 1:c + 2] = (30, 60, 220)
    return rgb


def robot_points(pose, z, step=0.02):
    """The robot as N x 6 points: a green disc wider than its model, so it shows around it, and a heading line."""
    x, y, yaw = pose
    reach = 1.5 * ROBOT_RADIUS
    side = np.arange(-reach, reach + step, step)
    dx, dy = (a.ravel() for a in np.meshgrid(side, side))
    inside = dx ** 2 + dy ** 2 <= reach ** 2
    disc = np.column_stack([x + dx[inside], y + dy[inside]])
    ahead = np.arange(reach, 2.0 * reach, step / 2)
    line = np.column_stack([x + ahead * math.cos(yaw), y + ahead * math.sin(yaw)])
    points = np.empty((len(disc) + len(line), 6), dtype=np.float32)
    points[:, :2] = np.concatenate([disc, line])
    points[:, 2] = z
    points[:len(disc), 3:] = (0.0, 230.0, 60.0)
    points[len(disc):, 3:] = (255.0, 230.0, 0.0)
    return points


def _into(pose, x, y):
    """World points (arrays) seen from the frame at *pose* (x, y, yaw)."""
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return c * (x - pose[0]) + s * (y - pose[1]), -s * (x - pose[0]) + c * (y - pose[1])


def floor_picture(grids, robot, scale=2, paint_slam=True):
    """One RGBA picture of the floor, aligned with the environment's axes.

    *grids* is a list of ``(kind, cells, resolution, origin)``, drawn in order, with *kind* ``slam`` or ``cost`` and
    *origin* the (x, y, yaw) of the grid's corner in the environment. *robot* is its (x, y, yaw) there, or None.
    Returns ``(rgba, resolution, origin_x, origin_y)``; the first grid sets the area. With *paint_slam* False the
    SLAM grid only hides unmapped space: the picture shows the costmaps and the robot.
    """
    _, first, resolution, origin = grids[0]
    height, width = first.shape
    corners = [compose(origin, (u, v, 0.0)) for u in (0.0, width * resolution) for v in (0.0, height * resolution)]
    low_x, low_y = min(c[0] for c in corners), min(c[1] for c in corners)
    pixel = resolution / scale
    columns = int(math.ceil((max(c[0] for c in corners) - low_x) / pixel))
    rows = int(math.ceil((max(c[1] for c in corners) - low_y) / pixel))
    x, y = np.meshgrid(low_x + (np.arange(columns) + 0.5) * pixel, low_y + (np.arange(rows - 1, -1, -1) + 0.5) * pixel)
    rgba = np.zeros((rows, columns, 4), np.uint8)
    known, walls = np.zeros(x.shape, bool), np.zeros(x.shape, bool)
    for kind, cells, res, corner in grids:
        u, v = _into(corner, x, y)
        i, j = np.floor(u / res).astype(int), np.floor(v / res).astype(int)
        inside = (i >= 0) & (j >= 0) & (i < cells.shape[1]) & (j < cells.shape[0])
        value = np.full(x.shape, -1, np.int16)
        value[inside] = cells[j[inside], i[inside]]
        if kind == 'slam':
            if paint_slam:
                rgba[(value >= 0) & (value < 65)] = (205, 230, 255, 255)
            known, walls = value >= 0, value >= 65
        else:
            rising = (value > 0) & (value < 99)
            colour = np.zeros((int(rising.sum()), 4), np.uint8)
            colour[:, 0], colour[:, 1] = 2.5 * value[rising], 80
            colour[:, 2], colour[:, 3] = 255.0 - 2.5 * value[rising], 255
            rgba[rising] = colour
            rgba[value >= 99] = (255, 0, 200, 255)
    rgba[~known] = 0            # costmaps call unmapped space lethal: leave it clear
    if paint_slam:
        rgba[walls] = (15, 15, 25, 255)   # on top, or the lethal colour hides them
    if robot is not None:
        u, v = _into(robot, x, y)
        reach = 1.5 * ROBOT_RADIUS
        rgba[u ** 2 + v ** 2 <= reach ** 2] = (0, 230, 60, 255)
        rgba[(u >= 0) & (u <= 2.0 * reach) & (np.abs(v) <= pixel)] = (255, 230, 0, 255)
    return rgba, pixel, low_x, low_y


def slam_points(data, width, resolution, origin, z):
    """
    The SLAM grid as N x 6 points in environment coordinates: mapped free floor in pale blue at z, and
    walls as short near-black columns, so they stand out from the costmap colours above the floor.
    """
    cells = np.asarray(data, dtype=np.int16).reshape(-1, width)
    ox, oy, yaw = origin

    def at(mask, height, colour):
        rows, columns = np.nonzero(mask)
        u, v = (columns + 0.5) * resolution, (rows + 0.5) * resolution
        points = np.empty((len(rows), 6), np.float32)
        points[:, 0] = ox + math.cos(yaw) * u - math.sin(yaw) * v
        points[:, 1] = oy + math.sin(yaw) * u + math.cos(yaw) * v
        points[:, 2] = height
        points[:, 3:] = colour
        return points

    walls = cells >= 65
    return np.concatenate([at((cells >= 0) & ~walls, z, (205, 230, 255))]
                          + [at(walls, z + step, (15, 15, 25)) for step in (0.03, 0.06, 0.09, 0.12)])


class CostmapOverlay(Node):
    def __init__(self):
        super().__init__('costmap_overlay')
        self.declare_parameter('anchor', [math.nan] * 3, ParameterDescriptor(dynamic_typing=True))
        self.declare_parameter('format', 'both')
        self.declare_parameter('scan_topic', 'scan')
        self.declare_parameter('points_period', 10.0)
        self.declare_parameter('period', 2.0)
        self.declare_parameter('map_period', 10.0)
        self.declare_parameter('height', 0.14)
        self._anchor = tuple(float(v) for v in self.get_parameter('anchor').value)
        uuid = os.environ.get('CYBERWAVE_TWIN_UUID')
        if not uuid:
            raise SystemExit('costmap_overlay: CYBERWAVE_TWIN_UUID is not set')
        if any(math.isnan(v) for v in self._anchor):
            self._anchor = saved_anchor(uuid)   # None until the bridge or the simulator has saved it
        self._twin_uuid = uuid

        from cyberwave import Cyberwave
        self._api = Cyberwave().api
        self._environment = self._api.src_app_api_twins_get_twin(uuid).environment_uuid
        self._record = next(
            (m.uuid for m in self._api.src_app_api_maps_list_environment_maps(self._environment)
             if (m.metadata or {}).get('producer') == 'costmap_overlay' and m.map_type == 'point_cloud'), None)
        self._grids = {}
        self._map = None
        self._map_sent = None
        self._map_record = next(
            (m.uuid for m in self._api.src_app_api_maps_list_environment_maps(self._environment)
             if (m.metadata or {}).get('map_name') == 'Live SLAM map' and m.map_type == 'occupancy_grid'), None)
        self._uuid = uuid
        self._sent = None
        self._picture_sent = None
        self._picture_record = next(
            (m.uuid for m in self._api.src_app_api_maps_list_environment_maps(self._environment)
             if (m.metadata or {}).get('map_name') == PICTURE_NAME and m.map_type == 'occupancy_grid'), None)
        self._tf = Buffer()
        self._listener = TransformListener(self._tf, self)
        for name in ('global', 'local'):
            self.create_subscription(OccupancyGrid, f'{name}_costmap/costmap',
                                     lambda message, key=name: self._grids.__setitem__(key, message), LATCHED)
        self.create_subscription(OccupancyGrid, 'map', self._on_map, LATCHED)
        period = float(self.get_parameter('period').value)
        mode = self.get_parameter('format').value
        self._scan = None
        if mode in ('points', 'both'):
            scan_topic = self.get_parameter('scan_topic').value
            if scan_topic and mode == 'points':
                self.create_subscription(LaserScan, scan_topic, lambda m: setattr(self, '_scan', m),
                                         qos_profile_sensor_data)
            self.create_timer(float(self.get_parameter('points_period').value), self._send)
        if mode == 'points':
            self.create_timer(float(self.get_parameter('map_period').value), self._send_map)
        if mode in ('image', 'both'):
            self.create_timer(period, self._send_picture)

    def _anchored(self):
        """False until the anchor is known; the bridge or the simulator saves it at the first run."""
        if self._anchor is None:
            self._anchor = saved_anchor(self._twin_uuid)
        return self._anchor is not None

    def _on_map(self, message):
        self._map = message

    def _send_map(self):
        if not self._anchored():
            return
        if self._map is None:
            return
        info = self._map.info
        robot = self._robot()
        picture = map_picture(self._map.data, info.width, info.height, info.resolution,
                              info.origin.position.x, info.origin.position.y, robot)
        data = png(picture)
        if data == self._map_sent:
            return
        geometry = {'resolution': info.resolution / MAP_SCALE, 'origin_x': info.origin.position.x,
                    'origin_y': info.origin.position.y}
        file = ('live_slam_map.png', data)
        try:
            if self._map_record is None:
                self._map_record = create_map(self._api, map_type='occupancy_grid', twin_uuid=self._uuid,
                                              metadata=MAP_METADATA, file=file, **geometry).uuid
            else:
                replace_map(self._api, self._map_record, MAP_METADATA, file, geometry)
        except Exception as error:
            self.get_logger().error(f'map upload failed: {str(error).splitlines()[0]}',
                                    throttle_duration_sec=30.0)
            return
        self._map_sent = data

    def _robot(self):
        """(x, y, yaw) of the robot in the map, or None."""
        try:
            t = self._tf.lookup_transform('map', 'base_footprint', rclpy.time.Time()).transform
        except TransformException:
            return None
        r = t.rotation
        return t.translation.x, t.translation.y, yaw_of(r.w, r.x, r.y, r.z)

    def _in_map(self, grid):
        """(x, y, yaw) of *grid*'s corner in the map frame, or None without its transform."""
        pose, q = grid.info.origin, grid.info.origin.orientation
        origin = (pose.position.x, pose.position.y, yaw_of(q.w, q.x, q.y, q.z))
        if grid.header.frame_id == 'map':
            return origin
        try:
            t = self._tf.lookup_transform('map', grid.header.frame_id, rclpy.time.Time()).transform
        except TransformException:
            return None
        r = t.rotation
        return compose((t.translation.x, t.translation.y, yaw_of(r.w, r.x, r.y, r.z)), origin)

    def _send_picture(self):
        if not self._anchored():
            return
        if self._map is None:
            return
        grids = []
        for kind, grid in (('slam', self._map), ('cost', self._grids.get('global')), ('cost', self._grids.get('local'))):
            origin = None if grid is None else self._in_map(grid)
            if origin is not None:
                cells = np.asarray(grid.data, dtype=np.int16).reshape(grid.info.height, grid.info.width)
                grids.append((kind, cells, grid.info.resolution, compose(self._anchor, origin)))
        if not grids or grids[0][0] != 'slam':
            return
        robot = self._robot()
        rgba, resolution, x, y = floor_picture(grids, None if robot is None else compose(self._anchor, robot),
                                                paint_slam=False)
        data = png(rgba)
        if (data, x, y) == self._picture_sent:
            return
        geometry = {'resolution': resolution, 'origin_x': x, 'origin_y': y}
        file = ('live_costmap.png', data)
        try:
            if self._picture_record is None:
                self._picture_record = create_map(self._api, map_type='occupancy_grid', environment_uuid=self._environment,
                                                  metadata=PICTURE_METADATA, file=file, **geometry).uuid
            else:
                replace_map(self._api, self._picture_record, PICTURE_METADATA, file, geometry)
        except Exception as error:
            self.get_logger().error(f'costmap upload failed: {str(error).splitlines()[0]}', throttle_duration_sec=30.0)
            return
        self._picture_sent = (data, x, y)
        self.get_logger().info(f'"{PICTURE_NAME}" updated: {len(data)} bytes', throttle_duration_sec=30.0)

    def _points(self):
        height = float(self.get_parameter('height').value)
        parts = []
        if self._map is not None and self.get_parameter('format').value == 'points':
            info = self._map.info
            q = info.origin.orientation
            origin = (info.origin.position.x, info.origin.position.y, yaw_of(q.w, q.x, q.y, q.z))
            parts.append(slam_points(self._map.data, info.width, info.resolution,
                                     compose(self._anchor, origin), height))
        for name, z in (('global', height + 0.01), ('local', height + 0.02)):
            grid = self._grids.get(name)
            if grid is None:
                continue
            pose = grid.info.origin
            q = pose.orientation
            origin = (pose.position.x, pose.position.y, yaw_of(q.w, q.x, q.y, q.z))
            if grid.header.frame_id != 'map':
                try:
                    t = self._tf.lookup_transform('map', grid.header.frame_id, rclpy.time.Time()).transform
                except TransformException:
                    continue
                r = t.rotation
                origin = compose((t.translation.x, t.translation.y, yaw_of(r.w, r.x, r.y, r.z)), origin)
            parts.append(costmap_points(grid.data, grid.info.width, grid.info.resolution,
                                        compose(self._anchor, origin), z))
        if self.get_parameter('format').value == 'points':   # in 'both' the bridge streams the laser and the twin shows the robot
            laser = self._laser_points(height + 0.04)
            if laser is not None:
                parts.append(laser)
            robot = self._robot()
            if robot is not None:
                parts.append(robot_points(compose(self._anchor, robot), height + 0.03))
        return np.concatenate(parts) if parts else None

    def _laser_points(self, z):
        """The newest LaserScan as N x 6 (x, y, z, r, g, b) in the environment frame, dark red; None without one."""
        scan = self._scan
        if scan is None:
            return None
        try:
            t = self._tf.lookup_transform('map', scan.header.frame_id, rclpy.time.Time()).transform
        except TransformException:
            return None
        q = t.rotation
        xyz = scan_points(scan.ranges, scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max,
                          (t.translation.x, t.translation.y, yaw_of(q.w, q.x, q.y, q.z)), z, self._anchor)
        return np.hstack([xyz, np.tile(np.float32([139.0, 0.0, 0.0]), (len(xyz), 1))]) if len(xyz) else None

    def _send(self):
        if not self._anchored():
            return
        points = self._points()
        if points is None or not len(points):
            return
        rounded = np.round(points / 0.05).astype(np.int16).tobytes()   # a change of under 5 cm does not reload the layer
        if rounded == self._sent:
            return
        buffer = io.BytesIO()
        np.save(buffer, points)
        file = ('costmaps.npy', buffer.getvalue())
        try:
            if self._record is None:
                self._record = create_map(self._api, map_type='point_cloud',
                                          environment_uuid=self._environment, metadata=METADATA, file=file).uuid
            else:
                replace_map(self._api, self._record, METADATA, file, {})
        except Exception as error:
            self.get_logger().error(f'costmap upload failed: {str(error).splitlines()[0]}',
                                    throttle_duration_sec=30.0)
            return
        self._sent = rounded
        self.get_logger().info(f'"{LAYER_NAME}" updated: {len(points)} points', throttle_duration_sec=30.0)


def main(args=None):
    stop = []
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stop.append(True))
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = CostmapOverlay()
    try:
        while not stop and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.5)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
