"""
Frame and file-format helpers for the Cyberwave bridge (no ROS or Cyberwave imports).

A 2D pose is (x, y, yaw). The map frame starts wherever the robot starts; the anchor is the pose of
that map origin inside the Cyberwave environment, so that environment = anchor * map.
"""
import json
import math
import os


def compose(a, b):
    """Pose b, given in the frame of pose a, expressed in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
            math.remainder(a[2] + b[2], 2 * math.pi))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])


def yaw_of(w, x, y, z):
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def occupancy_to_pgm(data, width, height, free_below=25, occupied_from=65):
    """A trinary PGM as nav2_map_server writes it, from OccupancyGrid data (-1, 0..100)."""
    pixels = bytearray()
    for row in range(height - 1, -1, -1):  # the image's top row is the grid's highest y
        for value in data[row * width:(row + 1) * width]:
            if value >= occupied_from:
                pixels.append(0)
            elif 0 <= value < free_below:
                pixels.append(254)
            else:
                pixels.append(205)
    return f'P5\n{width} {height}\n255\n'.encode() + bytes(pixels)


def lidar_height(schema):
    """Height of the robot model's lidar above its root, from a Cyberwave universal schema; None without one."""
    joints = {joint['child_link']: joint for joint in (schema or {}).get('joints') or []}

    def z(item):
        return ((item.get('offset') or item.get('pose') or {}).get('position') or {}).get('z', 0.0)

    for sensor in (schema or {}).get('sensors') or []:
        if str(sensor.get('type', '')).startswith('lidar'):
            height, link = z(sensor), sensor.get('parent_link')
            while link in joints:
                height, link = height + z(joints[link]), joints[link]['parent_link']
            return height
    return None


ANCHOR_FILE = '~/.config/cyberwave_anchor.json'   # written once per twin, so the user copies no numbers


def saved_anchor(twin_uuid, path=ANCHOR_FILE, environ=os.environ):
    """(x, y, yaw) of the map origin: CYBERWAVE_ANCHOR or BEAST_ANCHOR, else what was saved for the twin; or None."""
    text = environ.get('CYBERWAVE_ANCHOR') or environ.get('BEAST_ANCHOR')
    if text:
        return tuple(float(v) for v in json.loads(text))
    try:
        with open(os.path.expanduser(path)) as file:
            return tuple(float(v) for v in json.load(file)[twin_uuid])
    except (OSError, ValueError, KeyError, TypeError):
        return None


def save_anchor(twin_uuid, anchor, path=ANCHOR_FILE):
    path = os.path.expanduser(path)
    try:
        with open(path) as file:
            anchors = json.load(file)
    except (OSError, ValueError):
        anchors = {}
    anchors[twin_uuid] = [round(float(v), 4) for v in anchor]
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    with open(path + '.tmp', 'w') as file:
        json.dump(anchors, file)
    os.replace(path + '.tmp', path)
