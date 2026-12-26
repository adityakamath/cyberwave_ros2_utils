import math
import xml.etree.ElementTree as ElementTree

from cyberwave_ros2_utils.cyberwave_scene import scene_xml, twin_shapes


def primitive(position, yaw, center, kind='table'):
    return {'primitive_type': kind, 'compiled': {
        'pose': {'position': dict(zip('xyz', position)),
                 'rotation': {'w': math.cos(yaw / 2), 'x': 0.0, 'y': 0.0, 'z': math.sin(yaw / 2)}},
        'visual': {'color': '#ff0000', 'boxes': [{'size': {'x': 1.0, 'y': 0.2, 'z': 0.4},
                                                  'center': dict(zip('xyz', center))}]}}}


def test_room_is_seen_from_the_anchor_and_objects_can_be_rotated():
    table = primitive((1.0, 0.0, 0.12), math.pi / 2, (0.5, 0.0, 0.2))
    floor = {'primitive_type': 'ground', 'compiled': {'bbox': {'max': {'z': 0.12}}}}
    geom = ElementTree.fromstring(scene_xml([floor, table], (0.0, -1.0, math.pi / 2))).findall('.//geom')[1]
    # Box centre in the environment is (1.0, 0.5); from a robot at (0, -1) facing +y: 1.5 ahead, 1.0 right.
    assert [float(v) for v in geom.get('pos').split()] == [1.5, -1.0, 0.2]
    w, x, y, z = (float(v) for v in geom.get('quat').split())
    assert (round(w, 3), x, y, round(z, 3)) == (1.0, 0.0, 0.0, 0.0)


def test_furniture_twins_are_part_of_the_room():
    schema = {'links': [{'name': 'base_link', 'collisions': [
        {'pose': {'position': {'x': 0.0, 'y': 0.0, 'z': 0.25}}, 'geometry': {'type': 'box', 'size': {'x': 1.0, 'y': 0.4, 'z': 0.5}}},
        {'pose': {'position': {'x': 0.5, 'y': 0.0, 'z': 0.1}}, 'geometry': {'type': 'cylinder', 'radius': 0.2, 'length': 0.3}}]}]}
    quarter = (math.cos(math.pi / 4), 0.0, 0.0, math.sin(math.pi / 4))
    shapes = list(twin_shapes(((2.0, 0.0, 0.12), quarter), (1.0, 1.0, 1.0), schema))
    floor = {'primitive_type': 'ground', 'compiled': {'bbox': {'max': {'z': 0.12}}}}
    geoms = ElementTree.fromstring(scene_xml([floor], (0.0, 0.0, 0.0), shapes)).findall('.//geom')[1:]
    assert [g.get('type') for g in geoms] == ['box', 'cylinder']
    assert geoms[0].get('size') == '0.500 0.200 0.250' and geoms[0].get('pos') == '2.000 0.000 0.250'
    assert geoms[1].get('size') == '0.200 0.150' and geoms[1].get('pos') == '2.000 0.500 0.100'
