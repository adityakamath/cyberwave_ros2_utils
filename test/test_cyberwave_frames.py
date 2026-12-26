"""The saved anchor, and how the agent is told to start the stack."""
from cyberwave_ros2_utils.agent_node import with_stack_launch
from cyberwave_ros2_utils.cyberwave_frames import save_anchor, saved_anchor


def test_the_anchor_is_saved_for_each_twin(tmp_path):
    path = str(tmp_path / 'anchor.json')
    assert saved_anchor('a', path, {}) is None
    save_anchor('a', (1.0, -2.0, 0.5), path)
    save_anchor('b', (0.0, 0.0, 0.0), path)
    assert saved_anchor('a', path, {}) == (1.0, -2.0, 0.5)


def test_the_environment_overrides_the_file(tmp_path):
    path = str(tmp_path / 'anchor.json')
    save_anchor('a', (1.0, 2.0, 0.0), path)
    assert saved_anchor('a', path, {'CYBERWAVE_ANCHOR': '[3, 4, 1]'}) == (3.0, 4.0, 1.0)


def test_the_stack_launch_is_added_to_the_instructions():
    text = with_stack_launch('Base.', 'pkg file.launch.py sim:=true', {'CYBERWAVE_BRIDGE_ENV': '/x.env'})
    assert 'launch new pkg file.launch.py sim:=true --env-file /x.env --purpose operate' in text
    assert with_stack_launch('Base.', '') == 'Base.'


def test_the_lidar_height_comes_from_the_robot_model():
    from cyberwave_ros2_utils.cyberwave_frames import lidar_height
    schema = {'joints': [{'child_link': 'base_link', 'parent_link': 'base_footprint', 'pose': {'position': {'z': 0.1}}}],
              'sensors': [{'type': 'camera', 'parent_link': 'base_link'},
                          {'type': 'lidar_2d', 'parent_link': 'base_link', 'offset': {'position': {'z': 0.1}}}]}
    assert round(lidar_height(schema), 3) == 0.2 and lidar_height({'sensors': []}) is None
