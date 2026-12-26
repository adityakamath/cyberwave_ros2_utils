import json
import os
import stat
import subprocess

from cyberwave_ros2_utils.agent_node import build_command, find_claude, is_stop, parse_reply
from cyberwave_ros2_utils.agent_node import text_of

SKILL = '/skills/ros2-skill'


def test_stop_words_never_wait_for_the_model():
    for text in ('stop', 'Stop!', ' STOP. ', 'emergency stop', 'Halt'):
        assert is_stop(text), text
    for text in ('stop at the door', 'go to the dock', 'do not stop', ''):
        assert not is_stop(text), text


def test_a_request_can_use_only_the_skill_cli_and_the_skill_files():
    command = build_command('claude', SKILL, 'where are you', 'sid', resume=False)
    assert command[:3] == ['claude', '-p', 'where are you']
    allowed = command[command.index('--allowedTools') + 1:command.index('--permission-mode')]
    assert allowed == [f'Bash(python3 {SKILL}/scripts/ros2_cli.py:*)', f'Read({SKILL}/**)', 'Skill']
    assert command[command.index('--tools') + 1] == 'Bash,Read,Skill'
    assert command[command.index('--permission-mode') + 1] == 'dontAsk'
    assert '--strict-mcp-config' in command


def test_the_first_request_starts_a_session_and_later_ones_continue_it():
    first = build_command('claude', SKILL, 'a', 'sid', resume=False)
    later = build_command('claude', SKILL, 'b', 'sid', resume=True)
    assert first[first.index('--session-id') + 1] == 'sid' and '--resume' not in first
    assert later[later.index('--resume') + 1] == 'sid' and '--session-id' not in later


def test_the_model_and_the_budget_are_passed():
    command = build_command('claude', SKILL, 'a', 's', False, model='some-model', budget=0.5)
    assert command[command.index('--model') + 1] == 'some-model'
    assert command[command.index('--max-budget-usd') + 1] == '0.5'
    assert '--model' not in build_command('claude', SKILL, 'a', 's', False)


def test_the_reply_is_read_from_the_json_result():
    assert parse_reply(json.dumps({'type': 'result', 'result': 'It is at the dock.', 'is_error': False})) == ('It is at the dock.', True)
    assert parse_reply(json.dumps({'type': 'result', 'result': 'Credit is low', 'is_error': True})) == ('Credit is low', False)
    stream = [{'type': 'system'}, {'type': 'result', 'result': 'Done.', 'is_error': False}]
    assert parse_reply(json.dumps(stream)) == ('Done.', True)
    assert parse_reply('not json')[1] is False
    assert parse_reply(json.dumps({'type': 'result', 'result': ''}))[1] is False


def test_the_configured_executable_wins(tmp_path):
    assert find_claude('/opt/claude') == '/opt/claude'


def test_a_fake_claude_runs_with_the_command(tmp_path):
    fake = tmp_path / 'claude'
    fake.write_text('#!/bin/sh\necho \'{"type":"result","result":"ok: \'"$2"\'","is_error":false}\'\n')
    fake.chmod(fake.stat().st_mode | stat.S_IXUSR)
    out = subprocess.run(build_command(str(fake), SKILL, 'hello', 'sid', False), capture_output=True, text=True, check=True)
    assert parse_reply(out.stdout) == ('ok: hello', True)


def test_a_text_command_carries_its_words_in_data():
    assert text_of({'command': 'text', 'data': {'text': '  map the room  '}}) == 'map the room'
    assert text_of({'command': 'text', 'text': 'go home'}) == 'go home'
    assert text_of({'command': 'text', 'data': {}}) == ''
    assert text_of({'command': 'text', 'data': {'text': 5}}) == ''
    assert len(text_of({'command': 'text', 'data': {'text': 'x' * 5000}})) == 2000


def test_a_twin_command_reaches_the_agent_only_from_an_accepted_source():
    from cyberwave_ros2_utils.agent_node import AgentNode
    node = AgentNode.__new__(AgentNode)
    handled, stopped, sent = [], [], []
    node.get_parameter = lambda name: type('P', (), {'value': ['tele', 'sim_tele'] if name == 'accept_sources' else 'edge'})()
    node._handle, node._stop_everything = handled.append, lambda: stopped.append(1)
    node._say, node._event = lambda text: None, lambda kind, data: sent.append((kind, data))
    node._on_command({'source_type': 'tele', 'command': 'text', 'data': {'text': ' map the room '}})
    node._on_command({'source_type': 'other', 'command': 'text', 'data': {'text': 'ignored'}})
    node._on_command({'source_type': 'sim_tele', 'command': 'stop'})
    node._on_command('not a dict')
    assert handled == ['map the room'] and stopped == [1]
    assert sent == [('command_result', {'command': 'text', 'success': True, 'message': 'sent to agent_node'})]


def test_the_map_picture_is_sent_only_when_the_known_area_grew():
    from cyberwave_ros2_utils.cyberwave_bridge import map_grew
    assert not map_grew(50, None) and map_grew(5000, None)       # a first picture needs a real map
    assert not map_grew(5020, 5000)                              # noise of a few cells
    assert not map_grew(5200, 5000)                              # under 5 %
    assert map_grew(5300, 5000)                                  # a room was added


def test_a_request_with_a_map_word_asks_for_the_map_picture():
    from cyberwave_ros2_utils.agent_node import asks_for_map
    assert asks_for_map('Show me the map', ['map']) and asks_for_map('MAP the room', ['map'])
    assert not asks_for_map('go to the roadmap', ['map']) and not asks_for_map('where are you', ['map'])
    assert asks_for_map('zeig mir die Karte', ['map', 'karte']) and not asks_for_map('anything', [])


def test_a_laser_scan_becomes_points_in_the_environment_frame():
    import math
    from cyberwave_ros2_utils.cyberwave_bridge import scan_points
    ranges = [1.0, float('inf'), 2.0, 0.0, 99.0]       # a return, no return, a return, under range_min, over range_max
    points = scan_points(ranges, 0.0, math.pi / 2, 0.05, 10.0, (1.0, 0.0, 0.0), 0.1, (0.0, 0.0, math.pi / 2))
    assert points.shape == (2, 3) and str(points.dtype) == 'float32'
    # sensor at (1, 0) in the map; the first return is 1 m ahead (map (2, 0)); the anchor turns the map a quarter turn
    assert [round(float(v), 3) for v in points[0]] == [0.0, 2.0, 0.1]
    # the third return is at angle pi, 2 m behind the sensor: map (-1, 0) -> environment (0, -1)
    assert [round(float(v), 3) for v in points[1]] == [0.0, -1.0, 0.1]


def test_the_laser_message_moves_with_the_robot():
    import base64
    import numpy as np
    from cyberwave_ros2_utils.cyberwave_bridge import cloud_message
    message = cloud_message(np.array([[3.0, 1.0, 0.17]], np.float32), (1.0, -1.0, 0.12), 'edge', 5.0)
    cloud = np.frombuffer(base64.b64decode(message['data']), np.float32).reshape(-1, message['cols'])
    assert message['frame'] == 'robot' and message['robot_origin'] == [1.0, -1.0, 0.12]
    assert [round(float(v), 3) for v in cloud[0, :3]] == [2.0, 2.0, 0.05]


def test_the_newest_vscode_extension_is_the_last_resort(tmp_path, monkeypatch):
    monkeypatch.setattr('shutil.which', lambda _: None)
    for version in ('2.1.9', '2.1.10'):
        binary = tmp_path / '.vscode-server' / 'extensions' / f'anthropic.claude-code-{version}-linux-arm64' / 'resources' / 'native-binary' / 'claude'
        binary.parent.mkdir(parents=True)
        binary.write_text('')
        binary.chmod(0o755)
    assert '2.1.10' in find_claude(environ={}, home=str(tmp_path))


def test_one_stop_that_arrives_twice_is_answered_once():
    from cyberwave_ros2_utils.agent_node import AgentNode
    node = AgentNode.__new__(AgentNode)
    stopped, said = [], []
    node._stop_everything, node._say = lambda: stopped.append(1), said.append
    node._stop_and_say()
    node._stop_and_say()
    assert stopped == [1, 1] and said == ['Stopped.']
