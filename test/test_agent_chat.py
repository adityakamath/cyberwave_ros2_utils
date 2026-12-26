from cyberwave_ros2_utils.agent_chat import Chat, command


def chat():
    sent = []
    return Chat(sent.append, 'tele'), sent


def test_a_request_goes_out_as_the_text_command_of_a_workflow():
    payload = command('text', 'tele', text='go home')
    assert payload['command'] == 'text' and payload['data'] == {'text': 'go home'} and payload['source_type'] == 'tele'
    assert isinstance(payload['timestamp'], float)


def test_sending_publishes_the_command_and_shows_the_request():
    view, sent = chat()
    assert view.send('  map the room ')[0] == 200
    assert sent[0]['command'] == 'text' and sent[0]['data'] == {'text': 'map the room'}
    assert view.state()['history'][-1] == {'who': 'you', 'text': 'map the room', 'time': view.state()['history'][-1]['time']}


def test_an_empty_request_is_refused_and_a_long_one_is_cut():
    view, sent = chat()
    assert view.send('   ')[0] == 400 and sent == []
    view.send('x' * 5000)
    assert len(sent[0]['data']['text']) == 2000


def test_stop_publishes_the_stop_command():
    view, sent = chat()
    assert view.stop()[0] == 200
    assert sent[0]['command'] == 'stop' and sent[0]['data'] == {}


def test_events_of_the_twin_fill_the_chat():
    view, _ = chat()
    view.on_event({'event_type': 'agent_status', 'data': {'state': 'thinking'}})
    assert view.state()['status'] == 'thinking'
    view.on_event({'event_type': 'agent_reply', 'data': {'text': 'It is at the dock.'}})
    assert view.state()['history'][-1]['who'] == 'robot' and view.state()['history'][-1]['text'] == 'It is at the dock.'


def test_only_a_refused_text_command_shows_as_an_error():
    view, _ = chat()
    view.on_event({'event_type': 'command_result', 'data': {'command': 'text', 'success': True, 'message': 'sent'}})
    view.on_event({'event_type': 'command_result', 'data': {'command': 'stop', 'success': False, 'message': 'x'}})
    assert view.state()['history'] == []
    view.on_event({'event_type': 'command_result', 'data': {'command': 'text', 'success': False, 'message': 'no text in the command'}})
    assert view.state()['history'][-1]['text'] == 'not delivered: no text in the command'


def test_odd_events_are_ignored():
    view, _ = chat()
    for event in (None, 'x', [], {}, {'event_type': 'agent_reply'}, {'event_type': 'map_uploaded', 'data': {}}):
        view.on_event(event)
    assert view.state()['status'] == 'offline'   # nothing heard from the robot side


def test_only_this_machine_is_an_allowed_host_name():
    from cyberwave_ros2_utils.agent_chat import allowed_host
    for name in ('localhost', '127.0.0.1', '192.168.1.20', 'robot', 'robot.local'):
        assert allowed_host(name, 'robot'), name
    for name in ('evil.example.com', 'robot-evil', ''):
        assert not allowed_host(name, 'robot'), name


def test_claude_and_the_skill_are_found_without_fixed_paths(tmp_path):
    from cyberwave_ros2_utils.agent_node import find_claude, find_skill
    assert find_claude('~/x/claude', {}, str(tmp_path)).endswith('/x/claude')
    assert find_claude('', {'CLAUDE_BIN': '/opt/claude'}, str(tmp_path)) == '/opt/claude'
    local = tmp_path / '.local' / 'bin'
    local.mkdir(parents=True)
    (local / 'claude').write_text('#!/bin/sh\n')
    (local / 'claude').chmod(0o755)
    assert find_claude('', {}, str(tmp_path)) in (str(local / 'claude'), __import__('shutil').which('claude'))
    skill = tmp_path / '.claude' / 'skills' / 'any-name' / 'scripts'
    skill.mkdir(parents=True)
    (skill / 'ros2_cli.py').write_text('')
    assert find_skill('', 'scripts/ros2_cli.py', {}, str(tmp_path)) == str(skill.parent)
    assert find_skill('/s', 'scripts/ros2_cli.py', {}, str(tmp_path)) == '/s'
    assert find_skill('', 'scripts/ros2_cli.py', {'ROS2_SKILL_DIR': '/e'}, str(tmp_path)) == '/e'
    assert find_skill('', 'scripts/ros2_cli.py', {}, str(tmp_path / 'none')) == ''


def test_the_stop_words_can_be_changed():
    from cyberwave_ros2_utils.agent_node import is_stop
    assert is_stop('Arrêt!', ['arrêt']) and is_stop('停止。', ['停止'])
    assert is_stop('halte', ['halte', 'stopp']) and not is_stop('stop', ['halte'])


def _png():
    from cyberwave_ros2_utils.costmap_overlay import png
    import numpy as np
    return png(np.zeros((4, 4, 3), np.uint8))


def test_a_map_image_event_shows_one_picture_and_replaces_the_old_one():
    import base64
    chat = Chat(lambda payload: None)
    for _ in range(2):
        chat.on_event({'event_type': 'map_image', 'data': {'png': base64.b64encode(_png()).decode()}})
    pictures = [m for m in chat.state()['history'] if 'image' in m]
    assert len(pictures) == 1 and chat.map_png.startswith(b'\x89PNG') and chat.map_version == 2


def test_a_map_image_that_is_not_a_png_is_ignored():
    import base64
    chat = Chat(lambda payload: None)
    for bad in ('not base64!', base64.b64encode(b'<script>').decode()):
        chat.on_event({'event_type': 'map_image', 'data': {'png': bad}})
    assert chat.state()['history'] == [] and chat.map_png == b''


def test_the_map_button_sends_the_map_image_command():
    sent = []
    Chat(sent.append).show_map()
    assert sent[0]['command'] == 'map_image'


def test_the_status_goes_offline_when_the_robot_side_is_silent():
    import time
    view, _ = chat()
    view.on_event({'event_type': 'agent_status', 'data': {'state': 'idle'}})
    assert view.state()['status'] == 'idle'
    view.heard = time.time() - 60
    assert view.state()['status'] == 'offline'
