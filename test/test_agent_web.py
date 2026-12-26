import json
import os
import stat
import urllib.error
import urllib.request

import pytest

from cyberwave_ros2_utils.agent_web import load_key, WebUi


@pytest.fixture
def ui():
    calls = []
    web = WebUi('secret', '127.0.0.1', 0)
    web.get('/hello', lambda query: (200, 'hi ' + query.get('who', ''), 'text/plain'))
    web.get('/data', lambda query: (200, {'n': 1}, 'application/json'))
    web.get('/boom', lambda query: 1 / 0)
    web.post('/prompt', lambda query, body: (calls.append(body) or (200, {'ok': True})))
    web.start()
    web.calls = calls
    yield web
    web.close()


def request(ui, path, body=None, key='secret', raw=None):
    url = f'http://127.0.0.1:{ui.port}{path}' + ('' if key is None else ('&' if '?' in path else '?') + f'key={key}')
    data = raw if raw is not None else (None if body is None else json.dumps(body).encode())
    req = urllib.request.Request(url, data=data, headers={'Content-Type': 'application/json'})
    try:
        with urllib.request.urlopen(req, timeout=5) as response:
            return response.status, response.read().decode(), response.headers
    except urllib.error.HTTPError as error:
        return error.code, error.read().decode(), error.headers


def test_every_call_needs_the_key(ui):
    for key in (None, '', 'wrong'):
        assert request(ui, '/hello', key=key)[0] == 401
        assert request(ui, '/prompt', {'text': 'go'}, key=key)[0] == 401
    assert ui.calls == []


def test_a_route_gets_its_query_and_sets_the_type(ui):
    status, body, headers = request(ui, '/hello?who=robot')
    assert (status, body) == (200, 'hi robot') and headers['Content-Type'].startswith('text/plain')
    assert json.loads(request(ui, '/data')[1]) == {'n': 1}
    assert request(ui, '/missing')[0] == 404


def test_a_failing_route_does_not_stop_the_server(ui):
    assert request(ui, '/boom')[0] == 500
    assert request(ui, '/hello')[0] == 200


def test_a_post_reaches_its_route_and_bad_bodies_are_refused(ui):
    assert request(ui, '/prompt', {'text': 'map the room'})[0] == 200
    assert ui.calls == [{'text': 'map the room'}]
    assert request(ui, '/prompt', raw=b'not json')[0] == 400
    assert request(ui, '/prompt', {'text': 'x' * 5000})[0] == 413
    assert len(ui.calls) == 1


def test_the_key_is_kept_in_a_private_file(tmp_path):
    path = tmp_path / 'sub' / 'key'
    key = load_key(str(path))
    assert len(key) >= 20 and load_key(str(path)) == key
    assert stat.S_IMODE(os.stat(path).st_mode) == 0o600


@pytest.fixture
def open_ui():
    calls = []
    web = WebUi(None, '127.0.0.1', 0, lambda name: name in ('127.0.0.1', 'localhost', 'beast'))
    web.get('/hello', lambda query: (200, 'hi', 'text/plain'))
    web.post('/prompt', lambda query, body: (calls.append(body) or (200, {'ok': True})))
    web.start()
    web.calls = calls
    yield web
    web.close()


def raw_request(ui, path, method='GET', body=None, headers=None):
    req = urllib.request.Request(f'http://127.0.0.1:{ui.port}{path}', data=body, method=method, headers=headers or {})
    try:
        with urllib.request.urlopen(req, timeout=5) as response:
            return response.status
    except urllib.error.HTTPError as error:
        return error.code


def test_without_a_key_the_host_name_must_be_this_robot(open_ui):
    assert raw_request(open_ui, '/hello') == 200
    assert raw_request(open_ui, '/hello', headers={'Host': 'beast:8765'}) == 200
    assert raw_request(open_ui, '/hello', headers={'Host': 'evil.example:8765'}) == 403


def test_without_a_key_a_post_must_be_json(open_ui):
    body = json.dumps({'text': 'go'}).encode()
    assert raw_request(open_ui, '/prompt', 'POST', body, {'Content-Type': 'text/plain'}) == 415
    assert raw_request(open_ui, '/prompt', 'POST', body) == 415
    assert open_ui.calls == []
    assert raw_request(open_ui, '/prompt', 'POST', body, {'Content-Type': 'application/json'}) == 200
    assert open_ui.calls == [{'text': 'go'}]
