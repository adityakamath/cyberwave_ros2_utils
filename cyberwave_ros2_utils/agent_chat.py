#!/usr/bin/env python3
"""
agent_chat - a chat page for testing the text path: type a request, read Claude's answer.

A request goes out as the MQTT command that a Cyberwave workflow (send_mqtt) would send, on
cyberwave/twin/{uuid}/command, so it passes the same way: Cyberwave broker, cyberwave_bridge, agent_node,
Claude with the ROS 2 skill. The answer comes back the same way, as the agent_reply event of the twin.
It needs no ROS: only CYBERWAVE_API_KEY and CYBERWAVE_TWIN_UUID, and agent_node and cyberwave_bridge running.

    ros2 run cyberwave_ros2_utils agent_chat [--port 8765] [--source-type tele]

Open http://127.0.0.1:8765/ on the robot, or http://<robot-ip>:8765/ from a device on the same network.
The page has no key: use it only on a network that you trust. --key-file adds a key, --host 127.0.0.1 keeps it local.
"""
import argparse
import base64
import ipaddress
import os
import socket
import threading
import time

from cyberwave_ros2_utils.agent_web import load_key, WebUi

MAX_HISTORY = 40
OFFLINE_AFTER = 30.0   # s without an agent_status event: the robot side is not running
MAX_TEXT = 2000
MAX_PICTURE = 200_000   # bytes of one map picture
PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'

PAGE = """<!doctype html>
<meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Robot chat</title>
<style>
 body{font:16px system-ui,sans-serif;margin:0;background:#101418;color:#e8ecef;display:flex;flex-direction:column;height:100vh}
 header{padding:10px 14px;background:#1a2027;display:flex;gap:12px;align-items:center}
 #status{margin-left:auto;padding:2px 10px;border-radius:10px;background:#2d3640;font-size:13px}
 #status.offline{background:#4a4f55}#status.thinking{background:#8a6d1d}#status.failed{background:#8a2d2d}
 #log{flex:1;overflow:auto;padding:14px;display:flex;flex-direction:column;gap:8px}
 .m{max-width:80%;padding:8px 12px;border-radius:12px;white-space:pre-wrap;word-break:break-word}
 .m img{display:block;max-width:100%;border-radius:6px;background:#fff}
 .you{align-self:flex-end;background:#1f5fae}.robot{align-self:flex-start;background:#2a323b}
 form{display:flex;gap:8px;padding:10px;background:#1a2027}
 input{flex:1;font:inherit;padding:10px;border-radius:8px;border:1px solid #394450;background:#0d1114;color:inherit}
 button{font:inherit;padding:10px 16px;border-radius:8px;border:0;background:#2f7d4f;color:#fff}
 #stop{background:#b3392f}
</style>
<header><b>Robot chat</b><small>sent as the MQTT text command</small><span id="status">connecting</span></header>
<div id="log"></div>
<form id="f"><input id="t" autocomplete="off" placeholder="Tell the robot what to do" autofocus>
<button>Send</button><button type="button" id="map">Map</button><button type="button" id="stop">Stop</button></form>
<script>
const key = new URLSearchParams(location.search).get('key') || '';
const api = (path, body) => fetch(path + (key ? '?key=' + encodeURIComponent(key) : ''),
  body === undefined ? {} : {method: 'POST', headers: {'Content-Type': 'application/json'}, body: JSON.stringify(body)});
const log = document.getElementById('log'), status = document.getElementById('status');
let shown = '';
async function poll() {
  try {
    const r = await api('/chat');
    if (!r.ok) throw new Error(r.status);
    const s = await r.json();
    status.textContent = s.status; status.className = s.status;
    const sig = JSON.stringify(s.history);
    if (sig !== shown) {
      shown = sig; log.textContent = '';
      for (const m of s.history) {
        const d = document.createElement('div'); d.className = 'm ' + m.who; d.textContent = m.text; log.appendChild(d);
        if (m.image) { const i = document.createElement('img'); i.src = m.image + (key ? '&key=' + encodeURIComponent(key) : ''); d.appendChild(i); }
      }
      log.scrollTop = log.scrollHeight;
    }
  } catch (e) { status.textContent = 'no connection'; status.className = 'failed'; }
}
document.getElementById('f').onsubmit = async e => {
  e.preventDefault();
  const t = document.getElementById('t'); const text = t.value.trim(); if (!text) return;
  t.value = ''; await api('/prompt', {text}); poll();
};
document.getElementById('map').onclick = async () => { await api('/map', {}); };
document.getElementById('stop').onclick = async () => { await api('/stop', {}); poll(); };
poll(); setInterval(poll, 1000);
</script>
"""


def command(name, source_type, **data):
    """The twin command that a workflow sends: {source_type, command, data, timestamp}."""
    return {'source_type': source_type, 'command': name, 'data': data, 'timestamp': time.time()}


class Chat:
    """What the page shows, and the way to the twin: *publish(payload)* sends a command on the twin topic."""

    def __init__(self, publish, source_type='tele'):
        self.publish, self.source_type = publish, source_type
        self.history, self.status, self.heard = [], 'unknown', 0.0
        self.map_png, self.map_version = b'', 0
        self.lock = threading.Lock()

    def _add(self, who, text, **extra):
        with self.lock:
            self.history = (self.history + [{'who': who, 'text': text, 'time': time.time(), **extra}])[-MAX_HISTORY:]

    def _on_map(self, data):
        try:
            picture = base64.b64decode(str(data.get('png', '')), validate=True)
        except ValueError:
            return
        if not picture.startswith(PNG_SIGNATURE) or len(picture) > MAX_PICTURE:
            return
        with self.lock:
            self.map_png, self.map_version = picture, self.map_version + 1
            self.history = [m for m in self.history if 'image' not in m]   # only the latest map is shown
        self._add('robot', 'The map', image=f'/map.png?v={self.map_version}')

    def send(self, text):
        text = text.strip()[:MAX_TEXT]
        if not text:
            return 400, {'ok': False, 'message': 'text is missing'}
        self._add('you', text)
        self.publish(command('text', self.source_type, text=text))
        return 200, {'ok': True, 'message': 'sent'}

    def show_map(self):
        self.publish(command('map_image', self.source_type))
        return 200, {'ok': True, 'message': 'map requested'}

    def stop(self):
        self._add('you', 'stop')
        self.publish(command('stop', self.source_type))
        return 200, {'ok': True, 'message': 'stop sent'}

    def on_event(self, event):
        """Take an event of the twin: the agent's answer and state, and a text command that was refused."""
        if not isinstance(event, dict):
            return
        data = event.get('data') if isinstance(event.get('data'), dict) else {}
        kind = event.get('event_type')
        if kind == 'agent_reply':
            if str(data.get('text', '')).strip():
                self._add('robot', str(data['text']))
        elif kind == 'map_image':
            self._on_map(data)
        elif kind == 'agent_status':
            self.status, self.heard = str(data.get('state', 'unknown')), time.time()
        elif kind == 'command_result' and data.get('command') == 'text' and not data.get('success'):
            self._add('robot', f"not delivered: {data.get('message', 'unknown reason')}")

    def state(self):
        with self.lock:
            alive = time.time() - self.heard < OFFLINE_AFTER
            return {'status': self.status if alive else 'offline', 'history': list(self.history)}


def allowed_host(name, machine):
    """Whether a Host header can be this machine: an IP address, localhost, or its name (with any domain)."""
    try:
        ipaddress.ip_address(name)   # a rebinding attack needs a host name, so an address is safe
        return True
    except ValueError:
        return name == 'localhost' or (bool(machine) and (name == machine or name.startswith(machine + '.')))


def main(args=None):
    parser = argparse.ArgumentParser(description='A chat page that sends requests as the MQTT text command.')
    parser.add_argument('--port', type=int, default=8765)
    parser.add_argument('--host', default='0.0.0.0', help='address to listen on; 127.0.0.1 = this machine only')
    parser.add_argument('--key-file', default='', help='file with an access key; none = no key (only for a trusted network)')
    parser.add_argument('--source-type', default='tele', help="'tele' is obeyed by the bridge on a robot and in a simulation")
    options, _ = parser.parse_known_args(args)   # a ROS launch adds its own arguments
    uuid = os.environ.get('CYBERWAVE_TWIN_UUID', '')
    if not uuid or not os.environ.get('CYBERWAVE_API_KEY'):
        raise SystemExit('Set CYBERWAVE_API_KEY and CYBERWAVE_TWIN_UUID first.')
    host = options.host

    from cyberwave import Cyberwave  # a pip package, so not needed by the rest of the workspace
    cw = Cyberwave(source_type='sim_tele' if options.source_type == 'sim_tele' else 'tele')
    cw.mqtt.connect()
    topic = f'{cw.mqtt.topic_prefix}cyberwave/twin/{uuid}'
    chat = Chat(lambda payload: cw.mqtt.publish(f'{topic}/command', payload), options.source_type)
    cw.mqtt.subscribe(f'{topic}/event', chat.on_event)

    key = load_key(options.key_file) if options.key_file else None
    machine = socket.gethostname()
    web = WebUi(key, host, options.port, None if key else (lambda name: allowed_host(name, machine)))
    web.get('/', lambda query: (200, PAGE, 'text/html'))
    web.get('/chat', lambda query: (200, chat.state(), 'application/json'))
    web.post('/prompt', lambda query, body: chat.send(body.get('text') if isinstance(body, dict) and isinstance(body.get('text'), str) else ''))
    web.post('/stop', lambda query, body: chat.stop())
    web.post('/map', lambda query, body: chat.show_map())
    web.get('/map.png', lambda query: (200, chat.map_png, 'image/png') if chat.map_png else (404, 'no map yet', 'text/plain'))
    web.start()
    shown = '127.0.0.1' if host == '0.0.0.0' else host
    print(f'chat page: http://{shown}:{web.port}/' + (f'?key={key}' if key else '')
          + (f' (from another device: http://<robot-ip>:{web.port}/)' if host == '0.0.0.0' else ''), flush=True)
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        pass
    finally:
        web.close()
        cw.mqtt.disconnect()


if __name__ == '__main__':
    main()
