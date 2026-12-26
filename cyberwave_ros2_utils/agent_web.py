"""
agent_web - the small web server behind agent_chat: the page, its data and the text box for agent_node.

The standard library only. With a key, every call needs it, because whoever can reach the page can move the
robot. The key is a file (any file, mode 600). Without a key (key=None) the page
must listen only where the network already says who may connect (this machine or a trusted network), and then
each POST must be JSON (a web page of another site cannot send that without a permission it never gets) and
the Host name must be one of *hosts*, against DNS rebinding. A route is a function ``fn(query) -> (status, body, content_type)`` for GET and
``fn(query, body) -> (status, dict)`` for POST; *body* is bytes or str, or a dict that is sent as JSON.
"""
import hmac
import json
import os
import secrets
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

MAX_BODY = 4096
JSON = 'application/json'


def load_key(path):
    """Return the access key in *path*; make a new random one (file mode 600) when there is none."""
    path = os.path.expanduser(path)
    try:
        with open(path, encoding='utf-8') as handle:
            key = handle.read().strip()
        if key:
            return key
    except OSError:
        pass
    key = secrets.token_urlsafe(18)
    os.makedirs(os.path.dirname(path), exist_ok=True)
    descriptor = os.open(path, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600)
    with os.fdopen(descriptor, 'w', encoding='utf-8') as handle:
        handle.write(key + '\n')
    return key


class WebUi:
    """A server with an access key. Add routes with get() and post(), then start()."""

    def __init__(self, key, host='0.0.0.0', port=8765, hosts=None):
        ui = self
        self.key, self.hosts, self.gets, self.posts = key, hosts, {}, {}

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *args):   # the node log is not for page polls
                pass

            def _send(self, code, body, kind=JSON):
                if isinstance(body, dict):
                    body, kind = json.dumps(body), JSON
                data = body if isinstance(body, bytes) else body.encode('utf-8')
                self.send_response(code)
                text = kind.startswith('text/') or kind in (JSON, 'application/javascript')
                self.send_header('Content-Type', kind + ('; charset=utf-8' if text else ''))
                self.send_header('Content-Length', str(len(data)))
                self.send_header('Cache-Control', 'no-store')
                self.send_header('X-Content-Type-Options', 'nosniff')
                self.send_header('Referrer-Policy', 'no-referrer')
                self.end_headers()
                self.wfile.write(data)

            def _route(self, table, with_body):
                url = urlparse(self.path)
                query = {k: v[0] for k, v in parse_qs(url.query).items()}
                if ui.key is not None and not hmac.compare_digest(query.get('key', '').encode(), ui.key.encode()):
                    self._send(401, {'error': 'the access key is missing or wrong'})
                    return
                if ui.hosts is not None and not ui.hosts((self.headers.get('Host') or '').rsplit(':', 1)[0].strip('[]')):
                    self._send(403, {'error': 'this host name is not allowed'})
                    return
                if with_body and ui.key is None and 'application/json' not in (self.headers.get('Content-Type') or ''):
                    self._send(415, {'error': 'send JSON'})
                    return
                handler = table.get(url.path)
                if handler is None:
                    self._send(404, {'error': 'not found'})
                    return
                try:
                    if with_body:
                        length = int(self.headers.get('Content-Length') or 0)
                        if length > MAX_BODY:
                            self._send(413, {'error': 'the request is too long'})
                            return
                        try:
                            body = json.loads(self.rfile.read(length) or b'{}')
                        except ValueError:
                            self._send(400, {'error': 'the body is not JSON'})
                            return
                        self._send(*handler(query, body)[:2])
                    else:
                        self._send(*handler(query))
                except Exception as error:   # a bad route must not stop the server
                    self._send(500, {'error': f'{type(error).__name__}: {error}'})

            def do_GET(self):
                self._route(ui.gets, False)

            def do_POST(self):
                self._route(ui.posts, True)

        self.server = ThreadingHTTPServer((host, port), Handler)
        self.server.daemon_threads = True
        self.port = self.server.server_address[1]
        self._thread = threading.Thread(target=self.server.serve_forever, daemon=True)

    def get(self, path, handler):
        self.gets[path] = handler

    def post(self, path, handler):
        self.posts[path] = handler

    def start(self):
        self._thread.start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()
