import json
import mimetypes
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlsplit

from control_app.storage import AppError


class ControlServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, controller):
        self.controller = controller
        self.assets = Path(__file__).resolve().parent / 'static'
        super().__init__(address, Handler)


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, format, *args):
        return

    def _host(self):
        port = self.server.server_address[1]
        allowed = {'127.0.0.1:%d' % port, 'localhost:%d' % port}
        if self.headers.get('Host') not in allowed:
            raise AppError('Invalid host.', 403)
        origin = self.headers.get('Origin')
        if origin and origin not in {'http://' + host for host in allowed}:
            raise AppError('Invalid origin.', 403)
        if self.headers.get('Sec-Fetch-Site') == 'cross-site':
            raise AppError('Cross-site control requests are blocked.', 403)

    def _send(self, status, body, content_type='application/json; charset=utf-8'):
        if not isinstance(body, bytes):
            body = json.dumps(body, ensure_ascii=True, allow_nan=False).encode('utf-8')
        self.send_response(status)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('X-Content-Type-Options', 'nosniff')
        self.send_header('Referrer-Policy', 'same-origin')
        self.send_header('Content-Security-Policy', "default-src 'self'; script-src 'self'; style-src 'self'; connect-src 'self'; frame-ancestors 'none'; base-uri 'none'")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def _body(self):
        try:
            length = int(self.headers.get('Content-Length', '0'))
        except ValueError as error:
            raise AppError('Invalid request length.') from error
        if not 0 < length <= 1048576:
            raise AppError('Invalid request size.', 413)
        def invalid_constant(value):
            raise ValueError(value)
        try:
            data = json.loads(self.rfile.read(length), parse_constant=invalid_constant)
        except (ValueError, UnicodeError) as error:
            raise AppError('Invalid JSON request.') from error
        if not isinstance(data, dict):
            raise AppError('Invalid request.')
        return data

    def do_GET(self):
        try:
            self._host()
            path = unquote(urlsplit(self.path).path)
            controller = self.server.controller
            if path == '/api/state':
                result = controller.state()
            elif path == '/api/library':
                result = controller.storage.library()
            elif path.startswith('/api/positions/'):
                result = controller.storage.read('positions', path.removeprefix('/api/positions/'))
            elif path.startswith('/api/flows/'):
                result = controller.storage.read('flows', path.removeprefix('/api/flows/'))
            elif path in ('/', '/control', '/sequences', '/data'):
                self._send(200, (self.server.assets / 'index.html').read_bytes(), 'text/html; charset=utf-8')
                return
            elif path in ('/static/app.css', '/static/app.js'):
                asset = self.server.assets / path.rsplit('/', 1)[-1]
                self._send(200, asset.read_bytes(), (mimetypes.guess_type(asset.name)[0] or 'application/octet-stream') + '; charset=utf-8')
                return
            elif path == '/favicon.ico':
                self._send(204, b'')
                return
            else:
                raise AppError('Not found.', 404)
            self._send(200, result)
        except AppError as error:
            self._send(error.status, {'error': str(error)})
        except (OSError, ValueError):
            self._send(500, {'error': 'Cannot read application data.'})

    def do_POST(self):
        try:
            self._host()
            data = self._body()
            path = urlsplit(self.path).path
            controller = self.server.controller
            client = data.get('client')
            if path == '/api/session':
                result = {'token': controller.register(client)}
            else:
                token = data.get('token') if path == '/api/disconnect' else self.headers.get('X-Control-Token')
                controller.authenticate(client, token)
                if path == '/api/heartbeat':
                    controller.heartbeat(client)
                    result = {'accepted': True}
                elif path == '/api/disconnect':
                    controller.disconnect(client)
                    result = {'accepted': True}
                elif path == '/api/motion':
                    result = controller.command(client, data)
                elif path == '/api/frame':
                    result = controller.set_frame(client, data.get('frame'))
                elif path in ('/api/library/rename', '/api/library/delete'):
                    result = controller.manage_library(client, path.rsplit('/', 1)[-1], data)
                elif path == '/api/positions':
                    if not isinstance(data.get('overwrite', False), bool):
                        raise AppError('Invalid overwrite choice.')
                    result = controller.capture(data.get('name'), data.get('overwrite', False))
                elif path == '/api/flows':
                    if not isinstance(data.get('overwrite', False), bool):
                        raise AppError('Invalid overwrite choice.')
                    with controller.storage.lock:
                        normalized = controller.storage.resolve(data.get('steps'))
                        result = controller.storage.save('flows', data.get('name'), {'steps': [{key: value for key, value in block.items() if key != 'target'} for block in normalized]}, data.get('overwrite', False))
                else:
                    raise AppError('Not found.', 404)
            self._send(200, result)
        except AppError as error:
            self._send(error.status, {'error': str(error), **getattr(error, 'details', {})})
        except (OSError, ValueError, KeyError, TypeError):
            self._send(500, {'error': 'Cannot complete the request.'})
