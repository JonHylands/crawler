"""The live run viewer, served by the robot itself: a phone, tablet or laptop on the robot's
network (the shared WiFi, or the Pi's own access point outdoors) opens

    http://<robot>:8765/            the run timeline viewer (../viewer/timeline.html)
    http://<robot>:8765/stream      the cycle log, as server-sent events (one record per event)

and follows the run as it happens. A viewer that connects mid-run gets the run so far first, then
every record as the controller writes it. Text log lines outside a run go to connected viewers too
(the viewer's status line shows the last one), but aren't kept.

The control loop only puts each line on a queue per viewer (LiveHub.publish), so a slow or
vanished viewer can't hold it up: one that falls too far behind is dropped, and reconnects. The
HTTP server runs on its own threads. Standard library only.

Adapted from Roz's python/roz/receiver.py (LiveHub, the /stream handler), where the viewer runs on
a desktop and a receiver relays the Pi's stream. Here the robot serves the viewer directly.

    hub = LiveHub()
    serve_live(hub, '0.0.0.0', 8765)
    Controller(..., live=hub)
"""

import http.server
import json
import os
import queue
import threading
import time

VIEWER_PATH = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'viewer', 'timeline.html'))
DEFAULT_PORT = 8765


class LiveHub:
    """Holds the current run's lines (header first) and fans new ones out to the viewers."""

    MAX_QUEUE = 200000   # lines per viewer (well over an hour of run at 20 Hz)

    def __init__(self):
        self.lock = threading.Lock()
        self.run_lines = []
        self.viewers = []

    def publish(self, line, kind):
        """line: one record as JSON text; kind: its `k`."""
        data = line.encode() if isinstance(line, str) else line
        with self.lock:
            if kind == 'run':
                self.run_lines = [data]
            elif self.run_lines:
                self.run_lines.append(data)
            self._send(data)
            if kind == 'end':
                self.run_lines = []

    def outside(self, record):
        """A record outside any run (an event while idle): sent, not kept."""
        with self.lock:
            self._send(json.dumps(record, separators=(',', ':')).encode())

    def _send(self, data):
        for q in list(self.viewers):
            try:
                q.put_nowait(data)
            except queue.Full:
                # Too far behind: end its stream (the viewer reconnects and gets the run again).
                self.viewers.remove(q)
                while True:
                    try:
                        q.get_nowait()
                    except queue.Empty:
                        break
                q.put_nowait(None)

    def subscribe(self):
        q = queue.Queue(self.MAX_QUEUE)
        with self.lock:
            # The viewer is talking to the robot itself, so its link to the robot is up.
            q.put_nowait(json.dumps({'k': 'link', 'up': True, 'at': time.strftime('%H:%M:%S')}).encode())
            lines = self.run_lines
            if len(lines) > self.MAX_QUEUE - 10:
                lines = lines[:1] + lines[-(self.MAX_QUEUE - 11):]   # always the header first
            for data in lines:
                q.put_nowait(data)
            self.viewers.append(q)
        return q

    def unsubscribe(self, q):
        with self.lock:
            if q in self.viewers:
                self.viewers.remove(q)

    def viewer_count(self):
        with self.lock:
            return len(self.viewers)


def make_handler(hub, viewer_path):
    class Handler(http.server.BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def do_GET(self):
            path = self.path.split('?')[0]
            if path in ('/', '/index.html', '/timeline.html'):
                self._viewer()
            elif path == '/stream':
                self._stream()
            else:
                self.send_error(404)

        def _viewer(self):
            try:
                with open(viewer_path, 'rb') as f:
                    body = f.read()
            except OSError:
                self.send_error(404, 'viewer not found at ' + viewer_path)
                return
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def _stream(self):
            q = hub.subscribe()
            try:
                self.send_response(200)
                self.send_header('Content-Type', 'text/event-stream')
                self.send_header('Cache-Control', 'no-store')
                self.send_header('Access-Control-Allow-Origin', '*')   # a viewer opened from file:// too
                self.end_headers()
                while True:
                    try:
                        data = q.get(timeout=15)
                    except queue.Empty:
                        self.wfile.write(b': keepalive\n\n')
                        self.wfile.flush()
                        continue
                    if data is None:
                        break                   # dropped for falling behind
                    chunk, done = [data], False
                    while len(chunk) < 500:     # send what has piled up in one write
                        try:
                            more = q.get_nowait()
                        except queue.Empty:
                            break
                        if more is None:
                            done = True
                            break
                        chunk.append(more)
                    self.wfile.write(b''.join(b'data: ' + d + b'\n\n' for d in chunk))
                    self.wfile.flush()
                    if done:
                        break
            except (OSError, ValueError):
                pass   # the viewer went away
            finally:
                hub.unsubscribe(q)

    return Handler


def serve_live(hub, host='0.0.0.0', port=DEFAULT_PORT, viewer_path=VIEWER_PATH):
    """Start the live viewer's web server on background threads. Returns the server
    (server.server_address[1] is the port, if port 0 picked one)."""
    server = http.server.ThreadingHTTPServer((host, port), make_handler(hub, viewer_path))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, name='live-viewer', daemon=True).start()
    return server
