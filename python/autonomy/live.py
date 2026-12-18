"""The live run viewer, served by the robot itself: a phone, tablet or laptop on the robot's
network (the shared WiFi, or the Pi's own access point outdoors) opens

    http://<robot>:8765/            the run timeline viewer (../viewer/timeline.html)
    http://<robot>:8765/stream      the cycle log, as server-sent events (one record per event)
    GET  /runs                      the runs on the robot, newest first (JSON)
    GET  /runs/<id>.jsonl           one run's cycle log (the viewer opens it: ?file=runs/<id>.jsonl)
    GET  /notes?run=<id>            a run's notes (runinfo.py), {} if none
    POST /notes?run=<id>            merge a JSON object into them (null removes a key)
    POST /mark                      a mark ("look here") in the running log; the body, if any, its text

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

import collections
import http.server
import json
import os
import queue
import threading
import time
import urllib.parse

from . import runinfo

VIEWER_PATH = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'viewer', 'timeline.html'))
DEFAULT_PORT = 8765


class LiveHub:
    """Holds the current run's lines (header first) and fans new ones out to the viewers."""

    MAX_QUEUE = 200000   # lines per viewer (well over an hour of run at 20 Hz)

    MAX_MARKS = 20

    def __init__(self):
        self.lock = threading.Lock()
        self.run_lines = []
        self.run_id = None        # the current run's id (its log may not be on disk yet)
        self.run_header = None
        self.viewers = []
        self.marks = collections.deque(maxlen=self.MAX_MARKS)

    def publish(self, line, kind):
        """line: one record as JSON text; kind: its `k`."""
        data = line.encode() if isinstance(line, str) else line
        with self.lock:
            if kind == 'run':
                self.run_lines = [data]
                try:
                    self.run_header = json.loads(data)
                except ValueError:
                    self.run_header = {}
                self.run_id = self.run_header.get('id')
            elif self.run_lines:
                self.run_lines.append(data)
            self._send(data)
            if kind == 'end':
                self.run_lines = []
                self.run_id = self.run_header = None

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

    def add_mark(self, text=''):
        """From a viewer's thread: the controller logs it on its own (take_marks)."""
        with self.lock:
            self.marks.append(str(text or '').strip()[:200])

    def take_marks(self):
        with self.lock:
            if not self.marks:
                return []
            marks = list(self.marks)
            self.marks.clear()
            return marks

    def viewer_count(self):
        with self.lock:
            return len(self.viewers)


MAX_BODY = 16384


def make_handler(hub, viewer_path, runs_dir=None):
    class Handler(http.server.BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, *args):
            pass

        def do_GET(self):
            url = urllib.parse.urlsplit(self.path)
            path = url.path
            if path in ('/', '/index.html', '/timeline.html'):
                self._viewer()
            elif path == '/stream':
                self._stream()
            elif path == '/runs':
                self._run_list()
            elif path.startswith('/runs/') and path.endswith('.jsonl'):
                self._run_file(path[len('/runs/'):-len('.jsonl')])
            elif path == '/notes':
                run_id = self._run_param(url)
                if run_id is not None:
                    self._json(200, runinfo.read_notes(runs_dir, run_id))
            else:
                self.send_error(404)

        def do_POST(self):
            url = urllib.parse.urlsplit(self.path)
            body = self._body()
            if body is None:
                return
            if url.path == '/mark':
                hub.add_mark(body.decode('utf-8', 'replace'))
                self._json(200, {'ok': True})
            elif url.path == '/notes':
                run_id = self._run_param(url)
                if run_id is None:
                    return
                try:
                    updates = json.loads(body.decode('utf-8') or '{}')
                except ValueError:
                    self._json(400, {'problems': ['not JSON']})
                    return
                notes, problems = runinfo.write_notes(runs_dir, run_id, updates)
                self._json(400 if problems else 200, {'problems': problems} if problems else notes)
            else:
                self.send_error(404)

        def do_OPTIONS(self):          # a viewer opened from file:// asks first
            self.send_response(204)
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
            self.send_header('Access-Control-Allow-Headers', 'Content-Type')
            self.send_header('Content-Length', '0')
            self.end_headers()

        def _body(self):
            try:
                length = int(self.headers.get('Content-Length') or 0)
            except ValueError:
                length = -1
            if not 0 <= length <= MAX_BODY:
                self._json(413, {'problems': ['too long']})
                return None
            return self.rfile.read(length) if length else b''

        def _run_param(self, url):
            """The run named by ?run=, if it's one this robot has (or is running). Else answers."""
            if runs_dir is None:
                self._json(404, {'problems': ['this robot keeps no run logs']})
                return None
            run_id = (urllib.parse.parse_qs(url.query).get('run') or [''])[0]
            if not runinfo.valid_run_id(run_id):
                self._json(400, {'problems': ['not a run id']})
                return None
            if run_id != hub.run_id and not os.path.exists(os.path.join(runs_dir, run_id + '.jsonl')):
                self._json(404, {'problems': ['no run ' + run_id]})
                return None
            return run_id

        def _run_list(self):
            if runs_dir is None:
                self._json(200, [])
                return
            runs = []
            listed = runinfo.list_runs([runs_dir])
            current = hub.run_header
            if current and current.get('id') not in {r['id'] for r in listed}:
                # Running, and not on disk yet (the log's first chunk comes a few seconds in).
                listed.append({'id': current['id'], 'header': current, 'end': None,
                               'notes': runinfo.read_notes(runs_dir, current['id']), 'path': None})
            for r in reversed(listed):
                h, end = r['header'], r['end']
                runs.append({'id': r['id'], 'mission': h.get('mission'), 'start': h.get('start'),
                             'experiment': (h.get('experiment') or {}).get('id'), 'sim': bool(h.get('sim')),
                             'result': (end or {}).get('result'), 'ended': end is not None,
                             'running': r['id'] == hub.run_id, 'verdict': r['notes'].get('verdict'),
                             'bytes': os.path.getsize(r['path']) if r['path'] else 0})
            self._json(200, runs)

        def _run_file(self, run_id):
            path = os.path.join(runs_dir or '', run_id + '.jsonl')
            if runs_dir is None or not runinfo.valid_run_id(run_id) or not os.path.isfile(path):
                self.send_error(404)
                return
            size = os.path.getsize(path)
            self.send_response(200)
            self.send_header('Content-Type', 'application/x-ndjson')
            self.send_header('Content-Length', str(size))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            with open(path, 'rb') as f:
                left = size
                while left > 0:
                    chunk = f.read(min(65536, left))
                    if not chunk:
                        break
                    self.wfile.write(chunk)
                    left -= len(chunk)

        def _json(self, status, value):
            body = json.dumps(value).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            self.wfile.write(body)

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


def serve_live(hub, host='0.0.0.0', port=DEFAULT_PORT, viewer_path=VIEWER_PATH, runs_dir=None):
    """Start the live viewer's web server on background threads. Returns the server
    (server.server_address[1] is the port, if port 0 picked one). runs_dir: where the run logs
    are (<log dir>/runs), for the run list and notes; None: neither."""
    server = http.server.ThreadingHTTPServer((host, port), make_handler(hub, viewer_path, runs_dir))
    server.daemon_threads = True
    threading.Thread(target=server.serve_forever, name='live-viewer', daemon=True).start()
    return server
