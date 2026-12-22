"""The live run viewer, served by the robot itself: a phone, tablet or laptop on the robot's
network (the shared WiFi, or the Pi's own access point outdoors) opens

    http://<robot>:8765/            the run timeline viewer (../viewer/timeline.html)
    http://<robot>:8765/stream      the cycle log, as server-sent events (one record per event)
    GET  /runs                      the runs on the robot, newest first (JSON)
    GET  /runs/<id>.jsonl           one run's cycle log (the viewer opens it: ?file=runs/<id>.jsonl)
    GET  /notes?run=<id>            a run's notes (runinfo.py), {} if none
    POST /notes?run=<id>            merge a JSON object into them (null removes a key)
    GET  /clips?run=<id>            the camera clips that show a run (recording.clips_of)
    GET  /videos/<file>             one of them (with byte ranges, so the viewer can seek)
    GET  /depth?clip=<base>&ms=<n>  the depth picture nearest that time on the log's clock: 16-bit mm,
                                    its size and time in X-Depth-Width, -Height and -Ms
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

To look at runs copied off the robot, with their clips: python3 -m autonomy.live LOG_DIR
"""

import collections
import http.server
import json
import os
import queue
import re
import threading
import time
import urllib.parse

from . import recording, runinfo
from .urc_web import quiet_errors as _quiet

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
    videos_dir = os.path.join(os.path.dirname(os.path.abspath(runs_dir)), 'videos') if runs_dir else None
    depths = {}                        # path: (its size when read, DepthReader); the newest only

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
            elif path == '/clips':
                run_id = self._run_param(url)
                if run_id is not None:
                    run = runinfo.read_run(os.path.join(runs_dir, run_id + '.jsonl'))
                    self._json(200, recording.clips_of(videos_dir, run['header'], run['end']) if run else [])
            elif path.startswith('/videos/'):
                self._video(path[len('/videos/'):])
            elif path == '/depth':
                self._depth(urllib.parse.parse_qs(url.query))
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

        def _video(self, name):
            """A video, or the part of it a Range header asks for."""
            path = os.path.join(videos_dir or '', name)
            if (videos_dir is None or os.path.basename(name) != name or not name.endswith(recording.VIDEO_EXTENSIONS)
                    or not os.path.isfile(path)):
                self.send_error(404)
                return
            size = os.path.getsize(path)
            first, last, status = 0, size - 1, 200
            wanted = re.match(r'bytes=(\d*)-(\d*)$', self.headers.get('Range') or '')
            if wanted and (wanted.group(1) or wanted.group(2)):
                status = 206
                if wanted.group(1):
                    first = int(wanted.group(1))
                    last = min(size - 1, int(wanted.group(2))) if wanted.group(2) else size - 1
                else:
                    first = max(0, size - int(wanted.group(2)))
                if first > last:
                    self.send_response(416)
                    self.send_header('Content-Range', 'bytes */{}'.format(size))
                    self.send_header('Content-Length', '0')
                    self.end_headers()
                    return
            self.send_response(status)
            self.send_header('Content-Type', 'video/mp4' if name.endswith('.mp4') else 'video/webm')
            self.send_header('Accept-Ranges', 'bytes')
            self.send_header('Content-Length', str(last - first + 1))
            if status == 206:
                self.send_header('Content-Range', 'bytes {}-{}/{}'.format(first, last, size))
            self.send_header('Access-Control-Allow-Origin', '*')
            self.end_headers()
            try:
                with open(path, 'rb') as f:
                    f.seek(first)
                    left = last - first + 1
                    while left > 0:
                        chunk = f.read(min(262144, left))
                        if not chunk:
                            break
                        self.wfile.write(chunk)
                        left -= len(chunk)
            except OSError:
                self.close_connection = True         # the viewer moved on (seeking does that)

        def _depth(self, query):
            name = (query.get('clip') or [''])[0] + '.depth'
            path = os.path.join(videos_dir or '', name)
            try:
                ms = float((query.get('ms') or ['0'])[0])
                if videos_dir is None or os.path.basename(name) != name:
                    raise OSError(name)
                size = os.path.getsize(path)
                known = depths.get(path)
                if known is None or known[0] != size:
                    known = (size, recording.DepthReader(path))
                    depths.clear()
                    depths[path] = known
                found = known[1].at(ms)
            except (OSError, ValueError):
                found = None
            if found is None:
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header('Content-Type', 'application/octet-stream')
            self.send_header('Content-Length', str(len(found[1])))
            self.send_header('X-Depth-Width', str(known[1].header['width']))
            self.send_header('X-Depth-Height', str(known[1].header['height']))
            self.send_header('X-Depth-Ms', str(found[0]))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Access-Control-Expose-Headers', 'X-Depth-Width, X-Depth-Height, X-Depth-Ms')
            self.end_headers()
            self.wfile.write(found[1])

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


def quiet_errors(request, client_address):
    _quiet(None, request, client_address)


def serve_live(hub, host='0.0.0.0', port=DEFAULT_PORT, viewer_path=VIEWER_PATH, runs_dir=None):
    """Start the live viewer's web server on background threads. Returns the server
    (server.server_address[1] is the port, if port 0 picked one). runs_dir: where the run logs
    are (<log dir>/runs), for the run list and notes; None: neither."""
    server = http.server.ThreadingHTTPServer((host, port), make_handler(hub, viewer_path, runs_dir))
    server.daemon_threads = True
    server.handle_error = quiet_errors            # a browser drops connections all the time (seeking a video)
    threading.Thread(target=server.serve_forever, name='live-viewer', daemon=True).start()
    return server


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(prog='python3 -m autonomy.live', description='Serve the run viewer for a log folder.')
    parser.add_argument('log_dir', nargs='?', default='logs')
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=DEFAULT_PORT)
    args = parser.parse_args(argv)
    server = serve_live(LiveHub(), args.host, args.port, runs_dir=os.path.join(args.log_dir, 'runs'))
    print('http://localhost:{}/'.format(server.server_address[1]))
    try:
        threading.Event().wait()
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
