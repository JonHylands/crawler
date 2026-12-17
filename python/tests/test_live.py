"""The live run viewer (autonomy/live.py): the robot serves the viewer and streams its cycle log."""

import http.client
import json
import threading

from autonomy.controller import Controller
from autonomy.live import LiveHub, serve_live
from crawler import sim as simulation
from crawler.catalog import make_catalog


class StreamReader:
    """A viewer on /stream: collects the records it's sent."""

    def __init__(self, port):
        self.records = []
        self.conn = http.client.HTTPConnection('127.0.0.1', port, timeout=10)
        self.conn.request('GET', '/stream')
        self.sock = self.conn.sock
        self.response = self.conn.getresponse()
        assert self.response.status == 200
        assert self.response.getheader('Content-Type') == 'text/event-stream'
        self.thread = threading.Thread(target=self.read, daemon=True)
        self.thread.start()

    def read(self):
        try:
            for line in self.response:
                if line.startswith(b'data: '):
                    self.records.append(json.loads(line[6:]))
        except (OSError, ValueError):
            pass

    def kinds(self):
        return [r['k'] for r in self.records]

    def close(self):
        import socket
        self.sock.shutdown(socket.SHUT_RDWR)     # the viewer's tab closed
        self.conn.close()


def wait_for(condition, seconds=5.0):
    import time
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.02)
    return False


def test_viewers_follow_the_run():
    hub = LiveHub()
    server = serve_live(hub, '127.0.0.1', 0)
    port = server.server_address[1]
    try:
        conn = http.client.HTTPConnection('127.0.0.1', port, timeout=5)
        conn.request('GET', '/')
        page = conn.getresponse()
        assert page.status == 200 and b'run timeline' in page.read()
        early = StreamReader(port)
        assert wait_for(lambda: early.kinds()[:1] == ['link'])
        controllers = []

        def make(platform, clock):
            controllers.append(Controller(platform, make_catalog(), clock=clock, live=hub))
            return controllers[0]

        late = []

        def on_tick(sim, controller):
            if not late and sim.clock() > 20:
                late.append(StreamReader(port))     # joins mid-run

        simulation.run_sim(make, world='yard', mission='Yard loop', seconds=30, on_tick=on_tick,
                           urc_options={'cat': 'Courses'})
        controllers[0].end_mission('test over')
        for viewer in (early, late[0]):
            assert wait_for(lambda: viewer.kinds()[-1:] == ['end']), viewer.kinds()[-5:]
            kinds = viewer.kinds()
            start = kinds.index('run')                            # the header before anything of the run;
            assert kinds[0] == 'link' and set(kinds[1:start]) <= {'ev'}   # before it, only lines outside a run
            assert 'c' not in kinds[:start]
            header = viewer.records[start]
            assert header['robot'] == 'CRAWLER' and header['ranges'] and header['range_lanes']
            cycles = [r for r in viewer.records if r['k'] == 'c']
            assert [c['n'] for c in cycles] == list(range(len(cycles)))   # every cycle, in order
            assert any(r['k'] == 'ev' and r['msg'].startswith('Mission Yard loop started') for r in viewer.records)
        assert late[0].kinds()[1] == 'run'                         # joining mid-run: the run so far, from its header
        assert len([r for r in late[0].records if r['k'] == 'c']) == len([r for r in early.records if r['k'] == 'c'])
        # outside a run, the text log's lines still reach the viewers (not kept for later ones)
        from autonomy.log import log
        log('Standing by', 'Crawler')
        assert wait_for(lambda: early.records[-1].get('msg') == 'Standing by')
        early.close()
        late[0].close()

        def gone():      # a closed viewer is noticed at the next write to it (a keepalive, at worst)
            log('Anyone there?', 'Crawler')
            return hub.viewer_count() == 0
        assert wait_for(gone)
    finally:
        server.shutdown()
        for c in controllers:
            from autonomy import log as text_log
            text_log.remove_listener(c.log_event)


def test_a_slow_viewer_is_dropped_not_waited_for():
    hub = LiveHub()
    hub.MAX_QUEUE = 20
    q = hub.subscribe()
    hub.publish('{"k":"run"}', 'run')
    for i in range(50):
        hub.publish('{"k":"c","n":%d}' % i, 'c')      # never blocks
    assert hub.viewer_count() == 0
    assert q.get_nowait() is None                     # its stream ends; the viewer reconnects
