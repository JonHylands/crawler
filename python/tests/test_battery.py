"""The electronics battery: watched with no mission too (left on the bench, it ran flat on 2026-12-28)."""
import threading

from autonomy import log as text_log
from autonomy.battery import CRITICAL, LOW, BatteryWatch, IdleWatch
from autonomy.controller import Controller
from autonomy.notify import Notifier
from crawler import control_table as ct
from crawler import sim as simulation
from crawler.catalog import make_catalog
from test_missions import run


class Phone:
    def __init__(self):
        self.told = []

    def send(self, title, message, urgent=False):
        self.told.append((title, message, urgent))


def watch(readings, dt=1.0):
    """[(volts, seconds)] -> [(t, what it said)]"""
    battery, t, said = BatteryWatch(7.0, 6.6), 0.0, []
    for volts, seconds in readings:
        end = t + seconds
        while t < end:
            state = battery.update(t, volts)
            if state:
                said.append((t, state))
            t += dt
    return said


def test_a_dip_or_no_reading_says_nothing():
    assert watch([(7.4, 20), (6.0, 5), (7.4, 20), (0, 100), (None, 100), (7.0, 100)]) == []


def test_low_warns_then_reminds():
    assert watch([(7.4, 100), (6.9, 1300)]) == [(110, LOW), (710, LOW), (1310, LOW)]


def test_hovering_at_the_limit_doesnt_nag_but_a_charge_starts_again():
    assert watch([(6.9, 60), (7.1, 60), (6.9, 60)]) == [(10, LOW)]
    assert watch([(6.9, 60), (8.2, 60), (6.9, 60)]) == [(10, LOW), (130, LOW)]


def test_critical_comes_once():
    assert watch([(6.5, 200)]) == [(10, LOW), (30, CRITICAL)]


def idle(volts, seconds, phone=None, hello=False):
    """The robot with no mission: (sim, controller, what it sent, what it logged)."""
    sim = simulation.SimCrawler('open', 1)
    controller = Controller(sim.platform, make_catalog(sim=True), clock=sim.clock, check_packets=True, notifier=phone)
    sent, lines = [], []
    sim.platform.send_urc = sent.append
    listener = lambda owner, message: lines.append((owner, message))
    text_log.add_listener(listener)
    sim.battery_volts = volts
    try:
        while sim.clock() < seconds and not controller.shutdown_requested:
            sim.advance(controller.TICK_S)
            if hello and controller.ticks % 40 == 0:
                sim.platform.web_packets.put({'type': 'HELLO', 'urc': 'web-abc'})
            controller.tick()
            controller.ticks += 1
    finally:
        text_log.remove_listener(listener)
    assert controller.packet_problems == []
    return sim, controller, sent, lines


def test_left_on_the_bench_it_warns_then_shuts_down():
    phone = Phone()
    sim, controller, sent, lines = idle(6.5, 60, phone)
    assert controller.shutdown_requested and 30 < sim.clock() < 35
    assert [urgent for _, _, urgent in phone.told] == [False, True]
    assert phone.told[0][:2] == ('Crawler', 'Battery low: 6.5 V. Switch it off, or charge it.')
    assert {'type': 'shutdown', 's': 20} in sent


def test_a_good_battery_is_only_logged_and_shown():
    phone = Phone()
    sim, controller, sent, lines = idle(7.8, 40, phone, hello=True)
    assert not controller.shutdown_requested and phone.told == []
    assert [m for o, m in lines if o == 'Battery'] == ['7.8 V']
    volts = [p for p in sent if p.get('type') == 'sensors']
    assert 15 <= len(volts) <= 21 and all(p == {'to': 'web-abc', 'type': 'sensors', 'rv': 7.8} for p in volts)
    assert all('type' in p for p in sent)             # an untyped packet would look like a mission's telemetry


def test_no_urc_no_packets():
    assert idle(7.8, 10)[2] == []


def drain(at, volts):
    def on_tick(sim, controller):
        if sim.clock() >= at:
            sim.battery_volts = volts
    return on_tick


def test_a_low_battery_ends_a_plain_mission():
    sim, controller = run('Yard loop', 'yard', 'Courses', seconds=300, on_tick=drain(10, 6.9))
    assert not controller.finished_result.ok and 'battery' in controller.finished_result.reason
    assert sim.clock() < 30


def test_robomagellan_goes_for_the_finish():
    sim, controller = run('Park course', 'park', 'Courses', on_tick=drain(5, 6.9))
    assert controller.finished_result.ok, controller.finished_result
    assert not controller.brain.mission.bonuses_allowed


def test_out_and_back_comes_home_whenever_it_gets_low():
    for at in (10, 45):
        sim, controller = run('Out and back', 'yard', 'Normal', seconds=300, on_tick=drain(at, 6.9))
        home = controller.brain.mission.home
        local = controller.brain.snapshot.pose
        assert controller.brain.mission.stage == 'done'
        assert local.distance_to(*home) < 4.0, (at, local)


def test_critical_on_a_mission_stops_the_robot():
    stopped = []

    def on_tick(sim, controller):
        drain(10, 6.4)(sim, controller)
        if controller.shutdown_requested:
            stopped.append(abs(sim.physics.speed))
    sim, controller = run('Park course', 'park', 'Courses', seconds=60, on_tick=on_tick)
    assert controller.shutdown_requested and controller.brain is None
    assert stopped[-1] < 0.02
    assert sim.platform.last_state.mode != ct.MODE_AUTONOMOUS


def test_the_notifier_tries_again_and_never_logs_the_address():
    calls, lines = [], []

    def post(url, title, message, priority):
        calls.append((title, message, priority))
        raise OSError('no route to ' + url)
    listener = lambda owner, message: lines.append(message)
    text_log.add_listener(listener)
    try:
        notifier = Notifier('https://example.invalid/secret-topic', post=post, sleep=lambda s: None)
        notifier.send('Crawler', 'Battery low', urgent=True)
        notifier.wait(5)
    finally:
        text_log.remove_listener(listener)
    assert calls == [('Crawler', 'Battery low', 5)] * 3
    assert len(lines) == 1 and 'secret-topic' not in lines[0]


def test_the_notifier_posts_as_ntfy_wants(tmp_path):
    import http.server
    got = []

    class Handler(http.server.BaseHTTPRequestHandler):
        def do_POST(self):
            body = self.rfile.read(int(self.headers['Content-Length'])).decode()
            got.append((self.path, self.headers['Title'], self.headers['Priority'], body))
            self.send_response(200)
            self.end_headers()

        def log_message(self, *args):
            pass
    server = http.server.HTTPServer(('127.0.0.1', 0), Handler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    try:
        path = tmp_path / 'url'
        path.write_text('http://127.0.0.1:{}/topic\n'.format(server.server_port))
        notifier = Notifier.from_file(str(path))
        notifier.send('Crawler', 'Battery low: 6.9 V')
        notifier.wait(5)
    finally:
        server.shutdown()
        server.server_close()
    assert got == [('/topic', 'Crawler', '4', 'Battery low: 6.9 V')]


def test_no_address_no_notifications(tmp_path):
    notifier = Notifier.from_file(str(tmp_path / 'missing'))
    notifier.send('Crawler', 'x')
    assert notifier.url is None and notifier.threads == []


def test_idle_reminds_until_something_happens():
    idle = IdleWatch(1200)
    said = []
    for t in range(0, 6000, 10):
        busy = t < 100
        odometer = 3.0 if t < 3000 else 3.2       # pushed, or driven by RC
        seconds = idle.update(t, busy, odometer)
        if seconds is not None:
            said.append((t, seconds))
    assert said == [(1290, 1200), (2490, 2400), (4200, 1200), (5400, 2400)]


def forgotten(mission, cat, seconds, **urc):
    """What the phone hears when a mission's URC goes away (the reminder shortened to 20 s)."""
    phone = Phone()

    def factory(platform, clock):
        controller = Controller(platform, make_catalog(sim=True), clock=clock, check_packets=True, notifier=phone)
        controller.idle.remind_s = 20.0
        return controller

    sim, controller = simulation.run_sim(factory, world='open', mission=mission, seconds=25,
                                         urc_options=dict(urc, cat=cat))
    sim.urc = None                                # the phone is put away
    while sim.clock() < seconds:                  # (run_sim stops soon after a mission finishes)
        sim.advance(controller.TICK_S)
        controller.tick()
    assert controller.brain is not None           # still open, as nobody closed it
    return [message for _, message, _ in phone.told]


def test_a_finished_mission_left_open_is_forgotten():
    told = forgotten('Drive 5 m', 'Tests', 65)
    assert told and told[0].startswith('Still on, and idle for') and told[0].endswith('7.4 V'), told


def test_record_rc_left_running_is_forgotten():
    assert forgotten('Record RC', 'Tests', 65)


def test_a_urc_in_use_isnt_nagged():
    phone = Phone()
    sim = simulation.SimCrawler('open', 1)
    controller = Controller(sim.platform, make_catalog(sim=True), clock=sim.clock, notifier=phone)
    controller.idle.remind_s = 5.0
    for i in range(400):
        sim.advance(controller.TICK_S)
        if i % 40 == 0:
            sim.platform.web_packets.put({'type': 'HELLO', 'urc': 'web-abc'})
        controller.tick()
    assert phone.told == []


def test_an_impossible_reading_never_shuts_it_down():
    phone = Phone()
    sim, controller, sent, lines = idle(1.3, 60, phone)       # what the real board read when first tried
    assert not controller.shutdown_requested and phone.told == [] and sent == []
    assert [m for o, m in lines if 'battery reads' in m] == ['The battery reads 1.3 V, which can\'t be right: ignored']


def test_without_its_divider_the_battery_isnt_read():
    import dataclasses
    sim = simulation.SimCrawler('open', 1)
    sim.platform.c = dataclasses.replace(sim.platform.c, battery_sensed=False)
    sim.battery_volts = 6.0                                   # noise, but it could pass for a flat pack
    sim.advance(3)
    assert sim.platform.read().voltage is None
