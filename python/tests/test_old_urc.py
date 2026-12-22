"""The MicroPython URC (Dropbox/development/urc/code: the 1.28" one with the failsafe
trigger) driving Crawler, end to end, with each side's real code:

    URC: telemetry.py, frag.py, robot_session.py   (not the screens: they need the display)
      | fake ESP-NOW (this file)
    Crawler's bridge: esp32s3/main.py (RobotComms), telemetry.py, frag.py
      | its UART, wired to the simulated STM32's UART4
    the STM32 firmware, the Pi's controller, and the simulator

Skipped if the URC's code isn't there (it lives outside this repo).
"""

import importlib.util
import json
import os
import sys
import types

import pytest

from autonomy.controller import Controller
from crawler import control_table as ct
from crawler import sim as simulation
from crawler.catalog import make_catalog

HERE = os.path.dirname(os.path.abspath(__file__))
URC_DIR = os.path.normpath(os.path.join(HERE, '..', '..', '..', 'urc', 'code'))
BRIDGE_DIR = os.path.normpath(os.path.join(HERE, '..', '..', 'esp32s3'))
URC_MAC = bytes.fromhex('f412fa9f1c30')       # the old URC
BRIDGE_MAC = bytes.fromhex('348518abf650')    # ROVER_MAC_ADDRESS in the URC's secret.py

pytestmark = pytest.mark.skipif(not os.path.isdir(URC_DIR), reason='no URC code at ' + URC_DIR)


# -- the air: ESP-NOW between the two devices ------------------------------------------

class Air:
    def __init__(self):
        self.radios = {}
        self.log = []                 # (from, to, bytes)
        self.lose = None              # lose(src, dst, data) -> True drops it (unacked)

    def deliver(self):
        moved = False
        for radio in self.radios.values():
            if radio.inbox and radio.callback and radio.on:
                moved = True
                radio.callback(radio)
        return moved


def device_modules(air, mac):
    """network and espnow modules for one device."""
    network = types.ModuleType('network')
    network.STA_IF = 0

    class WLAN:
        PM_NONE = 0

        def __init__(self, interface):
            pass

        def active(self, on=None):
            return True

        def disconnect(self):
            pass

        def config(self, *args, **kwargs):
            if args == ('mac',):
                return mac
            return None

    network.WLAN = WLAN
    espnow = types.ModuleType('espnow')

    class ESPNow:
        def __init__(self):
            self.mac = mac
            self.inbox = []
            self.callback = None
            self.on = False
            self.peers = set()
            air.radios[mac] = self

        def config(self, **kwargs):
            pass

        def active(self, on=None):
            if on is not None:
                self.on = bool(on)
            return self.on

        def irq(self, callback):
            self.callback = callback

        def add_peer(self, peer):
            if peer in self.peers:
                raise OSError('already a peer')
            self.peers.add(peer)

        def send(self, peer, data, sync=True):
            if isinstance(data, str):
                data = data.encode()
            air.log.append((self.mac, peer, bytes(data)))
            target = air.radios.get(peer)
            if target is None or not target.on or (air.lose and air.lose(self.mac, peer, data)):
                return False
            target.inbox.append((self.mac, bytes(data)))
            return True

        def recv(self, timeout=0):
            if self.inbox:
                return self.inbox.pop(0)
            return None, None

    espnow.ESPNow = ESPNow
    return network, espnow


def fake_time(clock):
    t = types.ModuleType('time')
    period = 1 << 30
    t.ticks_ms = lambda: int(clock() * 1000) % period
    t.ticks_diff = lambda a, b: ((a - b + period // 2) % period) - period // 2
    t.ticks_add = lambda a, d: (a + d) % period
    t.sleep_ms = lambda ms: None
    t.time = lambda: clock()
    return t


def load(path, name, modules):
    """Run a source file as a module, with `modules` standing in for its imports."""
    saved = {k: sys.modules.get(k) for k in modules}
    sys.modules.update(modules)
    try:
        spec = importlib.util.spec_from_file_location(name, path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


def load_bridge_main(path, modules):
    """The bridge's main.py up to its loop (which would run forever)."""
    source = open(path).read().split("\nprint('URC Telemetry on Robot")[0]
    saved = {k: sys.modules.get(k) for k in modules}
    sys.modules.update(modules)
    try:
        namespace = {'__name__': 'bridge_main'}
        exec(compile(source, path, 'exec'), namespace)
        return namespace
    finally:
        for k, v in saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v


class BridgeUART:
    """The bridge's UART1, wired to the STM32's UART4 (crawler.firmware.FakeUART)."""

    def __init__(self, stm32_uart):
        self.stm32 = stm32_uart
        self.buffer = b''

    def write(self, data):
        if isinstance(data, str):
            data = data.encode()
        self.stm32.feed(data)
        return len(data)

    def any(self):
        self.buffer += self.stm32.take()
        return len(self.buffer) if b'\n' in self.buffer else 0   # readline waits for the newline

    def readline(self):
        line, _, self.buffer = self.buffer.partition(b'\n')
        return line + b'\n'


# -- the whole chain ----------------------------------------------------------------------

class Rig:
    def __init__(self, world='open', seed=1):
        self.air = Air()
        self.bridge = None
        self.stm32_uart = None

        def make_urc_end(uart, clock):
            self.stm32_uart = uart
            return self

        self.sim = simulation.SimCrawler(world, seed, urc_script=make_urc_end)
        clock = self.sim.clock
        t = fake_time(clock)
        json_mod = sys.modules['json']
        # The URC
        net, esp = device_modules(self.air, URC_MAC)
        urc_frag = load(os.path.join(URC_DIR, 'frag.py'), 'urc_frag', {'time': t})
        self.urc = load(os.path.join(URC_DIR, 'telemetry.py'), 'urc_telemetry',
                        {'time': t, 'network': net, 'espnow': esp, 'frag': urc_frag, 'json': json_mod})
        self.session = load(os.path.join(URC_DIR, 'robot_session.py'), 'urc_session', {'time': t})
        # The bridge
        net, esp = device_modules(self.air, BRIDGE_MAC)
        bridge_frag = load(os.path.join(BRIDGE_DIR, 'frag.py'), 'bridge_frag', {'time': t})
        bridge_telemetry = load(os.path.join(BRIDGE_DIR, 'telemetry.py'), 'bridge_telemetry',
                                {'network': net, 'espnow': esp, 'frag': bridge_frag, 'json': json_mod})
        machine = types.ModuleType('machine')
        machine.UART = lambda *a, **k: BridgeUART(self.stm32_uart)
        machine.Pin = lambda *a, **k: types.SimpleNamespace(on=lambda: None, off=lambda: None, value=lambda v=None: 0)
        machine.Pin.OUT = 0
        machine.reset = lambda: None
        bridge = load_bridge_main(os.path.join(BRIDGE_DIR, 'main.py'),
                                  {'telemetry': bridge_telemetry, 'machine': machine, 'time': t, 'json': json_mod})
        self.bridge = bridge['RobotComms']()
        self.catalog = make_catalog()
        self.controller = Controller(self.sim.platform, self.catalog, clock=clock, check_packets=True)
        self.urc_alive = True
        self.next_urc_tick = 0.0
        self.on_urc_tick = []

    def update(self):
        """Called by the sim every physics step (0.01 s): the bridge, the air, the URC."""
        self.air.deliver()
        while self.bridge.robot_port.any():
            self.bridge.update()
        self.air.deliver()
        if self.urc_alive and self.sim.clock() >= self.next_urc_tick:
            self.next_urc_tick += 0.1                # the URC's 10 Hz timer
            self.urc.LINK.service()
            for f in self.on_urc_tick:
                f()

    def run(self, seconds, until=None):
        end = self.sim.clock() + seconds
        while self.sim.clock() < end:
            self.sim.advance(Controller.TICK_S)
            self.controller.tick()
            if until is not None and until():
                return True
        return False

    def state(self):
        return self.sim.stm32.state


@pytest.fixture
def rig():
    return Rig()


def test_mission_menu_from_the_robot(rig):
    connection = rig.urc.LINK.connect(BRIDGE_MAC, says_hello=True)
    catalog = rig.session.MissionCatalog(connection)
    rig.on_urc_tick.append(catalog.tick)
    catalog.ask_categories()
    assert rig.run(5, lambda: catalog.state == 'ready')
    names = [c['name'] for c in catalog.categories]
    assert names == ['Courses', 'Normal', 'Tests']
    assert connection.in_control is True          # HELLO went first, and the robot said so
    catalog.ask_missions('Courses')
    assert rig.run(5, lambda: catalog.state == 'ready')
    missions = [m['name'] for m in catalog.missions['Courses']]
    assert 'Park course' in missions
    # The categories answer is long enough to need fragments, both ways round the bridge.
    to_urc = [data for src, dst, data in rig.air.log if dst == URC_MAC]
    assert any(data.startswith(b'~') for data in to_urc)


def failsafe_run(rig, mission='Drive 5 m', cat='Tests'):
    connection = rig.urc.LINK.connect(BRIDGE_MAC, says_hello=True)
    run = rig.session.MissionRun(connection, mission, cat, failsafe=True)
    trigger = {'connected': True, 'pressed': True}       # held as the screen opens
    rig.on_urc_tick.append(lambda: (run.set_trigger(trigger['connected'], trigger['pressed']), run.tick()))
    run.set_trigger(True, True)
    run.start()
    return run, trigger


def test_trigger_runs_and_pauses_crawler(rig):
    run, trigger = failsafe_run(rig, 'Park course', 'Courses')
    rig.run(3)
    assert run.status()[0] == 'RELEASE'                  # held at the start: doesn't count
    assert rig.state().mode == ct.MODE_STOPPED
    assert rig.controller.mission_name == 'Park course'
    trigger['pressed'] = False
    rig.run(0.5)
    trigger['pressed'] = True
    assert rig.run(2, lambda: rig.state().mode == ct.MODE_AUTONOMOUS)
    rig.run(4)
    assert abs(rig.sim.physics.speed) > 0.2
    assert run.status() == ('RUNNING', 'good')
    assert {'heading', 'pos', 'state'} <= set(run.values)    # telemetry reached the URC
    assert run.run_ms > 3000
    trigger['pressed'] = False                           # let go: stopped at once
    assert rig.run(0.5, lambda: rig.state().mode == ct.MODE_STOPPED)
    rig.run(1.5)
    assert abs(rig.sim.physics.speed) < 0.02
    trigger['connected'] = False                         # unplugged: stays stopped
    trigger['pressed'] = True
    rig.run(1)
    assert rig.state().mode == ct.MODE_STOPPED
    run.end()
    assert rig.run(1, lambda: rig.state().urc_state == ct.URC_STATE_IDLE)
    assert rig.state().mode == ct.MODE_RC
    assert rig.controller.brain is None
    assert rig.controller.packet_problems == []


def test_urc_dies_mid_mission(rig):
    run, trigger = failsafe_run(rig)
    trigger['pressed'] = False
    rig.run(1)
    trigger['pressed'] = True
    assert rig.run(3, lambda: rig.state().mode == ct.MODE_AUTONOMOUS)
    rig.urc_alive = False                                # battery out: no HELLOs, nothing
    assert rig.run(8, lambda: rig.state().mode == ct.MODE_STOPPED)
    rig.run(1.5)
    assert abs(rig.sim.physics.speed) < 0.02
    rig.urc_alive = True                                 # back, trigger still held: stays stopped
    rig.run(3)
    assert rig.state().mode == ct.MODE_STOPPED
    trigger['pressed'] = False                           # release and press again: it goes
    rig.run(0.5)
    trigger['pressed'] = True
    assert rig.run(2, lambda: rig.state().mode == ct.MODE_AUTONOMOUS)


def test_lost_status_packet_is_retried(rig):
    run, trigger = failsafe_run(rig)
    trigger['pressed'] = False
    rig.run(1)
    trigger['pressed'] = True
    assert rig.run(3, lambda: rig.state().mode == ct.MODE_AUTONOMOUS)
    lost = []

    def lose(src, dst, data):
        if b'"paused": true' in data and len(lost) < 3:
            lost.append(data)
            return True
        return False

    rig.air.lose = lose
    trigger['pressed'] = False
    start = rig.sim.clock()
    assert rig.run(1.5, lambda: rig.state().mode == ct.MODE_STOPPED)
    assert len(lost) == 3
    assert rig.sim.clock() - start < 1.0          # three retries, 200 ms apart


def test_trigger_release_reaches_the_robot_at_once(rig):
    run, trigger = failsafe_run(rig)
    trigger['pressed'] = False
    rig.run(1)
    trigger['pressed'] = True
    assert rig.run(3, lambda: rig.state().mode == ct.MODE_AUTONOMOUS)
    rig.run(0.3)                                   # just after the GO went out
    trigger['pressed'] = False
    start = rig.sim.clock()
    assert rig.run(1, lambda: rig.state().mode == ct.MODE_STOPPED)
    assert rig.sim.clock() - start < 0.25


def test_another_urc_in_control(rig):
    """URC-LARGE has Crawler; the old URC's screen says so, and can ask for it."""
    big_net, big_esp = device_modules(rig.air, bytes.fromhex('28848587ba74'))
    big = big_esp.ESPNow()
    big.active(True)
    answers = []
    big.irq(lambda radio: [answers.append(radio.recv(0)) for _ in range(len(radio.inbox))])

    def big_hello():
        big.send(BRIDGE_MAC, json.dumps({'type': 'HELLO', 'name': 'URC ba:74'}).encode())

    rig.on_urc_tick.append(lambda: big_hello() if int(rig.sim.clock() * 10) % 20 == 0 else None)
    rig.run(1)
    connection = rig.urc.LINK.connect(BRIDGE_MAC, says_hello=True)
    catalog = rig.session.MissionCatalog(connection)
    rig.on_urc_tick.append(catalog.tick)
    catalog.ask_categories()
    assert rig.run(4, lambda: catalog.state == 'no control')
    assert connection.controller == 'URC ba:74'
    catalog.take_control()
    rig.run(1)
    requests = [json.loads(m) for _, m in answers if m and m.startswith(b'{') and b'control-request' in m]
    assert requests and requests[0]['name'].startswith('URC ')
    # URC-LARGE allows it
    big.send(BRIDGE_MAC, json.dumps({'type': 'CONTROL-ANSWER', 'for': requests[0]['urc'], 'allow': True}).encode())
    assert rig.run(4, lambda: catalog.state == 'ready')
    assert connection.in_control is True
