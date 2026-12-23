"""A USB plug that comes loose: the STM32's (the robot stops, the controller carries on, and after a
long gap the mission waits for the URC's go) and the GPS's (its reader finds it again)."""
import os
import termios
import threading
import time

import pytest

from crawler import control_table as ct
from crawler.bioloid import PORT_ERRORS, BioloidMaster, BusError, build_packet
from crawler.gps import GPSReader
from test_by_hand import drive
from test_gps import FakeGPS
from test_missions import run

serial = pytest.importorskip('serial')


class LoosePlug:
    """The simulated STM32's port, unplugged between the given times."""

    def __init__(self, port, clock, out):
        self.port, self.clock, self.out = port, clock, out
        self.opened = 0

    def check(self):
        if any(a <= self.clock() < b for a, b in self.out):
            raise serial.SerialException('device disconnected')

    def reset_input_buffer(self):
        try:
            self.check()
        except serial.SerialException:
            raise termios.error(5, 'Input/output error')       # what a real one raises here: not an OSError
        self.port.reset_input_buffer()

    def write(self, data):
        self.check()
        return self.port.write(data)

    def read(self, n):
        self.check()
        return self.port.read(n)

    def reopen(self):
        self.check()
        self.opened += 1
        return self


def loosen(out):
    """An on_tick that fits the plug on the first tick, and notes what the robot does."""
    seen, plugs = [], []

    def on_tick(sim, controller):
        if not plugs:
            bus = sim.stm32.bus
            plugs.append(LoosePlug(bus.port, sim.clock, out))
            bus.port, bus.reopen, bus.clock = plugs[0], plugs[0].reopen, sim.clock
        seen.append((sim.clock(), abs(sim.physics.speed), controller.paused))
    return on_tick, seen, plugs


def fastest(seen, a, b):
    return max(v for t, v, _ in seen if a < t < b)


def test_a_short_gap_only_stops_it_for_a_moment():
    on_tick, seen, plugs = loosen([(10.0, 11.0)])
    sim, controller = run('Park course', 'park', 'Courses', seconds=25, on_tick=on_tick)
    assert fastest(seen, 5, 10) > 0.3 and plugs[0].opened == 1
    assert fastest(seen, 10.9, 11.0) < 0.1                     # the STM32 stopped it by itself
    assert not any(paused for t, _, paused in seen if t > 3)
    assert fastest(seen, 14, 25) > 0.3


def test_after_a_long_gap_it_waits_for_go():
    on_tick, seen, plugs = loosen([(10.0, 16.0)])
    sim, controller = run('Park course', 'park', 'Courses', seconds=40, on_tick=on_tick, resume_at=25.0)
    assert plugs[0].opened == 1
    assert fastest(seen, 11.5, 25.0) < 0.02                    # plugged in at 16: hands may still be there
    assert all(paused for t, _, paused in seen if 12.5 < t < 24.9)
    assert fastest(seen, 27, 40) > 0.2                         # go again: it carries on


def test_go_while_unplugged_doesnt_start_it_when_the_plug_goes_in():
    on_tick, seen, _ = loosen([(10.0, 20.0)])
    sim, controller = run('Park course', 'park', 'Courses', seconds=30, on_tick=on_tick, resume_at=15.0)
    assert fastest(seen, 11.5, 30) < 0.02
    assert sim.platform.last_state.mode != ct.MODE_AUTONOMOUS


def test_driving_by_hand_goes_on_without_the_pi():
    on_tick, seen, _ = loosen([(6.0, 10.0)])
    sim, controller, _ = drive(seconds=14, script=on_tick)
    assert min(v for t, v, _ in seen if 5.5 < t < 14) > 0.3    # the STM32 passes the receiver through
    assert not any(paused for t, _, paused in seen if t > 3)


def test_a_real_port_that_goes_away_and_comes_back(tmp_path):
    """Through pyserial, on a pseudo-terminal: whatever it raises when the far end has gone."""
    path = str(tmp_path / 'port')

    def plug_in():
        master, slave = os.openpty()
        if os.path.islink(path):
            os.unlink(path)
        os.symlink(os.ttyname(slave), path)

        def answer():
            try:
                while os.read(master, 64):
                    os.write(master, build_packet(ct.DEVICE_ID, 0))
            except OSError:
                pass
        threading.Thread(target=answer, daemon=True).start()
        return master, slave

    master, slave = plug_in()
    bus = BioloidMaster.open(path, timeout_s=0.3)
    bus.REOPEN_S = 0.02
    assert bus.ping(ct.DEVICE_ID)
    with pytest.raises(PORT_ERRORS):
        serial.Serial(path, exclusive=True)                    # one program at a time
    bus.port.close()                                           # as good as gone: every use of it fails
    os.unlink(path)
    for _ in range(3):
        with pytest.raises(BusError) as error:
            bus.ping(ct.DEVICE_ID)
        assert error.value.code == BusError.PORT
        time.sleep(0.03)
    plug_in()
    time.sleep(0.03)
    assert bus.ping(ct.DEVICE_ID) and not bus.port_lost


def test_the_gps_is_found_again():
    gps = FakeGPS()
    state = {'out': False}

    class Port:
        def __getattr__(self, name):
            if state['out'] and name != 'close':
                raise serial.SerialException('device disconnected')
            return getattr(gps, name)

        def __setattr__(self, name, value):
            setattr(gps, name, value)

    def reopen():
        if state['out']:
            raise serial.SerialException('no such port')
        gps.reset()                                            # unplugged, it lost its settings
        return Port()

    r = GPSReader(None, 57600, 10, clock=lambda: gps.t, port=Port(), sleep=lambda s: None, reopen=reopen)
    r.REOPEN_S = 0.02

    def wait_for(what):
        end = time.monotonic() + 5
        while time.monotonic() < end:
            if what():
                return True
            time.sleep(0.005)
        return False

    r.start()
    try:
        assert wait_for(lambda: r.ready and r.poll())
        state['out'] = True
        time.sleep(0.1)
        r.poll()
        assert r.thread.is_alive() and r.poll() is None
        r.ready = False
        state['out'] = False
        assert wait_for(lambda: r.ready and r.poll())          # set up afresh, and sending fixes
        assert gps.ms == 100
    finally:
        r.close()
