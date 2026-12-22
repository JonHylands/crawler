"""Setting the GPS up (gps.GPSReader), against a stand-in for the Adafruit Ultimate GPS; and the
estimator not trusting it more for sending fixes more often."""
import random

import pytest

from autonomy.estimator import PoseEstimator
from autonomy.geometry import LocalFrame
from autonomy.world import GPSFix, Sensors
from crawler.gps import GPSReader, command


class FakeGPS:
    """The serial port with the GPS on it: only understood at the GPS's own speed."""

    def __init__(self, hears=True, baud=9600, ms=1000):
        self.t = 0.0
        self.hears, self.gps_baud, self.ms = hears, baud, ms
        self.baudrate = 9600
        self.next, self.out, self.on, self.lost = 0.5, b'', True, 0

    def reset(self):
        self.gps_baud, self.ms = 9600, 1000

    def say(self, body):
        data = command(body)
        self.out += data if self.baudrate == self.gps_baud else bytes(b ^ 0xA5 for b in data)

    def write(self, data):
        if not (self.on and self.hears) or self.baudrate != self.gps_baud:
            return
        if self.lost > 0:
            self.lost -= 1
            return
        f = data.decode().strip()[1:].split('*')[0].split(',')
        if f[0] == 'PMTK251':
            self.gps_baud = int(f[1])
            return
        if f[0] == 'PMTK220':
            self.ms = int(f[1])
        self.say('PMTK001,{},3'.format(f[0][4:]))

    @property
    def in_waiting(self):
        return len(self.out)

    def read(self, n):
        self.t += 0.02
        while self.next <= self.t:
            if self.on:
                self.say('GPGGA,000000.000,4530.0000,N,07530.0000,W,1,08,1.0,50.0,M,-34.0,M,,')
            self.next += self.ms / 1000.0
        data, self.out = self.out[:n], self.out[n:]
        return data

    def flush(self):
        pass

    def reset_input_buffer(self):
        self.out = b''

    def close(self):
        pass


def reader(gps):
    def sleep(s):
        gps.t += s
    r = GPSReader(None, 57600, 10, clock=lambda: gps.t, port=gps, sleep=sleep)
    r.set_up()
    return r


def fixes(r, gps, seconds):
    end, n = gps.t + seconds, 0
    while gps.t < end:
        r.step()
        n += r.poll() is not None
    return n


@pytest.mark.parametrize('baud,ms', [(9600, 1000), (57600, 100), (57600, 1000)])
def test_sets_up_from_cold_or_from_the_last_run(baud, ms):
    gps = FakeGPS(baud=baud, ms=ms)
    r = reader(gps)
    fixes(r, gps, 2)
    assert r.ready and gps.gps_baud == 57600
    assert 95 <= fixes(r, gps, 10) <= 101


def test_sets_up_again_after_the_gps_resets():
    gps = FakeGPS()
    r = reader(gps)
    fixes(r, gps, 5)
    gps.reset()
    fixes(r, gps, 5)
    assert 95 <= fixes(r, gps, 10) <= 101


def test_finds_a_gps_that_is_powered_late():
    gps = FakeGPS()
    gps.on = False
    r = reader(gps)
    assert fixes(r, gps, 20) == 0
    gps.on = True
    fixes(r, gps, 8)
    assert 95 <= fixes(r, gps, 10) <= 101


@pytest.mark.parametrize('lost', [1, 2, 3])
def test_lost_commands_are_sent_again(lost):
    gps = FakeGPS()
    gps.lost = lost
    r = reader(gps)
    fixes(r, gps, 15)
    assert 95 <= fixes(r, gps, 10) <= 101


def test_a_gps_that_cannot_hear_still_gives_its_slow_fixes():
    gps = FakeGPS(hears=False)
    r = reader(gps)
    fixes(r, gps, 20)
    assert r.gave_up and 9 <= fixes(r, gps, 10) <= 11


def sigma_after(hz, seconds=20):
    frame, rng = LocalFrame(45.0, -75.0), random.Random(1)
    e = PoseEstimator(frame=frame)
    for i in range(int(seconds * hz)):
        lat, lon = frame.to_latlon(rng.gauss(0, 1), rng.gauss(0, 1))
        t = i / hz
        e.update(Sensors(t=t, yaw=0.0, odometer=0.0, gps=GPSFix(t, lat, lon, 9, 1, 1.0, 0.0, 0.0)))
    return e.position_sigma()


def test_faster_fixes_do_not_make_the_estimate_surer():
    assert sigma_after(10) == pytest.approx(sigma_after(5), rel=0.05)
