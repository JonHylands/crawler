"""The Adafruit Ultimate GPS (MTK3339): NMEA over serial, read on its own thread.

Each GGA sentence makes a fix (position, quality, satellites, HDOP); the latest RMC adds
speed and course over ground. `poll()` returns a fix only once, on the first tick after it
arrived, so the estimator sees each one exactly once.
"""

import threading
import time

from autonomy.world import GPSFix

KNOTS = 0.514444


def _checksum_ok(sentence):
    if '*' not in sentence:
        return False
    body, _, given = sentence[1:].partition('*')
    value = 0
    for ch in body:
        value ^= ord(ch)
    try:
        return value == int(given[:2], 16)
    except ValueError:
        return False


def _degrees(value, hemisphere):
    if not value:
        return None
    dot = value.index('.')
    degrees = float(value[:dot - 2])
    minutes = float(value[dot - 2:])
    result = degrees + minutes / 60.0
    return -result if hemisphere in ('S', 'W') else result


class NMEAParser:

    def __init__(self):
        self.speed = None
        self.course = None

    def feed(self, line, t):
        """One NMEA line; returns a GPSFix for a good GGA, else None."""
        line = line.strip()
        if not line.startswith('$') or not _checksum_ok(line):
            return None
        fields = line.split('*')[0].split(',')
        kind = fields[0][3:]
        if kind == 'RMC' and len(fields) > 8:
            if fields[2] == 'A':
                self.speed = float(fields[7]) * KNOTS if fields[7] else None
                self.course = float(fields[8]) if fields[8] else None
            else:
                self.speed = self.course = None
            return None
        if kind == 'GGA' and len(fields) > 8:
            quality = int(fields[6] or 0)
            if quality == 0:
                return GPSFix(t, 0.0, 0.0, int(fields[7] or 0), 0)
            lat = _degrees(fields[2], fields[3])
            lon = _degrees(fields[4], fields[5])
            if lat is None or lon is None:
                return None
            return GPSFix(t, lat, lon, int(fields[7] or 0), min(quality, 2), float(fields[8] or 99),
                          self.speed, self.course)
        return None


class GPSReader:

    def __init__(self, port_name, baud=9600, clock=time.monotonic):
        import serial
        self.port = serial.Serial(port_name, baud, timeout=0.5)
        self.clock = clock
        self.parser = NMEAParser()
        self.latest = None
        self.taken = None
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._run, name='gps', daemon=True)
        self.thread.start()

    def _run(self):
        while not self.done.is_set():
            line = self.port.readline()
            if not line:
                continue
            fix = self.parser.feed(line.decode('ascii', errors='replace'), self.clock())
            if fix is not None:
                with self.lock:
                    self.latest = fix

    def poll(self):
        with self.lock:
            fix = self.latest
        if fix is None or fix is self.taken:
            return None
        self.taken = fix
        return fix

    def close(self):
        self.done.set()
        self.thread.join(timeout=1)
        self.port.close()
