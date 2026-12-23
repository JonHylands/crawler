"""The Adafruit Ultimate GPS (MTK3339): NMEA over serial, read on its own thread.

Each GGA sentence makes a fix (position, quality, satellites, HDOP); the latest RMC adds
speed and course over ground. `poll()` returns a fix only once, on the first tick after it
arrived, so the estimator sees each one exactly once.
"""

import threading
import time

from autonomy.log import log
from autonomy.world import GPSFix

from .bioloid import PORT_ERRORS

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


def command(body):
    """A PMTK command, ready to send."""
    value = 0
    for ch in body:
        value ^= ord(ch)
    return '${}*{:02X}\r\n'.format(body, value).encode('ascii')


class GPSReader:
    """Sets the GPS up (`baud`, `hz` fixes a second, GGA and RMC only) and reads it.

    The GPS forgets its settings without power, and starts at 9600 baud and 1 Hz. It may also
    still be set up from the last run. So: ask for the fast speed at 9600, listen at the fast one,
    and if it goes quiet (it reset, or the command was lost) try again. If it can't hear us (its
    RX isn't wired), stay at 9600 and take the 1 Hz fixes."""

    START_BAUD = 9600
    QUIET_S = 1.5             # no good sentence for this long: it's at the other speed, or off
    ACK_S = 1.0               # it answers a command within this
    TRIES = 3
    REOPEN_S = 1.0            # unplugged: look for it this often

    def __init__(self, port_name, baud=57600, hz=10, clock=time.monotonic, port=None, sleep=time.sleep,
                 reopen=None):
        if port is None:
            import serial

            def reopen():
                return serial.Serial(port_name, self.START_BAUD, timeout=0.1, exclusive=True)
            port = reopen()
        self.port = port
        self.reopen = reopen or (lambda: self.port)
        self.baud = baud
        self.hz = hz
        self.clock = clock
        self.sleep = sleep
        self.parser = NMEAParser()
        self.buffer = b''
        self.tries = 0            # times it was there and didn't take a command, since it last did
        self.heard = False        # a good sentence since the speed was last changed
        self.ready = False        # the GPS has confirmed its rate
        self.gave_up = False
        self.last_good = self.asked_at = clock()
        self.latest = None
        self.taken = None
        self.lock = threading.Lock()
        self.done = threading.Event()
        self.thread = threading.Thread(target=self._run, name='gps', daemon=True)

    def start(self):
        self.thread.start()
        return self

    def _run(self):
        plugged_in = False
        while not self.done.is_set():
            try:
                if not plugged_in:
                    self.tries, self.gave_up = 0, False
                    self.set_up()
                    plugged_in = True
                self.step()
            except PORT_ERRORS as ex:
                if self.done.is_set():
                    return
                if plugged_in:
                    log('Unplugged? {}'.format(ex), 'GPS')
                plugged_in = False
                self.find_port()

    def find_port(self):
        """Wait for the port to come back, and open it."""
        self.close_port()
        while not self.done.wait(self.REOPEN_S):
            try:
                self.port = self.reopen()
            except PORT_ERRORS:
                continue
            log('Its port is open again', 'GPS')
            return

    def close_port(self):
        try:
            self.port.close()
        except PORT_ERRORS:
            pass

    def set_speed(self, baud):
        self.port.baudrate = baud
        self.port.reset_input_buffer()
        self.buffer = b''
        self.heard = False
        self.last_good = self.clock()

    def set_up(self):
        self.ready = False
        self.set_speed(self.START_BAUD)
        self.port.write(command('PMTK251,{}'.format(self.baud)))
        self.port.flush()
        self.sleep(0.2)           # sent, and the GPS has changed over
        self.set_speed(self.baud)
        self.ask_rate()

    def ask_rate(self):
        ms = int(round(1000.0 / self.hz))
        self.port.write(command('PMTK314,0,1,0,1,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0'))    # RMC and GGA
        self.port.write(command('PMTK220,{}'.format(ms)))                            # send this often...
        self.port.write(command('PMTK300,{},0,0,0,0'.format(ms)))                    # ...and work it out as often
        self.asked_at = self.clock()

    def step(self):
        """Read what has arrived, and see to the set-up."""
        self.buffer += self.port.read(max(1, self.port.in_waiting))
        *lines, self.buffer = self.buffer.split(b'\n')
        self.buffer = self.buffer[-200:]
        for line in lines:
            self.line(line.decode('ascii', errors='replace').strip())
        now, fast = self.clock(), self.port.baudrate == self.baud
        if now - self.last_good > self.QUIET_S:
            if fast and not self.heard:
                self.set_speed(self.START_BAUD)       # setting up didn't work: is it there at all?
            else:
                self.set_up()
        elif not fast and self.heard and self.tries < self.TRIES:
            self.tries += 1
            self.set_up()
        elif not self.ready and self.heard and not self.gave_up and now - self.asked_at > self.ACK_S:
            if fast and self.tries < self.TRIES:
                self.tries += 1
                self.ask_rate()
            else:
                self.gave_up = True
                log("It doesn't answer commands (is its RX wired?): taking its fixes as they come", 'GPS')

    def line(self, line):
        if not line.startswith('$') or not _checksum_ok(line):
            return
        self.last_good = self.clock()
        self.heard = True
        if line.startswith('$PMTK001,220,3') and not self.ready:
            self.ready, self.gave_up, self.tries = True, False, 0
            log('Set to {} Hz at {} baud'.format(self.hz, self.baud), 'GPS')
        fix = self.parser.feed(line, self.clock())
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
        self.close_port()
