"""Bioloid (Dynamixel protocol 1.0) master, for the Pi's UART to the STM32.

The same packets as Roz's python/roz/interface.py: [FF FF id len instr params... checksum],
WRITE as [address, data...]. `port` is anything with pyserial's write/read/timeout/
reset_input_buffer (a serial.Serial, or the simulator's FakeSerial).
"""

import struct
import time

from autonomy.log import log

try:
    from termios import error as _termios_error     # flushing an unplugged port raises this one
except ImportError:
    _termios_error = OSError

# What pyserial raises when a port goes away (its SerialException is an OSError).
PORT_ERRORS = (OSError, _termios_error)

PING = 0x01
READ_DATA = 0x02
WRITE_DATA = 0x03


class BusError(Exception):
    TIMEOUT = -1
    CHECKSUM = -2
    PORT = -3                 # the serial port has gone (its USB plug came out)

    def __init__(self, code, message=''):
        super().__init__(message)
        self.code = code

    @property
    def is_timeout(self):
        return self.code == BusError.TIMEOUT

    def __str__(self):
        return 'BusError({}): {}'.format(self.code, super().__str__())


def checksum(body):
    return (~sum(body)) & 0xFF


def build_packet(dev_id, instruction, params=b''):
    body = bytes([dev_id, len(params) + 2, instruction]) + bytes(params)
    return b'\xff\xff' + body + bytes([checksum(body)])


class BioloidMaster:

    # The STM32 answers between the steps of its control cycle: up to 11 ms measured, with the IMU on.
    # After a port error it closes the port, and tries to open it again this often (on the next use).
    REOPEN_S = 0.5

    def __init__(self, port, timeout_s=0.03, reopen=None, clock=time.monotonic):
        """reopen: called for a new port when this one fails (None: go on with the same one)."""
        self.port = port
        self.reopen = reopen
        self.clock = clock
        self.port_lost = False
        self.next_try = 0.0
        self.timeout_s = timeout_s
        self.errors = 0

    @classmethod
    def open(cls, port_name, baud=921_600, timeout_s=0.03):
        import serial

        def open_port():      # exclusive: a second program on the port garbles both
            return serial.Serial(port=port_name, baudrate=baud, timeout=timeout_s, exclusive=True)
        return cls(open_port(), timeout_s, open_port)

    def close(self):
        try:
            if hasattr(self.port, 'close'):
                self.port.close()
        except PORT_ERRORS:
            pass

    def _lost(self, ex):
        self.errors += 1
        self.port_lost = True
        self.next_try = self.clock() + self.REOPEN_S
        log('Serial port lost: {}'.format(ex), 'Bus')
        self.close()

    def _find_port(self):
        if self.clock() < self.next_try:
            raise BusError(BusError.PORT, 'the serial port is gone')
        self.next_try = self.clock() + self.REOPEN_S
        if self.reopen is not None:
            try:
                self.port = self.reopen()
            except PORT_ERRORS as ex:
                raise BusError(BusError.PORT, 'the serial port is gone: {}'.format(ex)) from ex
        self.port_lost = False
        log('Serial port open again', 'Bus')

    def _exchange(self, dev_id, instruction, params, reply_params):
        if self.port_lost:
            self._find_port()
        expected = 6 + reply_params
        try:
            self.port.reset_input_buffer()
            self.port.write(build_packet(dev_id, instruction, params))
            data = self.port.read(expected)
        except PORT_ERRORS as ex:
            self._lost(ex)
            raise BusError(BusError.PORT, 'the serial port is gone: {}'.format(ex)) from ex
        if len(data) < expected:
            self.errors += 1
            raise BusError(BusError.TIMEOUT, 'device {}: got {} of {} bytes'.format(dev_id, len(data), expected))
        if data[0] != 0xFF or data[1] != 0xFF or data[2] != dev_id:
            self.errors += 1
            raise BusError(BusError.CHECKSUM, 'device {}: bad header {}'.format(dev_id, data[:4].hex()))
        if checksum(data[2:-1]) != data[-1]:
            self.errors += 1
            raise BusError(BusError.CHECKSUM, 'device {}: bad checksum'.format(dev_id))
        if data[4] != 0:
            raise BusError(data[4], 'device {} reported error 0x{:02x}'.format(dev_id, data[4]))
        return bytes(data[5:-1])

    def ping(self, dev_id):
        try:
            self._exchange(dev_id, PING, b'', 0)
            return True
        except BusError as e:
            if e.is_timeout:
                return False
            raise

    def read_data(self, dev_id, address, length):
        return self._exchange(dev_id, READ_DATA, bytes([address, length]), length)

    def write_data(self, dev_id, address, data):
        self._exchange(dev_id, WRITE_DATA, bytes([address]) + bytes(data), 0)

    def read_u16(self, dev_id, address):
        return struct.unpack('<H', self.read_data(dev_id, address, 2))[0]
