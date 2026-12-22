"""Bioloid (Dynamixel protocol 1.0) master, for the Pi's UART to the STM32.

The same packets as Roz's python/roz/interface.py: [FF FF id len instr params... checksum],
WRITE as [address, data...]. `port` is anything with pyserial's write/read/timeout/
reset_input_buffer (a serial.Serial, or the simulator's FakeSerial).
"""

import struct

PING = 0x01
READ_DATA = 0x02
WRITE_DATA = 0x03


class BusError(Exception):
    TIMEOUT = -1
    CHECKSUM = -2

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
    def __init__(self, port, timeout_s=0.03):
        self.port = port
        self.timeout_s = timeout_s
        self.errors = 0

    @classmethod
    def open(cls, port_name, baud=921_600, timeout_s=0.03):
        import serial
        return cls(serial.Serial(port=port_name, baudrate=baud, timeout=timeout_s), timeout_s)

    def close(self):
        if hasattr(self.port, 'close'):
            self.port.close()

    def _exchange(self, dev_id, instruction, params, reply_params):
        self.port.reset_input_buffer()
        self.port.write(build_packet(dev_id, instruction, params))
        expected = 6 + reply_params
        data = self.port.read(expected)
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
