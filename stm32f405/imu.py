#
#   Adafruit 9-DOF Orientation IMU Fusion Breakout - BNO085, in UART-RVC mode
#
#   UART 115,200 bps; it sends a 19-byte record at 100 Hz with no prompting
#   (BNO080/085 datasheet, section 1.4.4):
#     0-1   0xAA 0xAA header
#     2     index (counts up)
#     3-8   yaw, pitch, roll: int16, 0.01 degree
#     9-14  x, y, z acceleration: int16, mm/s^2
#     15-17 reserved
#     18    checksum: the sum of bytes 2..17
#
#   update() never blocks: it takes whatever bytes are waiting and keeps the newest good record.
#   (The old version waited inside read_header() for bytes that might not come.)
#

import struct
import time
from machine import UART


class BNO085_IMU:

    RECORD_LENGTH = 19

    def __init__(self, uart_number):
        self._uart = UART(uart_number)
        self._uart.init(baudrate=115200, rxbuf=256, timeout=0)
        self._read_buffer = bytearray(64)
        self._record = bytearray(self.RECORD_LENGTH)
        self._have = 0
        self.yaw_centi = 0           # 0.01 degree, as the BNO085 sends them
        self.pitch_centi = 0
        self.roll_centi = 0
        self.read_ms = None          # time.ticks_ms() of the newest good record
        self.records = 0
        self.bad_checksums = 0

    def update(self):
        while True:
            count = self._uart.readinto(self._read_buffer)
            if not count:
                return
            for index in range(count):
                self._feed(self._read_buffer[index])

    def _feed(self, byte):
        have = self._have
        if have < 2:
            if byte == 0xAA:
                self._record[have] = byte
                self._have = have + 1
            else:
                self._have = 0
            return
        self._record[have] = byte
        have += 1
        if have < self.RECORD_LENGTH:
            self._have = have
            return
        self._have = 0
        record = self._record
        total = 0
        for index in range(2, 18):
            total += record[index]
        if (total & 255) != record[18]:
            self.bad_checksums += 1
            # A stray 0xAA 0xAA inside a record can start a false header: look for the next one.
            return
        self.yaw_centi, self.pitch_centi, self.roll_centi = struct.unpack_from('<hhh', record, 3)
        self.read_ms = time.ticks_ms()
        self.records += 1

    def age_ms(self):
        if self.read_ms is None:
            return None
        return time.ticks_diff(time.ticks_ms(), self.read_ms)

    # degrees, for printing
    @property
    def yaw(self):
        return self.yaw_centi * 0.01

    @property
    def pitch(self):
        return self.pitch_centi * 0.01

    @property
    def roll(self):
        return self.roll_centi * 0.01
