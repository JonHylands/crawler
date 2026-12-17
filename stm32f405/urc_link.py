#
#   URCLink: the ESP32 bridge's UART (urc_peer: newline-terminated JSON at 1 Mbaud)
#
#   Every line from the URC is queued for the Pi (the mailbox in bus_device.py). On the way
#   through, the STM32 reads the few packets that decide whether the robot may move, so the
#   e-stop never depends on the Pi:
#
#     MISSION-STARTED                -> PAUSED (the URC's run screen opens paused)
#     MISSION-STATUS paused: true    -> PAUSED
#     MISSION-STATUS paused: false   -> GO
#     MISSION-ENDED, SHUTDOWN        -> IDLE (RC mode)
#     HELLO                          -> the link is alive (the URC sends one every 2 s)
#
#   Any URC may pause; that is deliberate. (The Pi decides which URC is in control; a GO from
#   another URC only lets the Pi's commands through, and the Pi sends none for it.)
#
#   Lines the Pi writes to URC_TX go out to the ESP32 unchanged.
#

import json
import time
from machine import UART
from byte_queue import ByteQueue
from control_table import URC_STATE_IDLE, URC_STATE_PAUSED, URC_STATE_GO

MAX_LINE = 4096          # urc_peer joins fragments into lines of up to about 3.9 KB
SNOOP_MAX = 400          # longer lines are never one of the packets read here


class URCLink:

    def __init__(self, uart_number, baud=1000000):
        self.uart = UART(uart_number, baud, rxbuf=4096, timeout=0)
        self.to_pi = ByteQueue(8192)
        self.line = bytearray(MAX_LINE)
        self.line_length = 0
        self.overlong = False
        self.read_buffer = bytearray(256)
        self.state = URC_STATE_IDLE
        self.hello_seen = False
        self.last_heard_ms = time.ticks_ms()
        self.lines_in = 0
        self.lines_dropped = 0
        while self.uart.any():
            self.uart.read()

    # -- from the URC --

    def update(self):
        """Take every byte waiting from the ESP32. Never blocks."""
        while True:
            count = self.uart.readinto(self.read_buffer)
            if not count:
                return
            for index in range(count):
                byte = self.read_buffer[index]
                if byte == 10:                      # '\n'
                    if not self.overlong and self.line_length:
                        self.line_received()
                    self.line_length = 0
                    self.overlong = False
                elif self.line_length < MAX_LINE - 1:
                    self.line[self.line_length] = byte
                    self.line_length += 1
                else:
                    self.overlong = True            # dropped whole when its newline comes

    def line_received(self):
        length = self.line_length
        self.lines_in += 1
        self.last_heard_ms = time.ticks_ms()
        if length <= SNOOP_MAX:
            self.snoop(bytes(self.line[:length]))
        self.line[length] = 10
        if not self.to_pi.put(self.line, length + 1):
            self.lines_dropped += 1                 # the Pi isn't reading; never cut a line

    def snoop(self, line):
        if b'"type"' not in line:
            return
        try:
            packet = json.loads(line)
        except ValueError:
            return
        if not isinstance(packet, dict):
            return
        kind = packet.get('type')
        if kind == 'HELLO':
            self.hello_seen = True
        elif kind == 'MISSION-STARTED':
            self.set_state(URC_STATE_PAUSED, kind)
        elif kind == 'MISSION-STATUS':
            self.set_state(URC_STATE_PAUSED if packet.get('paused', True) else URC_STATE_GO, kind)
        elif kind in ('MISSION-ENDED', 'SHUTDOWN'):
            self.set_state(URC_STATE_IDLE, kind)

    def set_state(self, state, why):
        if state != self.state:
            print('URC: {} -> state {}'.format(why, state))
        self.state = state

    def link_ok(self, timeout_s):
        """False once the URC hasn't been heard for timeout_s. Only after a HELLO has been
        heard: a URC that never sends HELLO can't be timed out this way."""
        if not self.hello_seen or timeout_s == 0:
            return True
        return time.ticks_diff(time.ticks_ms(), self.last_heard_ms) < timeout_s * 1000

    # -- to the URC --

    def can_send(self, length):
        return True        # UART.write waits for room; a chunk is at most 240 bytes

    def send_to_urc(self, data, offset, length):
        self.uart.write(memoryview(data)[offset:offset + length])
