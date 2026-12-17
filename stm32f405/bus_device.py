#
#   BusDevice: the STM32's side of the Pi link (Bioloid / Dynamixel 1.0, device 140)
#
#   The Pi is the master: it sends PING, READ and WRITE packets, and this answers each one.
#   The control table is control_table.py. Two mailbox addresses (URC_RX, URC_TX) carry the
#   URC's JSON lines between the Pi and the ESP32 (urc_link.py).
#
#   Fixes carried over from Roz's head board (Roz commit bc02beb):
#   - WRITE parameters are [address, data...]; there is no length byte.
#   - Incoming packets with a bad checksum are dropped (Packet.checksum_ok).
#   - The error reply's checksum includes the error byte.
#   - The bus is serviced between each sensor read (main.py), so the Pi never waits long.
#

import struct
from machine import UART
from Packet import Packet
from control_table import *


BIOLOID_CMD_PING = 1
BIOLOID_CMD_READ = 2
BIOLOID_CMD_WRITE = 3

PACKET_ERROR_INSTRUCTION = 0x40      # Undefined instruction
PACKET_ERROR_OVERLOAD = 0x20         # (here: the mailbox is full)
PACKET_ERROR_RANGE = 0x08            # Instruction is out of range
PACKET_ERROR_NONE = 0x00

# Addresses the Pi may write (everything else in the table is read only)
WRITABLE = (TABLE_LED, TABLE_DESIRED_SPEED, TABLE_DESIRED_STEERING,
            TABLE_SPEED_LIMIT, TABLE_COMMAND_TIMEOUT_MS, TABLE_LINK_TIMEOUT_S, TABLE_URC_EVENT)


class BusDevice:

    def __init__(self, uart_number, urc_link, on_write=None, baud=1000000):
        self.port = UART(uart_number, baud, rxbuf=1000, timeout=0)
        self.urc_link = urc_link
        self.on_write = on_write          # on_write(start, length): after a write to the table
        self.table = bytearray(TABLE_SIZE)
        self.init_table()
        self.packet = Packet()
        self.packet.register_callback(self.packet_received)
        self.read_buffer = bytearray(64)
        self.response = bytearray(260)
        self.errors = 0
        while self.port.any():            # flush the UART
            self.port.read()

    def init_table(self):
        struct.pack_into('<H', self.table, TABLE_MODEL_NUMBER, MODEL_NUMBER)
        self.table[TABLE_FIRMWARE_VERSION] = FIRMWARE_VERSION
        self.table[TABLE_ID] = DEVICE_ID
        self.table[TABLE_BAUD_RATE] = 1
        self.table[TABLE_RETURN_DELAY_TIME] = 0
        self.table[TABLE_STATUS_RETURN_LEVEL] = 2
        self.table[TABLE_MODE] = MODE_RC
        self.table[TABLE_SPEED_LIMIT] = 100
        self.table[TABLE_COMMAND_TIMEOUT_MS] = 25
        self.table[TABLE_LINK_TIMEOUT_S] = 6
        for address in (TABLE_FRONT_RANGE, TABLE_BACK_LEFT_RANGE, TABLE_BACK_CENTER_RANGE, TABLE_BACK_RIGHT_RANGE):
            struct.pack_into('<H', self.table, address, NO_RANGE)

    # -- receiving --

    def update(self):
        """Handle every byte waiting from the Pi. Never blocks."""
        try:
            while True:
                count = self.port.readinto(self.read_buffer)
                if not count:
                    return
                for index in range(count):
                    self.packet.process_byte(self.read_buffer[index])
        except Exception as ex:
            self.errors += 1
            print('Bus: exception on packet read: {} (resetting packet state)'.format(ex))
            self.packet.reset_state()

    def packet_received(self, packet):
        if packet.id != DEVICE_ID:
            return
        if packet.command == BIOLOID_CMD_PING:
            self.send_status(PACKET_ERROR_NONE, 0)
        elif packet.command == BIOLOID_CMD_READ:
            self.handle_read(packet)
        elif packet.command == BIOLOID_CMD_WRITE:
            self.handle_write(packet)
        else:
            self.send_status(PACKET_ERROR_INSTRUCTION, 0)

    def handle_read(self, packet):
        if packet.parameter_count != 2:
            return self.send_status(PACKET_ERROR_RANGE, 0)
        start = packet.parameters[0]
        length = packet.parameters[1]
        if start == URC_RX:
            if length < 1 or length > MAILBOX_CHUNK + 1:
                return self.send_status(PACKET_ERROR_RANGE, 0)
            # [count, bytes..., zero padding]: always the length asked for
            response = self.response
            for index in range(5, 5 + length):
                response[index] = 0
            moved = self.urc_link.to_pi.take_into(response, 6, length - 1)
            response[5] = moved
            return self.send_status(PACKET_ERROR_NONE, length)
        if length < 1 or start + length > TABLE_SIZE:
            return self.send_status(PACKET_ERROR_RANGE, 0)
        # The mailbox count is live, not just as of the last control cycle.
        count = self.urc_link.to_pi.count
        self.table[TABLE_URC_RX_COUNT] = count & 255
        self.table[TABLE_URC_RX_COUNT + 1] = (count >> 8) & 255
        self.response[5:5 + length] = self.table[start:start + length]
        self.send_status(PACKET_ERROR_NONE, length)

    def handle_write(self, packet):
        start = packet.parameters[0]
        length = packet.parameter_count - 1
        if length < 1:
            return self.send_status(PACKET_ERROR_RANGE, 0)
        if start == URC_TX:
            if not self.urc_link.can_send(length):
                return self.send_status(PACKET_ERROR_OVERLOAD, 0)
            self.send_status(PACKET_ERROR_NONE, 0)     # answer first: the UART write takes a while
            self.urc_link.send_to_urc(packet.parameters, 1, length)
            return
        if start + length > TABLE_SIZE:
            return self.send_status(PACKET_ERROR_RANGE, 0)
        for offset in range(length):
            if (start + offset) not in WRITABLE:
                return self.send_status(PACKET_ERROR_RANGE, 0)
        for offset in range(length):
            self.table[start + offset] = packet.parameters[1 + offset]
        self.send_status(PACKET_ERROR_NONE, 0)
        if self.on_write is not None:
            self.on_write(start, length)

    # -- answering --

    def send_status(self, error, length):
        """Send a status packet whose length parameter bytes are already in self.response[5:]."""
        response = self.response
        response[0] = 0xFF
        response[1] = 0xFF
        response[2] = DEVICE_ID
        response[3] = length + 2
        response[4] = error
        crc = DEVICE_ID + length + 2 + error
        for index in range(5, 5 + length):
            crc += response[index]
        response[5 + length] = (~crc) & 255
        self.port.write(memoryview(response)[:6 + length])
