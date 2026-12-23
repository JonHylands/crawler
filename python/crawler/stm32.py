"""The Pi's side of the STM32 (device 140): the sensor block, commands, and the URC mailbox.

control_table.py (a copy of the firmware's; tests check they match) defines the registers.
"""

import json
import struct
from dataclasses import dataclass

from . import control_table as ct
from .bioloid import BusError

ENCODER_MODULO = 1 << 31
TICKS_MODULO = 1 << 30            # MicroPython's ticks_ms


@dataclass
class BoardState:
    pitch: float            # degrees
    roll: float
    yaw: float              # degrees, the BNO085's frame (-180..180)
    front_mm: int           # 0xFFFF: no reading
    back_mm: tuple          # left, centre, right
    encoder: int
    mode: int
    voltage: float          # V (0: not measured)
    desired_speed: int
    desired_steering: int
    rc_steering_us: int
    rc_throttle_us: int
    time_ms: int
    sequence: int
    flags: int
    urc_state: int
    urc_rx_count: int
    imu_age_ms: int
    range_age_ms: int
    steering_out_us: int
    throttle_out_us: int

    @property
    def mode_name(self):
        return ct.MODE_NAMES[self.mode] if self.mode < len(ct.MODE_NAMES) else 'MODE{}'.format(self.mode)

    def flag(self, bit):
        return bool(self.flags & bit)


def parse_block(data):
    v = struct.unpack(ct.SENSOR_BLOCK_FORMAT, data)
    return BoardState(v[0] / 100.0, v[1] / 100.0, v[2] / 100.0, v[3], (v[4], v[5], v[6]), v[7], v[8], v[9] / 10.0,
                      v[10], v[11], v[12], v[13], v[14], v[15], v[16], v[17], v[18], v[19], v[20], v[21], v[22])


class STM32Board:

    def __init__(self, bus, dev_id=ct.DEVICE_ID):
        self.bus = bus
        self.id = dev_id
        self.state = None
        self.read_errors = 0
        self.rx_buffer = b''
        self.lines_dropped = 0

    def ping(self):
        return self.bus.ping(self.id)

    def identify(self):
        data = self.bus.read_data(self.id, 0, 4)
        model, version, dev_id = struct.unpack('<HBB', data)
        return {'model': model, 'firmware': version, 'id': dev_id}

    def read_state(self):
        try:
            data = self.bus.read_data(self.id, ct.SENSOR_BLOCK_START, ct.SENSOR_BLOCK_LENGTH)
        except BusError:
            self.read_errors += 1
            return None
        self.state = parse_block(data)
        return self.state

    def command(self, speed, steering):
        """Throttle and steering, -100..100 each. Also keeps the STM32's command watchdog fed."""
        speed = max(-100, min(100, int(round(speed))))
        steering = max(-100, min(100, int(round(steering))))
        self.bus.write_data(self.id, ct.TABLE_DESIRED_SPEED, struct.pack('<bb', speed, steering))

    def set_speed_limit(self, percent):
        self.bus.write_data(self.id, ct.TABLE_SPEED_LIMIT, bytes([max(0, min(100, int(percent)))]))

    def urc_event(self, state):
        """A web URC's mission state (URC_STATE_*), which the STM32 can't see for itself."""
        self.bus.write_data(self.id, ct.TABLE_URC_EVENT, bytes([state]))

    # -- the URC mailbox --

    def receive_urc(self, waiting=None):
        """Read what the URC sent; returns complete JSON packets (dicts)."""
        if waiting is None:
            waiting = self.state.urc_rx_count if self.state else 0
        packets = []
        guard = 0
        while waiting > 0 and guard < 40:
            guard += 1
            n = min(waiting, ct.MAILBOX_CHUNK)
            data = self.bus.read_data(self.id, ct.URC_RX, n + 1)
            count = data[0]
            if count == 0:
                break
            self.rx_buffer += data[1:1 + count]
            waiting -= count
        while b'\n' in self.rx_buffer:
            line, self.rx_buffer = self.rx_buffer.split(b'\n', 1)
            line = line.strip()
            if not line:
                continue
            try:
                packet = json.loads(line)
            except ValueError:
                self.lines_dropped += 1
                continue
            packets.append(packet)
        if len(self.rx_buffer) > 8192:
            self.rx_buffer = b''
        return packets

    def send_urc(self, packet):
        """One packet to the URC, as a JSON line through the mailbox. Puts "to" first if it
        has one, so the bridge finds it cheaply."""
        if 'to' in packet:
            packet = dict({'to': packet['to']}, **{k: v for k, v in packet.items() if k != 'to'})
        line = (json.dumps(packet, separators=(',', ':')) + '\n').encode()
        for i in range(0, len(line), ct.MAILBOX_CHUNK):
            self.bus.write_data(self.id, ct.URC_TX, line[i:i + ct.MAILBOX_CHUNK])


def encoder_delta(new, old):
    """Counts moved between two raw encoder readings (TIM5 wraps at 2**31)."""
    d = (new - old) % ENCODER_MODULO
    return d - ENCODER_MODULO if d >= ENCODER_MODULO // 2 else d


def restarted(time_ms, last_ms, elapsed_s):
    """Has the board started again between two readings `elapsed_s` apart? Its clock, which counts
    from when it started, has then gone back, or on by less than the time that passed."""
    ran_ms = (time_ms - last_ms) % TICKS_MODULO
    return ran_ms >= TICKS_MODULO // 2 or ran_ms < elapsed_s * 990 - 1000
