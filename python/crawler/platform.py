"""Crawler as an autonomy Platform: the STM32 (sensors, motors, the URC mailbox), the GPS, the
OAK-D, and the web URC.

Every part is passed in, so the simulator gives the same class simulated parts (sim.py):
the STM32 link is real Bioloid packets either way.
"""

import dataclasses
import math
import queue
import time

from autonomy.engine import Intent
from autonomy.geometry import heading_difference, wrap180, wrap360
from autonomy.log import log
from autonomy.robot import Platform
from autonomy.world import Sensors, RangeReading

from . import control_table as ct
from .bioloid import BusError
from .config import PROFILE, CONFIG, front_gap
from .motion import AckermannModel
from .stm32 import encoder_delta, restarted

# The car from above, for the run viewer's map (mm): the pose's point is the rear axle.
WHEELBASE_MM = 339                  # measured 2026-12-24 (Meus Racing links on the Capra; stock: 313)
TYRE_LOCK_DEG = 50                  # where the front tyres point at full steering (Jon's pictures, 2026-12-26)
MAX_STEER_DEG = 37                  # ...and what it turns like, from the circles it drove (37 to 38 fits the tape): with
                                    # every wheel locked together, the front tyres slide outwards

WEB_STATES = {'MISSION-STARTED': ct.URC_STATE_PAUSED, 'MISSION-ENDED': ct.URC_STATE_IDLE,
              'SHUTDOWN': ct.URC_STATE_IDLE}


def pulse_percent(us):
    """A servo pulse (us) as -100..100, or None for no pulse."""
    return round((us - 1500) / 5.0, 1) if us else None


class CrawlerPlatform(Platform):

    LOST_S = 2.0                      # no word from the STM32 for this long: pause the mission

    IMU_LOST_S = 0.5                  # no IMU for this long, with the STM32 answering: pause the mission

    profile = PROFILE

    def __init__(self, board, gps=None, perception=None, web=None, config=CONFIG, clock=time.monotonic):
        self.board = board
        self.gps = gps
        self.perception = perception
        self.web = web                    # a URCWebServer, or None
        self.c = config
        self.clock = clock
        self.motion = AckermannModel(config)
        self.web_packets = queue.SimpleQueue()   # filled on the web server's thread
        self.last_state = None
        self.last_encoder = None
        self.odometer = 0.0
        self.speed = 0.0
        self.last_time_ms = None
        self.board_restarted = False      # found on this tick
        self.last_yaw = None              # the IMU's own, + clockwise
        self.yaw_shift = 0.0              # added to it, so a restart doesn't turn the robot
        self.yaw_unsure = False           # restarted: is the next yaw in the old frame or a new one?
        self.last_command_t = None
        self.bus_failures = 0
        self.last_heard = clock()         # when the STM32 last answered
        self.missing = {}                 # sensor flag -> when the STM32 first said it had no readings from it
        self.battery_fault = False        # the battery's reading makes no sense (logged once)
        self.board_event = None           # a mission state the STM32 hasn't been told yet
        self.sim_log = None               # the simulator's truth, for the cycle log (sim.py sets it)
        if web is not None:
            web.on_packet = self.web_packets.put
        fov = getattr(perception, 'detect_fov', None)
        if fov:
            # The world model must know what the detector can see, or it counts cones just
            # outside its view as missing.
            self.profile = dataclasses.replace(self.profile, camera_fov=round(fov, 1))
            log('Cone detector: {:.0f} degrees wide'.format(fov), 'Crawler')

    # -- reading --

    def read(self):
        t = self.clock()
        state = self.board.read_state()
        self.board_restarted = False
        if state is None:
            self.bus_failures += 1
            state = self.last_state
            if state is None:
                return Sensors(t, mode='STOPPED')
            mode = 'STOPPED'              # no word from the STM32: assume the worst
        else:
            mode = state.mode_name
            now = self.clock()
            self.board_restarted = self.last_time_ms is not None and restarted(
                state.time_ms, self.last_time_ms, now - self.last_heard)
            if self.board_restarted:
                self.after_restart(state)
            self.update_odometry(state)
            self.last_heard = now
            self.check_sensors(state, now)
            if self.board_event is not None:      # before any command makes it think all is well
                self.tell_board(self.board_event)
        self.last_state = state
        pitch = roll = 0.0                # (without the IMU it can't watch its tilt)
        if state.flag(ct.FLAG_IMU_OK):
            pitch = self.c.imu_pitch_sign * state.pitch - self.c.imu_pitch_level
            roll = self.c.imu_roll_sign * state.roll - self.c.imu_roll_level
        ranges = self.ranges(state)
        detections, sectors = ([], [])
        if self.perception is not None:
            detections, sectors = self.perception.read(t, pitch, roll)
            for s in sectors:
                s.ahead = self.c.camera_ahead
        fix = self.gps.poll() if self.gps is not None else None
        yaw = self.heading(state.yaw) if state.flag(ct.FLAG_IMU_OK) else None
        return Sensors(t, mode, yaw, pitch, roll, self.odometer, self.speed,
                       ranges + sectors, detections, fix, self.battery(state.voltage), self.steering(state))

    def battery(self, volts):
        """The electronics battery's volts, or None if it isn't measured or can't be right."""
        if not self.c.battery_sensed:
            return None
        fault = 0 < volts < self.c.battery_min
        if fault and not self.battery_fault:
            log('The battery reads {:.1f} V, which can\'t be right: ignored'.format(volts), 'Crawler')
        self.battery_fault = fault
        return volts if volts and not fault else None

    def check_sensors(self, state, now):
        for flag in (ct.FLAG_IMU_OK, ct.FLAG_FRONT_RANGE_OK):
            if state.flag(flag):
                self.missing.pop(flag, None)
            else:
                self.missing.setdefault(flag, now)

    def after_restart(self, state):
        """The STM32 lost power, or reset, and is running again: its encoder count starts from 0, and so
        does the IMU's yaw if it lost power too. Carry on from the last ones, so the robot doesn't seem
        to jump. What it did while the board was off isn't known: the GPS puts that right in time."""
        log('The STM32 has restarted: the position goes on from where it was', 'Crawler')
        if abs(encoder_delta(state.encoder, 0)) < abs(encoder_delta(state.encoder, self.last_encoder)):
            self.last_encoder = 0             # (what it has counted since it started still counts)
        self.last_time_ms = None              # no speed from this one
        self.speed = 0.0
        self.yaw_unsure = True
        # It comes back with no mission, so the transmitter would drive: a mission is on, so hold it.
        if self.last_state.urc_state != ct.URC_STATE_IDLE and self.board_event is None:
            self.board_event = ct.URC_STATE_PAUSED

    def heading(self, yaw):
        """The IMU's yaw as compass degrees, in one frame for the whole run."""
        yaw = self.c.imu_yaw_sign * yaw
        if self.yaw_unsure:
            self.yaw_unsure = False
            # Nearer 0 than where it was: the IMU has started again too, from 0.
            if self.last_yaw is not None and abs(wrap180(yaw)) < abs(heading_difference(yaw, self.last_yaw)):
                self.yaw_shift += self.last_yaw
        self.last_yaw = yaw
        return wrap360(yaw + self.yaw_shift)

    def update_odometry(self, state):
        if self.last_encoder is not None:
            counts = encoder_delta(state.encoder, self.last_encoder) * self.c.encoder_sign
            metres = counts / self.c.counts_per_metre
            # All four wheels are locked together, so in a turn they scrub, and the motor turns more than the
            # rear axle travels: 22 to 27% more at full lock on a hard floor (measured 2026-12-26). The cosine
            # fits that within 4%; other ground may differ.
            self.odometer += metres * math.cos(math.radians(self.steering(state) * MAX_STEER_DEG))
            dt_ms = (state.time_ms - self.last_time_ms) % (1 << 30) if self.last_time_ms is not None else 0
            if dt_ms > 0:
                instant = metres / (dt_ms / 1000.0)
                self.speed += (instant - self.speed) * 0.5
        self.last_encoder = state.encoder
        self.last_time_ms = state.time_ms

    def ranges(self, state):
        c = self.c
        readings = []
        front = state.front_mm / 1000.0
        valid = state.flag(ct.FLAG_FRONT_RANGE_OK) and state.front_mm != ct.NO_RANGE and front < c.front_max_m
        # Whole mm, as the cycle log keeps it: a replay must see what the brain saw.
        readings.append(RangeReading('front', 0.0, round(front_gap(state.front_mm)) / 1000.0 if valid else None, c.front_max_m, 25.0, 'bumper',
                                     self.c.front_ahead))
        names = ('back left', 'back', 'back right')
        for name, bearing, forward, mm in zip(names, c.rear_bearings, c.rear_offsets, state.back_mm):
            m = mm / 1000.0
            ok = mm != ct.NO_RANGE and 0 < m < c.rear_max_m
            readings.append(RangeReading(name, bearing, m if ok else None, c.rear_max_m, 27.0, 'tof',
                                         round(forward - c.rear_behind, 4)))
        return readings

    def steering(self, state):
        """-1..1, + right: what was asked for, or by RC what the servo was sent."""
        if state.mode != ct.MODE_RC:
            return self.motion.steer_fraction()
        percent = pulse_percent(state.steering_out_us)
        return 0.0 if percent is None else self.c.steering_sign * percent / 100.0

    # -- the link to the STM32 --

    def trouble(self):
        if self.board_restarted:
            return 'The STM32 restarted'
        quiet = self.clock() - self.last_heard
        if quiet > self.LOST_S:
            return 'Nothing from the STM32 for {:.1f} s'.format(quiet)
        # Timed by what the STM32 has said, so a gap in the link doesn't count against the IMU.
        if self.last_heard - self.missing.get(ct.FLAG_IMU_OK, self.last_heard) > self.IMU_LOST_S:
            return 'Nothing from the IMU'
        return None

    def not_ready(self):
        """Without the IMU it can't tell its heading or its tilt, and without the front sensor it can't
        feel a cone. Both can be dead after a cold start until the electronics are switched off and on."""
        if self.last_state is None:
            return 'Nothing from the STM32'
        dead = [name for flag, name in ((ct.FLAG_IMU_OK, 'the IMU'), (ct.FLAG_FRONT_RANGE_OK, 'the front sensor'))
                if flag in self.missing]
        if dead:
            return 'Nothing from {} (try switching the electronics off and on)'.format(' or '.join(dead))
        return None

    def hold(self):
        self.tell_board(ct.URC_STATE_PAUSED)

    def tell_board(self, state):
        """The mission's state, for the STM32. If it can't be told now, it is when it's next heard."""
        self.board_event = state
        try:
            self.board.urc_event(state)
            self.board_event = None
        except BusError as ex:
            self.bus_failed('Telling the STM32 the mission state', ex)

    def bus_failed(self, what, ex):
        self.bus_failures += 1
        if getattr(ex, 'code', None) != BusError.PORT:      # (the bus has logged that, once)
            log('{} failed: {}'.format(what, ex), 'Crawler')

    # -- driving --

    def drive_by_hand(self):
        """The STM32 passes the receiver through only when no mission is on, so turn the URC's "go"
        into that. Never its "paused": a pause must stop the robot whoever is driving."""
        state = self.last_state
        if state.urc_state == ct.URC_STATE_GO:
            self.tell_board(ct.URC_STATE_IDLE)
        return state.flag(ct.FLAG_RC_SIGNAL)

    def command(self, intent, sensors, heading=None):
        """heading: the estimated heading the intent's heading is relative to (the IMU's if None)."""
        t = self.clock()
        dt = 0.05 if self.last_command_t is None else max(0.0, t - self.last_command_t)
        self.last_command_t = t
        if heading is None:
            heading = sensors.yaw if sensors.yaw is not None else 0.0
        if sensors.mode != 'AUTONOMOUS':
            self.motion.reset()
            throttle, steering = 0.0, 0.0
        else:
            throttle, steering = self.motion.command(intent, heading, sensors.speed, dt)
        try:
            self.board.command(throttle, steering)
        except Exception as ex:
            self.bus_failed('Command', ex)

    def stop(self):
        self.motion.reset()
        try:
            self.board.command(0, 0)
        except Exception:
            pass

    # -- the URC --

    def urc_packets(self):
        packets = []
        try:
            packets = self.board.receive_urc()
        except Exception as ex:
            self.bus_failed('URC mailbox read', ex)
        while True:
            try:
                packets.append(self.web_packets.get_nowait())
            except queue.Empty:
                break
        return packets

    def mission_event(self, packet):
        """A packet from the controlling URC that changes the mission state. The STM32 reads
        the handheld's for itself; a web URC's never pass it, so tell it."""
        urc = packet.get('urc') or ''
        if not urc.startswith('web-'):
            return
        kind = packet.get('type')
        state = WEB_STATES.get(kind)
        if kind == 'MISSION-STATUS':
            state = ct.URC_STATE_PAUSED if packet.get('paused', True) else ct.URC_STATE_GO
        if state is not None:
            self.tell_board(state)

    def send_urc(self, packet):
        to = packet.get('to') or ''
        if not to.startswith('web-'):
            try:
                self.board.send_urc(packet)
            except Exception as ex:
                self.bus_failed('URC send', ex)
        if self.web is not None:
            self.web.send(packet)

    def start_recording(self, base, run_id):
        if hasattr(self.perception, 'start_recording'):
            self.perception.start_recording(base + '.oak', run_id)

    def stop_recording(self):
        if hasattr(self.perception, 'stop_recording'):
            self.perception.stop_recording()

    def close(self):
        self.stop()
        for part in (self.gps, self.perception):
            if part is not None and hasattr(part, 'close'):
                part.close()
        if self.web is not None:
            self.web.close()

    # -- the cycle log --

    def log_header(self):
        p = self.profile
        header = {'body': {'kind': 'car', 'length': int(p.length * 1000), 'width': int(p.width * 1000),
                           'front': int(p.front_offset * 1000), 'wheelbase': WHEELBASE_MM,
                           'max_steer': TYRE_LOCK_DEG},
                  'config': dataclasses.asdict(self.c)}   # every setting the run used
        if self.sim_log is not None:
            header['sim'] = self.sim_log.header()
        return header

    def log_lanes(self):
        return [{'key': 'thr', 'title': 'throttle %', 'lo': -100, 'hi': 100, 'zero': True}]

    def log_cycle(self):
        """What the ESC and the servo were sent, and the RC sticks (null: not heard), in percent."""
        s = self.last_state
        record = {'thr': pulse_percent(s.throttle_out_us), 'str': pulse_percent(s.steering_out_us),
                  'rc_thr': pulse_percent(s.rc_throttle_us), 'rc_str': pulse_percent(s.rc_steering_us)}
        if self.sim_log is not None:
            record.update(self.sim_log.cycle())
        return record
