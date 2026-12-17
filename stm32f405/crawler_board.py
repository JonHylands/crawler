#
#   CrawlerBoard: the STM32's control loop, with its devices passed in
#
#   main.py builds the real hardware and runs this. The simulator (python/crawler/sim.py) runs
#   this same file against simulated devices, so the mode logic, the control table and the
#   mailbox it tests are the firmware's own.
#
#   The STM32 decides the mode by itself (safety.decide_mode), so stopping never depends on the Pi:
#     RC          no mission: the receiver drives
#     STOPPED     mission paused, URC link lost, or the Pi's commands stale
#     AUTONOMOUS  mission running and the Pi's commands fresh
#   Losing the URC link while running latches PAUSED: the URC has to say go again.
#
#   Devices (any object with these):
#     encoder          value() -> raw count
#     *_decoder        signal() -> receiver pulse us, 0 for none
#     *_servo          position(us)
#     imu              update(); age_ms(); pitch_centi, roll_centi, yaw_centi; pitch, roll, yaw
#     front_range      update(); age_ms(); distance (mm or None); working
#     back_ranges      three like front_range
#     read_battery     () -> decivolts (0: not measured)
#

import struct
import time

from control_table import *
from safety import decide_mode, outputs
from util import Metro


class CrawlerBoard:

    CYCLE_MS = 20

    def __init__(self, urc, device, encoder, steering_decoder, motor_decoder, steering_servo, motor_servo,
                 imu, front_range, back_ranges, read_battery=None):
        self.urc = urc
        self.device = device
        device.on_write = self.table_written
        self.encoder = encoder
        self.steering_decoder = steering_decoder
        self.motor_decoder = motor_decoder
        self.steering_servo = steering_servo
        self.motor_servo = motor_servo
        self.imu = imu
        self.front_range = front_range
        self.back_ranges = back_ranges
        self.read_battery = read_battery
        self.last_command_ms = None
        self.sequence = 0
        self.voltage_dv = 0
        self.mode = MODE_RC
        self.steering_servo.position(1500)
        self.motor_servo.position(1500)

    def table_written(self, start, length):
        end = start + length
        # A write that touches the speed or steering is the Pi's command: it counts as fresh.
        if start <= TABLE_DESIRED_STEERING and end > TABLE_DESIRED_SPEED:
            self.last_command_ms = time.ticks_ms()
        if start <= TABLE_URC_EVENT < end:
            state = self.device.table[TABLE_URC_EVENT]
            if state in (URC_STATE_IDLE, URC_STATE_PAUSED, URC_STATE_GO):
                self.urc.set_state(state, 'web URC (from the Pi)')

    def command_fresh(self):
        if self.last_command_ms is None:
            return False
        timeout = self.device.table[TABLE_COMMAND_TIMEOUT_MS] * 10
        return time.ticks_diff(time.ticks_ms(), self.last_command_ms) < timeout

    def service(self):
        """The links: called between every slow step, so the Pi never waits long."""
        self.urc.update()
        self.device.update()

    def control_cycle(self):
        self.imu.update()
        self.service()
        self.front_range.update()
        self.service()
        for sensor in self.back_ranges:
            sensor.update()
            self.service()

        table = self.device.table
        link_ok = self.urc.link_ok(table[TABLE_LINK_TIMEOUT_S])
        if not link_ok and self.urc.state == URC_STATE_GO:
            self.urc.set_state(URC_STATE_PAUSED, 'URC link lost')
        fresh = self.command_fresh()
        self.mode = decide_mode(self.urc.state, fresh, link_ok)
        speed, steering = struct.unpack_from('<bb', table, TABLE_DESIRED_SPEED)
        if self.mode != MODE_AUTONOMOUS:
            # A stale command must never come back to life when the mode returns to AUTONOMOUS.
            table[TABLE_DESIRED_SPEED] = 0
            table[TABLE_DESIRED_STEERING] = 0
        rc_throttle = self.motor_decoder.signal()
        rc_steering = self.steering_decoder.signal()
        throttle_us, steering_us = outputs(self.mode, speed, steering, table[TABLE_SPEED_LIMIT],
                                           rc_throttle, rc_steering)
        self.motor_servo.position(throttle_us)
        self.steering_servo.position(steering_us)
        self.update_table(link_ok, fresh, rc_throttle, rc_steering, throttle_us, steering_us)

    def update_table(self, link_ok, fresh, rc_throttle, rc_steering, throttle_us, steering_us):
        table = self.device.table
        self.sequence = (self.sequence + 1) & 0xFFFF
        imu_age = self.imu.age_ms()
        front_age = self.front_range.age_ms()
        flags = 0
        if imu_age is not None and imu_age < 100:
            flags |= FLAG_IMU_OK
        if front_age is not None and front_age < 200:
            flags |= FLAG_FRONT_RANGE_OK
        if all(s.working and s.distance is not None for s in self.back_ranges):
            flags |= FLAG_BACK_RANGES_OK
        if link_ok:
            flags |= FLAG_URC_LINK_OK
        if fresh:
            flags |= FLAG_COMMAND_FRESH
        if rc_throttle and rc_steering:
            flags |= FLAG_RC_SIGNAL
        if self.urc.hello_seen:
            flags |= FLAG_HELLO_SEEN

        def mm(sensor):
            return NO_RANGE if sensor.distance is None else max(0, min(sensor.distance, NO_RANGE - 1))

        def age(value):
            return 255 if value is None or value > 255 else max(0, value)

        struct.pack_into('<hhhHHHHLB', table, TABLE_IMU_PITCH,
                         self.imu.pitch_centi, self.imu.roll_centi, self.imu.yaw_centi,
                         mm(self.front_range), mm(self.back_ranges[0]), mm(self.back_ranges[1]),
                         mm(self.back_ranges[2]), self.encoder.value() & 0xFFFFFFFF, self.mode)
        table[TABLE_VOLTAGE] = self.voltage_dv
        struct.pack_into('<HHLHBBHBBHH', table, TABLE_RC_STEERING_US,
                         rc_steering, rc_throttle, time.ticks_ms() & 0xFFFFFFFF, self.sequence, flags,
                         self.urc.state, min(self.urc.to_pi.count, 0xFFFF), age(imu_age), age(front_age),
                         steering_us, throttle_us)

    def status_line(self):
        return '{} urc={} pitch={:.1f} roll={:.1f} yaw={:.1f} front={} back={} enc={} lines={} dropped={} bus_errors={}'.format(
            MODE_NAMES[self.mode], self.urc.state, self.imu.pitch, self.imu.roll, self.imu.yaw,
            self.front_range.distance, [s.distance for s in self.back_ranges], self.encoder.value(),
            self.urc.lines_in, self.urc.lines_dropped, self.device.errors)

    def run(self):
        cycle_metro = Metro(self.CYCLE_MS)
        battery_metro = Metro(1000)
        print_metro = Metro(2000)
        while True:
            self.service()
            if cycle_metro.check():
                self.control_cycle()
            if battery_metro.check() and self.read_battery is not None:
                self.voltage_dv = self.read_battery()
            if print_metro.check():
                print(self.status_line())

    def stop_outputs(self):
        self.motor_servo.position(1500)
        self.steering_servo.position(1500)
