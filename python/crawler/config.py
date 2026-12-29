"""Crawler's numbers: what the shared layers plan with, and what the motion model needs.

Values marked GUESS need measuring on the robot (the Drive test mission is for the speed and
encoder ones; README.md lists how to check each).
"""

from dataclasses import dataclass

from autonomy.robot import RobotProfile

PROFILE = RobotProfile(
    name='CRAWLER',
    length=0.495,             # measured 2026-12-24: the front of the tyres to the back of the GPS box, m
    width=0.25,               # measured 2026-12-26: over the front tyres (245 mm at the back)
    front_offset=0.386,       # measured 2026-12-24: the pose is the rear axle's centre; the bumper is this far ahead
                              # (the front tyres stick out 12 mm further)
    turn_radius=0.44,         # measured 2026-12-26 at the rear axle: 0.44 m right, 0.43 left (the larger)
    cruise_speed=0.9,         # slow but sure-footed gearing
    search_speed=0.5,
    approach_speed=0.35,
    touch_speed=0.12,
    reverse_speed=0.35,
    arrive_radius=1.5,        # GPS is good to about 3 m
    camera_ahead=0.218,       # the OAK-D, ahead of the rear axle (as CrawlerConfig's, below)
    camera_min_range=0.45,
    camera_fov=70.0,          # OAK-D Lite colour camera, horizontal (about 69 degrees)
    camera_range=8.0,
    touch_range=None,         # the VL6180X can't tell touching from 5 mm away (FRONT_READINGS below)...
    touch_from=0.05,          # ...so measure the gap from here, and drive it by the encoder
    touch_press=0.01,         # GUESS: this much past the measured contact
    touch_close_speed=0.03,   # the motor can crawl slower than 10 mm/s
    motor_stalls=False,       # it spins the tyres first (Jon)
    bumper_min_range=0.015,
    slow_range=1.6,
    stop_range=0.08,
    rear_stop_range=0.25,
    stall_seconds=2.5,
    top_speed=4.0,
    # Cautious, to be raised by testing: the chassis alone climbs 60 and sidehills at 45 (Jon).
    max_climb=30.0,
    max_lean=20.0,
    # The electronics' pack, a 2S LiPo (8.4 V full): 3.5 and 3.3 V a cell, with the Pi and OAK-D drawing on it.
    battery_low=7.0,
    battery_critical=6.6,
    idle_reminder=1200.0,
)


# The front VL6180X, 5 mm deep in the bumper: (gap from the bumper, its reading), mm. Measured
# 2026-12-21 with flat white card. GUESS for a cone, which is orange, curved and leans away.
FRONT_READINGS = ((0, 22), (5, 22), (10, 27), (20, 31), (50, 62), (100, 113), (150, 159))


def front_reading(gap_mm):
    """What the front sensor reads at a gap from the bumper (for the simulator)."""
    return _interpolate(FRONT_READINGS, gap_mm)


def front_gap(reading_mm):
    """The gap from the bumper for a front sensor reading: 0 for any too close to tell."""
    if reading_mm <= FRONT_READINGS[0][1]:
        return 0.0
    return _interpolate([(r, g) for g, r in FRONT_READINGS[1:]], reading_mm)


def _interpolate(points, x):
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        if x <= x1:
            break
    return y0 + (y1 - y0) * (x - x0) / (x1 - x0)        # past the end, on along the last piece


@dataclass
class CrawlerConfig:
    # Encoder counts (x4 quadrature) per metre driven: the encoder (Pololu 4761, a 6-pole magnet) gives
    # 12 a motor turn, and the gearing is about 40:1. Measured 2026-12-26: 1365 pushed by hand along a
    # 72" ruler, but 1390 driving itself ("Drive 3 m", three times, by tape). "Drive 5 m" outdoors checks it.
    counts_per_metre: float = 1390.0
    encoder_sign: int = 1               # measured 2026-12-26, by hand and under power: forward counts up
    imu_yaw_sign: int = 1               # measured 2026-12-21, chip side up: RVC yaw grows clockwise (upside down: -1)
    # Measured by hand on the robot, 2026-12-23: chip side up, its X pointing left and its Y back.
    imu_pitch_sign: int = -1            # so that + is nose up (nose up read -31)
    imu_roll_sign: int = -1             # so that + is right side down (left side up read -38)
    # What it reads (signs applied) with the robot truly level: taken off every reading. 0: it agreed
    # with a phone level on its pole within about 0.6 degrees (2026-12-23).
    imu_pitch_level: float = 0.0
    imu_roll_level: float = 0.0
    steering_sign: int = -1             # measured 2026-12-26: +100 (2000 us) turns the front tyres left
    # -100..100 units added to every steering command: + is left. By RC on a smooth floor 3 was straight (2026-12-26),
    # but driving itself on concrete it needed 6 ("Drive 5 m", 2026-12-28); at 3 it settled a few degrees to the right.
    steering_trim: float = 6.0
    max_steering: float = 100.0         # the most steering the servo should be asked for
    # Motor: Spektrum Firma 2-in-1, 2300 KV, on 3S (11.1 V), geared about 40:1: about 4 m/s flat out.
    # (throttle percent, m/s), the first where the motor starts. Measured on the stand 2026-12-26, no load, squeezing the
    # trigger slowly; reverse is the same. Gentle up to about 35%, then steep. Reverse works at once (no brake first).
    throttle_curve: tuple = ((7.5, 0.0), (10.0, 0.06), (20.0, 0.19), (30.0, 0.33), (35.0, 0.40), (40.0, 0.69),
                             (50.0, 1.30), (60.0, 1.95), (70.0, 2.53), (100.0, 4.0))
    speed_gain: float = 30.0            # throttle percent per m/s of speed error (integral, per s)
    max_throttle: float = 50.0          # never ask for more than this (percent): about 1.3 m/s, if the encoder fails
    throttle_slew: float = 150.0        # percent per second
    heading_gain: float = 2.2           # steering units per degree of heading error
    heading_integral: float = 1.7       # ...and this many more per degree and metre driven, for going straight
    max_straight: float = 15.0          # the most of those (units)
    front_ahead: float = 0.386          # measured 2026-12-24: the bumper's face, ahead of the rear axle (m)
    rear_behind: float = 0.09           # estimated 2026-12-24 (check it once fitted): the centre rear VL53L1X, behind the rear axle (m)
    rear_offsets: tuple = (0.029, 0.0, 0.029)   # CAD: each one this far ahead of the centre one (m); the
                                        # sides are also 12.5 mm off the centreline, too little to matter
    camera_ahead: float = 0.218         # measured 2026-12-24: the OAK-D's front, ahead of the rear axle (m)
    camera_height: float = 0.197        # measured 2026-12-23, at rest: the OAK-D's lens above the ground (m)
    # Its pitch on the robot (degrees, + up): 1.6 up on the kitchen floor by a phone level and by the
    # grout lines in its picture, with the IMU reading 0.4 nose up (2026-12-23).
    camera_tilt: float = 1.2
    # Its depth lenses have moved since it was calibrated: uncorrected, a wall 2.76 m away read 3.47.
    # Set so that it reads right (2026-12-23). 0 once the camera is recalibrated.
    camera_stereo_yaw: float = 0.304
    camera_y_down: bool = False         # DepthAI v2 reports y up (python3 -m crawler.oak checks it)
    camera_view: str = 'crop'           # the detector's preview: 'crop' (~40 deg) or 'full' (~69 deg)
    # At USB 3 speed its radio noise stops the Pi joining any 2.4 GHz WiFi (2026-12-28: 0 of 6 tries with it
    # on, 2 of 2 with it off). USB 2 carries the video, depth and cones just as fast, about 15 ms later.
    camera_usb2: bool = True
    # Whether the main board has the battery's divider, R1 (10K) and R2 (5K). Not fitted yet (2026-12-29): the
    # STM32's pin floats, and what it reads is noise. Set this to True once they are.
    battery_sensed: bool = False
    # The electronics battery read lower than this is a fault in the reading, not a flat pack: the Pi
    # couldn't be running on it (it read 1.3 V when first tried, 2026-12-29).
    battery_min: float = 4.0
    camera_record: bool = True          # the camera can record video and depth (Record RC does)
    obstacle_step: float = 0.10         # m: a ledge this high is in the way (the chassis can climb more)
    obstacle_slope: float = 33.0        # degrees: ground steeper than this is too. Over max_climb, so noise
                                        # doesn't make an obstacle of a hill it may just climb
    cone_height: float = 0.46           # RoboMagellan cones: 18 inches
    front_max_m: float = 0.19           # VL6180X: readings at or above this mean nothing there
    rear_max_m: float = 1.3             # VL53L1X short mode
    rear_bearings: tuple = (-135.0, 180.0, 135.0)   # CAD: left, centre, right; the sides 45 degrees off straight back
    # The STM32 (its UART1, J19 on Crawler's board), through a CP2102 USB adapter. The adapter is
    # clean at 921600 baud both ways and garbles 1 Mbaud, so that's the link's speed.
    bus_port: str = '/dev/serial/by-id/usb-Silicon_Labs_CP2102_USB_to_UART_Bridge_Controller_0001-if00-port0'
    # The Adafruit Ultimate GPS, on a CH340N adapter. It has no serial number: only one CH340 on the robot
    gps_port: str = '/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0'
    gps_baud: int = 57600               # it starts at 9600; gps.py sets this and the rate
    gps_hz: int = 10                    # the most it can do


CONFIG = CrawlerConfig()
