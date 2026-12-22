"""Pose estimate: dead reckoning, corrected by GPS.

A deliberately small first version, dependency-free and deterministic (a pure function of
the Sensors it's given, so it replays from logs):

- **Local** pose: odometer distance along the IMU heading. Smooth; it drives steering.
- **Heading** = IMU yaw + an offset. The offset starts from the mission's start heading (or
  0, trusting the IMU's own north) and is learned from GPS course over ground while driving
  straight, which also corrects slow IMU drift.
- **Global** pose = local + a correction, which GPS fixes pull in with a Kalman gain per
  axis. Fixes that disagree too much with the prediction are rejected (multipath jumps).

The design calls for a UKF (FilterPy) carrying x, y, heading, speed, gyro bias and encoder
scale. This class has the same inputs and outputs (pose plus sigmas), so it can be swapped
for one without touching anything above it.
"""

import math

from .geometry import Pose, LocalFrame, offset, heading_difference, wrap360


class PoseEstimator:

    GPS_SIGMA_M = 3.0             # Adafruit Ultimate GPS, typical
    DRIFT_PER_M = 0.03            # dead-reckoning position growth, sigma per metre
    GPS_INTERVAL_S = 0.2          # fixes closer together than this share their errors: each counts for less
    GATE_SIGMAS = 3.5
    GATE_MIN_M = 6.0
    COG_MIN_SPEED = 0.4           # m/s: below this, course over ground is noise
    COG_MAX_STEER = 0.12          # |steering| under this counts as driving straight
    COG_GAIN = 0.15               # how fast the heading offset follows course over ground
    HEADING_DRIFT_PER_S = 0.02    # degrees, sigma growth

    def __init__(self, frame=None, start=None, start_heading=None):
        self.frame = frame                      # LocalFrame, or None until the first fix
        self.local = Pose(*(start or (0.0, 0.0)), 0.0)
        self.correction = [0.0, 0.0]
        self.variance = 0.0 if start is not None else 25.0
        self.heading_offset = None        # heading = IMU yaw + this; set on the first yaw
        self.heading_sigma = 5.0 if start_heading is not None else 45.0
        self.start_heading = start_heading
        self.last_odometer = None
        self.last_t = None
        self.straight_fixes = 0.0
        self.last_fix_t = None
        self.rejected = 0
        self.accepted = 0
        self.last_fix = None

    def heading_from_yaw(self, yaw):
        if yaw is None:
            return self.local.heading
        if self.heading_offset is None:
            # The robot faces the start heading now; with none, trust the IMU's own frame until
            # GPS course over ground says otherwise.
            self.heading_offset = 0.0 if self.start_heading is None else wrap360(self.start_heading - yaw)
        return wrap360(yaw + self.heading_offset)

    def update(self, sensors):
        t = sensors.t
        dt = 0.0 if self.last_t is None else max(0.0, t - self.last_t)
        self.last_t = t
        heading = self.heading_from_yaw(sensors.yaw)
        if self.last_odometer is None:
            self.last_odometer = sensors.odometer
        moved = sensors.odometer - self.last_odometer
        self.last_odometer = sensors.odometer
        moved *= math.cos(math.radians(sensors.pitch))      # along the slope -> across the map
        # Half the move along the old heading and half along the new: fewer corner-cutting errors.
        mid = self.local.heading + heading_difference(heading, self.local.heading) / 2
        self.local.x, self.local.y = offset(self.local.x, self.local.y, mid, moved)
        self.local.heading = heading
        self.variance += (self.DRIFT_PER_M * abs(moved)) ** 2 + 1e-4 * dt
        self.heading_sigma = min(90.0, self.heading_sigma + self.HEADING_DRIFT_PER_S * dt)
        if sensors.gps is not None and sensors.gps.quality > 0:
            self.gps_update(sensors, heading)
        return self.pose()

    def undo(self, dx, dy):
        """The wheels were spinning: the robot didn't really move this far."""
        self.local.x -= dx
        self.local.y -= dy

    def gps_update(self, sensors, heading):
        fix = sensors.gps
        self.last_fix = fix
        # How much this fix counts: 1 at 5 Hz or slower, a half at 10 Hz.
        weight = 1.0
        if self.last_fix_t is not None:
            weight = min(1.0, max(0.0, fix.t - self.last_fix_t) / self.GPS_INTERVAL_S)
        self.last_fix_t = fix.t
        if self.frame is None:
            # The first fix sets the world origin where the robot is now.
            self.frame = LocalFrame(fix.lat, fix.lon)
            self.correction = [-self.local.x, -self.local.y]
            self.variance = self.GPS_SIGMA_M ** 2
            return
        gx, gy = self.frame.to_local(fix.lat, fix.lon)
        px, py = self.local.x + self.correction[0], self.local.y + self.correction[1]
        r = (self.GPS_SIGMA_M * max(1.0, fix.hdop)) ** 2
        innovation = math.hypot(gx - px, gy - py)
        gate = max(self.GATE_MIN_M, self.GATE_SIGMAS * math.sqrt(self.variance + r))
        if innovation > gate:
            self.rejected += 1
            return
        self.accepted += 1
        gain = weight * self.variance / (weight * self.variance + r)
        self.correction[0] += gain * (gx - px)
        self.correction[1] += gain * (gy - py)
        self.variance *= (1 - gain)
        # Course over ground aligns the heading while driving straight.
        if (fix.course is not None and fix.speed is not None and fix.speed > self.COG_MIN_SPEED
                and abs(sensors.steering) < self.COG_MAX_STEER and sensors.speed > self.COG_MIN_SPEED):
            self.straight_fixes += weight
            if self.straight_fixes >= 3 and sensors.yaw is not None:
                error = heading_difference(fix.course, heading)
                if abs(error) < 60 or self.heading_sigma > 30:
                    gain = self.COG_GAIN if self.heading_sigma < 30 else 0.5
                    gain = 1 - (1 - gain) ** weight
                    self.heading_offset = wrap360(self.heading_offset + gain * error)
                    self.heading_sigma = max(2.0, self.heading_sigma * (1 - gain))
        else:
            self.straight_fixes = 0.0

    def pose(self):
        return Pose(self.local.x + self.correction[0], self.local.y + self.correction[1], self.local.heading)

    def position_sigma(self):
        return math.sqrt(self.variance)

    def summary(self):
        return {'correction': [round(c, 2) for c in self.correction],
                'sigma': round(self.position_sigma(), 2), 'heading_offset': round(self.heading_offset or 0, 1),
                'heading_sigma': round(self.heading_sigma, 1), 'gps_ok': self.accepted, 'gps_rejected': self.rejected}
