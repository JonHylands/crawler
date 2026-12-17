"""Angles, poses and the local frame.

Conventions, for every robot that uses this package:

- The world frame is local ENU in metres: x east, y north, from an origin chosen at mission
  start (a GPS fix, or just where the robot stood).
- Headings and bearings are compass degrees: 0 north, 90 east, increasing clockwise, kept in
  0..360. A relative bearing (from the robot's nose) is -180..180, positive to the right.
- Speeds are m/s, positive forward.
"""

import math
from dataclasses import dataclass

EARTH_RADIUS_M = 6371008.8


def wrap360(angle):
    return angle % 360.0


def wrap180(angle):
    """-180 <= result < 180."""
    return (angle + 180.0) % 360.0 - 180.0


def heading_difference(target, current):
    """How far to turn from current to target, -180..180, positive clockwise (right)."""
    return wrap180(target - current)


def bearing(x1, y1, x2, y2):
    """Compass bearing from (x1, y1) to (x2, y2)."""
    return wrap360(math.degrees(math.atan2(x2 - x1, y2 - y1)))


def distance(x1, y1, x2, y2):
    return math.hypot(x2 - x1, y2 - y1)


def offset(x, y, heading_deg, dist):
    """The point dist metres from (x, y) along a compass heading."""
    h = math.radians(heading_deg)
    return x + dist * math.sin(h), y + dist * math.cos(h)


def mean_heading(headings):
    """Average of compass headings as unit vectors (359 and 1 average to 0, not 180)."""
    sx = sum(math.sin(math.radians(h)) for h in headings)
    sy = sum(math.cos(math.radians(h)) for h in headings)
    if sx == 0 and sy == 0:
        return None
    return wrap360(math.degrees(math.atan2(sx, sy)))


def clamp(value, low, high):
    return low if value < low else high if value > high else value


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    heading: float = 0.0     # compass degrees

    def bearing_to(self, x, y):
        return bearing(self.x, self.y, x, y)

    def relative_bearing_to(self, x, y):
        """-180..180 from the nose, positive right."""
        return heading_difference(self.bearing_to(x, y), self.heading)

    def distance_to(self, x, y):
        return distance(self.x, self.y, x, y)

    def project(self, relative_bearing, dist):
        """The world point at a relative bearing and distance from this pose."""
        return offset(self.x, self.y, self.heading + relative_bearing, dist)

    def to_list(self):
        return [round(self.x, 3), round(self.y, 3), round(self.heading, 2)]

    @classmethod
    def from_list(cls, values):
        return cls(*values)


class LocalFrame:
    """Latitude/longitude to local ENU metres about an origin (equirectangular: fine over a
    few kilometres, which is any course a robot of this size drives)."""

    def __init__(self, lat0, lon0):
        self.lat0 = lat0
        self.lon0 = lon0
        self.cos_lat0 = math.cos(math.radians(lat0))

    def to_local(self, lat, lon):
        x = math.radians(lon - self.lon0) * EARTH_RADIUS_M * self.cos_lat0
        y = math.radians(lat - self.lat0) * EARTH_RADIUS_M
        return x, y

    def to_latlon(self, x, y):
        lat = self.lat0 + math.degrees(y / EARTH_RADIUS_M)
        lon = self.lon0 + math.degrees(x / (EARTH_RADIUS_M * self.cos_lat0))
        return lat, lon

    def to_list(self):
        return [self.lat0, self.lon0]
