"""What the robot knows: one tick's sensor readings, and the world model built from them.

Everything here is plain data, so it can be logged every tick and replayed at the desk
(design principle: if the operator can't see it, the robot shouldn't depend on it).

- `Sensors` is what a robot platform reads each tick, in shared units (robot.py).
- `WorldModel` keeps what lasts between ticks: objects of interest with a confidence, places
  that got the robot stuck, and the learned GPS offset (where cones really are against where
  they were listed).
- `Snapshot` is what goals, monitors and reflexes see: the pose estimate plus this tick's
  readings and the world model's objects.
"""

import math
from dataclasses import dataclass, field, asdict
from typing import List, Optional

from .geometry import Pose, distance


@dataclass
class RangeReading:
    """One range sensor, or one sector of a depth grid."""
    name: str
    bearing: float              # relative to the nose, degrees, + right (180: straight back)
    range: Optional[float]      # metres; None: nothing within max_range (or no reading)
    max_range: float
    fov: float = 25.0           # degrees across
    kind: str = 'tof'           # tof (close), depth (camera grid), bumper
    ahead: float = 0.0          # m the sensor is ahead of the pose's point (behind: negative)

    def blocked_within(self, metres):
        return self.range is not None and self.range < metres


@dataclass
class Detection:
    """Something a detector saw this tick: an object type at a bearing and range."""
    kind: str                   # 'cone', 'mailbox', ...
    bearing: float              # relative, degrees, + right
    range: float                # metres
    confidence: float           # 0..1
    box: Optional[list] = None  # where in the camera's picture: left, top, right, bottom, 0..1


@dataclass
class GPSFix:
    t: float
    lat: float
    lon: float
    sats: int = 0
    quality: int = 0            # 0 none, 1 GPS, 2 DGPS
    hdop: float = 99.0
    speed: Optional[float] = None     # m/s over ground
    course: Optional[float] = None    # compass degrees over ground


@dataclass
class Sensors:
    """One tick of a platform's readings, already in shared units."""
    t: float                            # platform time, s
    mode: str = 'STOPPED'               # the platform's safety mode: AUTONOMOUS, STOPPED, RC
    yaw: Optional[float] = None         # the IMU's heading, compass degrees, in its own frame
    pitch: float = 0.0
    roll: float = 0.0
    odometer: float = 0.0               # metres travelled, signed, since start
    speed: float = 0.0                  # m/s from the encoder
    ranges: List[RangeReading] = field(default_factory=list)
    detections: List[Detection] = field(default_factory=list)
    gps: Optional[GPSFix] = None        # only on the tick a new fix arrived
    voltage: Optional[float] = None
    steering: float = 0.0               # what the robot is steering now, -1..1 (+ right)

    def to_dict(self):
        return asdict(self)

    @classmethod
    def from_dict(cls, d):
        d = dict(d)
        d['ranges'] = [RangeReading(**r) for r in d.get('ranges', [])]
        d['detections'] = [Detection(**x) for x in d.get('detections', [])]
        if d.get('gps') is not None:
            d['gps'] = GPSFix(**d['gps'])
        return cls(**d)


@dataclass
class TrackedObject:
    id: int
    kind: str
    x: float
    y: float
    confidence: float
    first_seen: float
    last_seen: float
    sightings: int = 1

    def to_dict(self):
        return {'id': self.id, 'kind': self.kind, 'x': round(self.x, 2), 'y': round(self.y, 2),
                'c': round(self.confidence, 2), 'seen': round(self.last_seen, 2)}


@dataclass
class Snapshot:
    """What goals, monitors and reflexes see on one tick. Never changed by them."""
    t: float
    pose: Pose                          # best estimate, world frame (GPS-corrected)
    local: Pose                         # dead reckoning only: smooth, for steering
    position_sigma: float               # metres, 1 sigma
    heading_sigma: float                # degrees, 1 sigma
    sensors: Sensors
    objects: List[TrackedObject]
    world: 'WorldModel'

    @property
    def speed(self):
        return self.sensors.speed

    @property
    def mode(self):
        return self.sensors.mode

    def ranges(self, kind=None):
        return [r for r in self.sensors.ranges if kind is None or r.kind == kind]

    def objects_of(self, kind, min_confidence=0.0):
        return [o for o in self.objects if o.kind == kind and o.confidence >= min_confidence]


class WorldModel:
    """Objects of interest, blocked spots and the learned GPS offset, built while running."""

    ASSOCIATE_M = 1.5           # a detection this close to a known object is that object
    CONFIDENCE_GAIN = 0.25      # per sighting
    CONFIDENCE_DECAY = 0.05     # per second unseen while it should be in view
    FORGET_BELOW = 0.05

    def __init__(self):
        self.objects = []
        self.next_id = 1
        self.blocked = []           # [x, y, radius, t]
        self.gps_offset = (0.0, 0.0)  # add to a listed coordinate to get where things really are
        self.offset_samples = 0

    def update(self, t, pose, detections, view_fov=70.0, view_range=8.0, dt=0.0, camera_ahead=0.0,
              min_range=0.4):
        camera = Pose(*pose.project(0.0, camera_ahead), pose.heading)
        for det in detections:
            x, y = camera.project(det.bearing, det.range)
            best, best_d = None, self.ASSOCIATE_M
            for obj in self.objects:
                if obj.kind != det.kind:
                    continue
                d = distance(obj.x, obj.y, x, y)
                if d < best_d:
                    best, best_d = obj, d
            if best is None:
                self.objects.append(TrackedObject(self.next_id, det.kind, x, y,
                                                  min(1.0, det.confidence * self.CONFIDENCE_GAIN * 2),
                                                  t, t))
                self.next_id += 1
            else:
                weight = max(0.3, 1.0 / (best.sightings + 1))   # recent sightings count most
                best.x += (x - best.x) * weight
                best.y += (y - best.y) * weight
                best.confidence = min(1.0, best.confidence + det.confidence * self.CONFIDENCE_GAIN)
                best.last_seen = t
                best.sightings += 1
        # Objects that should be in view but weren't seen lose confidence.
        seen = {id(o) for o in self.objects if o.last_seen == t}
        for obj in self.objects:
            if id(obj) in seen:
                continue
            rel = camera.relative_bearing_to(obj.x, obj.y)
            d = camera.distance_to(obj.x, obj.y)
            if abs(rel) < view_fov / 2 and min_range < d < view_range:
                obj.confidence -= self.CONFIDENCE_DECAY * dt
        self.objects = [o for o in self.objects if o.confidence > self.FORGET_BELOW]

    def shift(self, dx, dy):
        """The pose estimate jumped by (dx, dy) (a GPS correction): what was seen relative to
        the robot moves with it, so the robot's view of a cone it's closing on doesn't jump."""
        if dx == 0 and dy == 0:
            return
        for obj in self.objects:
            obj.x += dx
            obj.y += dy
        for b in self.blocked:
            b[0] += dx
            b[1] += dy

    def mark_blocked(self, x, y, radius, t):
        self.blocked.append([x, y, radius, t])

    def is_blocked(self, x, y):
        return any(distance(bx, by, x, y) < r for bx, by, r, _ in self.blocked)

    def learn_offset(self, listed_x, listed_y, found_x, found_y):
        """Where an object was found against where it was listed: the next ones probably share
        the bias (a GPS offset), so later search centres shift by the running mean."""
        n = self.offset_samples
        ox, oy = self.gps_offset
        dx, dy = found_x - listed_x, found_y - listed_y
        self.gps_offset = ((ox * n + dx) / (n + 1), (oy * n + dy) / (n + 1))
        self.offset_samples = n + 1

    def corrected(self, x, y):
        return x + self.gps_offset[0], y + self.gps_offset[1]

    def remove(self, obj):
        self.objects = [o for o in self.objects if o.id != obj.id]

    def summary(self):
        return {'objects': [o.to_dict() for o in self.objects],
                'blocked': [[round(v, 2) for v in b[:3]] for b in self.blocked],
                'gps_offset': [round(v, 2) for v in self.gps_offset]}
