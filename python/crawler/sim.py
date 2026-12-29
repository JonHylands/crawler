"""Crawler in a simulated outdoor course (the Crawler counterpart of Roz's world sim).

As in Roz's python/roz/world.py, everything above the hardware runs unchanged: the
controller, the goal engine, the platform and the Pi's Bioloid packets. Here the STM32's own
firmware runs too (crawler_board.py, bus_device.py, urc_link.py, safety.py, via firmware.py),
on simulated devices, so the modes, the command watchdog and the URC mailbox are the board's.

    world       a course: cones, trees and posts, hedges (walls), rough patches and hidden snags
                that stop it, hills, decoys the cone detector may mistake for cones, and GPS error
    physics     a bicycle model with Crawler's wheelbase and steering lock, a lagging ESC,
                tyres that spin against obstacles and in rough ground, and slop between the
                motor (which the encoder counts) and the tyres
    devices     encoder, BNO085 (in its own yaw frame), VL6180X bumper, three rear VL53L1X,
                RC receiver (no transmitter), steering servo and ESC: the firmware's interfaces
    GPS         10 Hz fixes (config.gps_hz) with a slowly wandering bias, noise and the odd multipath jump
    camera      cone detections (field of view, range, line of sight, misses, noise, decoys)
                and depth sectors like perception.depth_sectors gives on the robot
    URC         a scripted handheld on the ESP32's UART: HELLO every 2 s, opens the mission,
                then GO; or the web URC (--web), through the Pi as on the robot

World files are JSON, metres and compass degrees, x east and y north of the start:

    {"name": "park", "start": [0, 0, 90],
     "cones": [[x, y, "name"], ...], "trees": [[x, y, r], ...], "walls": [[x1, y1, x2, y2], ...],
     "rough": [[x, y, r], ...], "decoys": [[x, y], ...], "gps": {"bias": [dx, dy], "noise": 1.0},
     "cone_yaw": 0}

A cone is one of Jon's: a leaning body on a square rubber base the front tyres climb (it doesn't slide:
it has lugs underneath, and stands on grass or dirt). Its base is turned at random unless "cone_yaw" says.
"""

import json
import dataclasses
import math
import os
import random

from autonomy.geometry import wrap360, wrap180, offset, LocalFrame, heading_difference
from autonomy.world import GPSFix, Detection, RangeReading
from autonomy import log as text_log
from autonomy.log import log

from .config import CONFIG, PROFILE, front_reading
from .motion import interpolate
from .firmware import Firmware, SimClock
from .bioloid import BioloidMaster
from .stm32 import STM32Board
from .perception import depth_sectors, level_point
from .platform import CrawlerPlatform, WHEELBASE_MM, MAX_STEER_DEG

WORLD_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'worlds')
URC_MAC = '28:84:85:87:ba:74'
SIM_ORIGIN = (43.2557, -79.8711)        # anywhere will do: the sim's GPS is relative to this


# -- the world -----------------------------------------------------------------

def load_world(world):
    """A world from its name, its file, or a dict, with everything it leaves out filled in."""
    if isinstance(world, dict):
        w = dict(world)
    else:
        path = world if os.path.exists(world) else os.path.join(WORLD_DIR, world + '.json')
        with open(path) as f:
            w = json.load(f)
    w.setdefault('cones', [])
    w.setdefault('trees', [])
    w.setdefault('walls', [])
    w.setdefault('rough', [])
    w.setdefault('decoys', [])
    w.setdefault('snags', [])
    w.setdefault('hills', [])
    w.setdefault('gps', {})
    w.setdefault('start', [0, 0, 0])
    return w


# Jon's cones (measured 2026-12-24): a body 190 mm across at the bottom, 40 at the top and 430 high, on a
# square rubber base 275 mm across and 25 thick. Each one's base is turned at random (or by the world's
# "cone_yaw", degrees). The body leans away, so what reaches it first is what's lowest down.
CONE_BASE_HALF = 0.1375
CONE_BASE_HEIGHT = 0.025
CONE_RADIUS = 0.095                 # the body, where it meets the base
CONE_TOP_RADIUS = 0.020
CONE_BODY_HEIGHT = 0.430
BUMPER_BOTTOM = 0.110               # the bumper's lower edge above the ground (Jon, 2026-12-24)
BUMPER_HALF_WIDTH = 0.039
FRONT_SENSOR_HEIGHT = 0.120         # the VL6180X's centre above the ground (Jon, 2026-12-24)
REAR_SENSOR_HEIGHT = 0.10           # GUESS
TYRE_RADIUS = 0.057                 # loaded: 60 unloaded, squashed 10 mm (NOTES)
TYRE_INNER, TYRE_OUTER = 0.080, 0.125   # each front tyre's faces off the centreline (outer: GUESS, a 45 mm tyre)
CLIMB_SLIP = (0.0, 0.1)             # climbing the base's edge, the wheels turn up to this much more than they go
                                    # (Jon: soft, grippy tyres go right up it slowly; this is for rolling over the edge)
BODY_RADIUS = 0.22                  # Crawler, for hitting things: a circle round the front axle...
BODY_CENTRE_AHEAD = 0.166           # ...this far ahead of the rear axle (the pose's point)
BUMPER_AHEAD = 0.386                # the bumper, from the rear axle: the front of the body circle
BODY_BEHIND = 0.097                 # the GPS box, behind the rear axle: the back of the robot
REAR_BEHIND = 0.09                  # the rear VL53L1X, behind the rear axle
WHEELBASE = WHEELBASE_MM / 1000.0   # the robot's (platform.py)


def _ray_circle(px, py, dx, dy, cx, cy, r):
    fx, fy = px - cx, py - cy
    b = fx * dx + fy * dy
    c = fx * fx + fy * fy - r * r
    disc = b * b - c
    if disc < 0:
        return None
    t = -b - math.sqrt(disc)
    if t < 0:
        t = -b + math.sqrt(disc)
        if t < 0:
            return None
        return 0.0                  # inside it
    return t


def _ray_segment(px, py, dx, dy, x1, y1, x2, y2):
    ex, ey = x2 - x1, y2 - y1
    denom = dx * ey - dy * ex
    if abs(denom) < 1e-9:
        return None
    t = ((x1 - px) * ey - (y1 - py) * ex) / denom
    u = ((x1 - px) * dy - (y1 - py) * dx) / denom
    if t >= 0 and 0 <= u <= 1:
        return t
    return None


def cone_radius(z):
    """The cone's body's radius at a height above its floor (m): the base's own below its top."""
    if z <= CONE_BASE_HEIGHT:
        return CONE_RADIUS
    up = min(1.0, (z - CONE_BASE_HEIGHT) / CONE_BODY_HEIGHT)
    return CONE_RADIUS + (CONE_TOP_RADIUS - CONE_RADIUS) * up


def base_distance(cone, x, y, heading):
    """How far (x, y) is from the cone's square base along a compass heading, on the ground: 0 on it,
    inf if that way misses it. (A tyre meets the base's edge where it rolls, whichever way the edge runs.)"""
    a, h = math.radians(cone['yaw']), math.radians(heading)
    dx, dy = x - cone['x'], y - cone['y']
    u, v = dx * math.cos(a) - dy * math.sin(a), dx * math.sin(a) + dy * math.cos(a)    # in the base's own frame
    du, dv = math.sin(h) * math.cos(a) - math.cos(h) * math.sin(a), math.sin(h) * math.sin(a) + math.cos(h) * math.cos(a)
    near, far = 0.0, float('inf')
    for p, d in ((u, du), (v, dv)):
        if abs(d) < 1e-12:
            if abs(p) > CONE_BASE_HALF:
                return float('inf')
            continue
        t1, t2 = sorted(((-CONE_BASE_HALF - p) / d, (CONE_BASE_HALF - p) / d))
        near, far = max(near, t1), min(far, t2)
    return near if near <= far else float('inf')


def step_lift(distance):
    """How high a tyre's axle has been lifted by the base's edge, its axle this far from it (m)."""
    if distance >= TYRE_RADIUS:
        return 0.0
    return max(0.0, CONE_BASE_HEIGHT + math.sqrt(TYRE_RADIUS ** 2 - distance ** 2) - TYRE_RADIUS)


def _point_segment(px, py, x1, y1, x2, y2):
    ex, ey = x2 - x1, y2 - y1
    l2 = ex * ex + ey * ey
    u = 0.0 if l2 == 0 else max(0.0, min(1.0, ((px - x1) * ex + (py - y1) * ey) / l2))
    return math.hypot(px - (x1 + u * ex), py - (y1 + u * ey))


class Course:
    """The world's geometry: what blocks rays and bodies."""

    def __init__(self, world, seed=1):
        self.world = world
        self.seed = seed
        turns = random.Random('cone yaw {}'.format(seed))      # its own, so the run's other chances stay as they were
        yaw = world.get('cone_yaw')
        self.cones = [{'x': c[0], 'y': c[1], 'name': str(c[2]) if len(c) > 2 else str(i + 1),
                       'yaw': float(yaw) if yaw is not None else turns.uniform(0.0, 90.0),
                       'touched': False, 'knocked': False, 'pushed': 0.0} for i, c in enumerate(world['cones'])]
        self.trees = world['trees']
        self.walls = world['walls']
        self.rough = world['rough']
        self.hills = world['hills']         # [x, y, radius, height]: smooth, steepest half way up
        self.snags = world['snags']         # [x, y, r]: rocks and roots that stop it and no sensor sees
        self.decoys = world['decoys']

    def ray(self, x, y, heading, max_range, cones=True, height=0.0):
        """Distance along a compass heading to the first thing in the way, or None. height: the ray's
        above the ground, for how wide a cone's body is there."""
        h = math.radians(heading)
        dx, dy = math.sin(h), math.cos(h)
        best = None
        for tx, ty, r in self.trees:
            t = _ray_circle(x, y, dx, dy, tx, ty, r)
            if t is not None and (best is None or t < best):
                best = t
        if cones:
            for c in self.cones:
                if c['knocked']:
                    continue
                t = _ray_circle(x, y, dx, dy, c['x'], c['y'], cone_radius(height))
                if t is not None and (best is None or t < best):
                    best = t
        for x1, y1, x2, y2 in self.walls:
            t = _ray_segment(x, y, dx, dy, x1, y1, x2, y2)
            if t is not None and (best is None or t < best):
                best = t
        if best is not None and best <= max_range:
            return best
        return None

    def clearance(self, x, y, cones=True):
        """(distance from (x, y) to the nearest obstacle surface, the cone if it's a cone). A cone
        here is its body at the foot: the tyres go over its base."""
        best, cone = float('inf'), None
        for tx, ty, r in self.trees:
            best = min(best, math.hypot(x - tx, y - ty) - r)
        for sx, sy, r in self.snags:
            best = min(best, math.hypot(x - sx, y - sy) - r)
        for x1, y1, x2, y2 in self.walls:
            best = min(best, _point_segment(x, y, x1, y1, x2, y2))
        for c in self.cones if cones else ():
            if c['knocked']:
                continue
            d = math.hypot(x - c['x'], y - c['y']) - CONE_RADIUS
            if d < best:
                best, cone = d, c
        return best, cone

    def ground(self, x, y):
        """The ground's height, m."""
        z = 0.0
        for hx, hy, r, h in self.hills:
            d = math.hypot(x - hx, y - hy)
            if d < r:
                z += h * 0.5 * (1 + math.cos(math.pi * d / r))
        return z

    def slope(self, x, y, heading):
        """(pitch, roll) of a robot standing there, degrees: + nose up, + right side down."""
        if not self.hills:
            return 0.0, 0.0
        e = 0.1
        ax, ay = offset(x, y, heading, e)
        rx, ry = offset(x, y, heading + 90, e)
        here = self.ground(x, y)
        return (math.degrees(math.atan2(self.ground(ax, ay) - here, e)),
                math.degrees(math.atan2(here - self.ground(rx, ry), e)))

    def in_rough(self, x, y):
        return any(math.hypot(x - rx, y - ry) < r for rx, ry, r in self.rough)

    def visible(self, x, y, tx, ty, ignore_cone=None):
        d = math.hypot(tx - x, ty - y)
        h = math.degrees(math.atan2(tx - x, ty - y))
        hit = self.ray(x, y, h, d, cones=False)
        if hit is not None and hit < d - 0.2:
            return False
        for c in self.cones:
            if c is ignore_cone or c['knocked']:
                continue
            t = _ray_circle(x, y, math.sin(math.radians(h)), math.cos(math.radians(h)), c['x'], c['y'], CONE_RADIUS)
            if t is not None and t < d - 0.3:
                return False
        return True


# -- physics ---------------------------------------------------------------------

class CrawlerPhysics:
    """Bicycle model: (x, y) is the rear axle's centre, heading true compass degrees."""

    MAX_STEER = float(MAX_STEER_DEG)  # degrees of lock at full steering (platform.py)
    SERVO_SIGN = -1                 # as on the robot: 2000 us turns the tyres left (the config must agree)
    STEER_RATE = 300.0              # degrees per second
    ESC_LAG = 0.3                   # s
    # (throttle percent, m/s) as measured on the stand, 2026-12-26: the robot's own, whatever the config says of it
    THROTTLE_CURVE = ((7.5, 0.0), (10.0, 0.06), (20.0, 0.19), (30.0, 0.33), (35.0, 0.40), (40.0, 0.69),
                      (50.0, 1.30), (60.0, 1.95), (70.0, 2.53), (100.0, 4.0))
    GRIP = 40.0                     # degrees: a steeper climb spins the tyres (grass, say)
    TIPS_OVER = 35.0                # degrees sideways: over it goes (GUESS: tall for its width)
    SLOP = 0.025                    # m the tyres can move without turning the motor (Jon, 2026-12-26)
    ROLLING = 0.5                   # m/s^2: how fast it slows by itself, rolling free in the slop (GUESS)

    def __init__(self, course, start, rng):
        self.course = course
        self.rng = rng
        self.x, self.y, self.heading = float(start[0]), float(start[1]), float(start[2])
        self.speed = 0.0            # over the ground
        self.wheel_speed = 0.0      # the motor's, as the tyres would go with the slack taken up
        self.slack = self.SLOP / 2  # m the motor turns before it drives forward: 0 pushing, SLOP pulling back
        self.steer = 0.0
        self.wheel_distance = 0.0   # the motor's: what the encoder counts
        self.pitch, self.roll = course.slope(self.x, self.y, self.heading)
        self.worst_pitch = self.worst_roll = 0.0
        self.tipped = False
        self.spinning = False
        self.spun = 0.0             # m the tyres have turned without moving it
        self.climbs = random.Random('climbs {}'.format(course.seed))     # its own, as the cones' turns are
        self.lifts = [(0.0, None), (0.0, None)]    # each front tyre (left, right): how high a cone's base holds it, and whose
        self.base_pitch = self.base_roll = 0.0     # from that
        self.bumps = 0
        self.cone_contacts = 0      # gentle presses on a cone: touches, not bumps
        self.tyre_touches = 0       # ...of them, by a tyre and not the bumper
        self.knocks = 0
        self.touch_events = []
        self.t = 0.0

    def front(self, ahead=BUMPER_AHEAD):
        return offset(self.x, self.y, self.heading, ahead)

    def step(self, dt, throttle_us, steering_us):
        self.t += dt
        throttle = (throttle_us - 1500) / 5.0 if throttle_us else 0.0
        steer_cmd = self.SERVO_SIGN * (steering_us - 1500) / 500.0 * self.MAX_STEER if steering_us else 0.0
        step = self.STEER_RATE * dt
        self.steer += max(-step, min(step, steer_cmd - self.steer))
        target = math.copysign(interpolate(self.THROTTLE_CURVE, abs(throttle)), throttle)
        if self.tipped:
            target = 0.0
        self.wheel_speed += (target - self.wheel_speed) * min(1.0, dt / self.ESC_LAG)
        self.spinning = False
        if abs(self.wheel_speed) < 1e-4:
            self.wheel_speed = 0.0
        turned = self.wheel_speed * dt
        self.wheel_distance += turned
        impact, slack = self.speed, self.slack
        dist = self.through_slop(turned, dt)
        if dist == 0.0:
            return
        if self.pitch * self.speed > 0 and abs(self.pitch) > self.GRIP:
            self.spin(turned, slack)
            return
        # The wheels are all locked together and scrub in a turn: the motor turns further than the robot
        # goes, by about this much (measured on a hard floor, 2026-12-26).
        turning = math.cos(math.radians(self.steer))
        across = dist * turning * math.cos(math.radians(self.pitch))      # on the map
        heading_rate = math.degrees(self.speed * turning / WHEELBASE * math.tan(math.radians(self.steer)))
        new_heading = wrap360(self.heading + heading_rate * dt)
        mid = self.heading + heading_difference(new_heading, self.heading) / 2
        nx, ny = offset(self.x, self.y, mid, across)
        # Rough ground: going forward into it the wheels dig in; reversing gets out.
        if self.speed > 0 and self.course.in_rough(*offset(nx, ny, new_heading, BODY_CENTRE_AHEAD)):
            self.spin(turned, slack)
            return
        # Bodies: the circle round the front, and one round the rear for reversing. Anything it meets
        # stops the robot, and its tyres spin. Going forward, cones are met by the bumper and the front
        # tyres instead.
        forward = self.speed > 0
        probe = offset(nx, ny, new_heading, BODY_CENTRE_AHEAD if forward else BODY_RADIUS - BODY_BEHIND)
        clearance, _ = self.course.clearance(*probe, cones=not forward)
        if clearance < BODY_RADIUS:
            self.bumps += 1
            self.spin(turned, slack)
            return
        climb = 0.0
        lifts = self.lifts
        if forward:
            lifts = self.tyre_lifts(nx, ny, new_heading)
            # Slowly, the tyres go up the base's edge (Jon): it doesn't slide.
            if any(after > before + 1e-6 for (before, _), (after, _) in zip(self.lifts, lifts)):
                climb = self.climbs.uniform(*CLIMB_SLIP)
            touch = self.cone_touch(nx, ny, new_heading, lifts)
            if touch is not None:
                cone, part = touch
                # Touched gently, a cone counts, and gives way: the robot pushes it along, unless a tyre
                # is on its base, holding it down. Hit hard, it's knocked over.
                if impact > 0.3:
                    cone['knocked'] = True
                    self.knocks += 1
                    self.touch_events.append((self.t, cone['name'], 'knocked'))
                    self.bumps += 1
                else:
                    self.cone_contacts += 1
                    self.tyre_touches += part == 'tyre'
                    if not cone['touched']:
                        cone['touched'] = True
                        self.touch_events.append((self.t, cone['name'], 'touched by the ' + part))
                    if any(c is cone and lift > 0.0 for lift, c in lifts):
                        self.spin(turned, slack)
                        return
                    cone['x'], cone['y'] = offset(cone['x'], cone['y'], mid, dist)
                    cone['pushed'] += dist
        self.x, self.y, self.heading = nx, ny, new_heading
        self.lifts = lifts
        front = sum(lift for lift, _ in lifts) / 2
        self.base_pitch = math.degrees(math.atan2(front, WHEELBASE))
        self.base_roll = math.degrees(math.atan2(lifts[0][0] - lifts[1][0], TYRE_INNER + TYRE_OUTER))
        pitch, roll = self.course.slope(nx, ny, new_heading)
        self.pitch, self.roll = pitch + self.base_pitch, roll + self.base_roll
        self.worst_pitch = max(self.worst_pitch, abs(self.pitch))
        self.worst_roll = max(self.worst_roll, abs(self.roll))
        if abs(self.roll) > self.TIPS_OVER:
            self.tipped = True
        # Wheel slip on loose ground: the encoder runs a little ahead of the ground.
        self.wheel_distance += dist * (0.03 * self.rng.random() + climb)

    def through_slop(self, turned, dt):
        """How far the robot goes (m) while the motor turns this far. Inside the slop nothing holds the
        tyres: the robot rolls on, slowing, or down the slope. At either end of it they go as the motor does."""
        downhill = -9.81 * math.sin(math.radians(self.pitch - self.base_pitch))
        free = self.speed + downhill * dt
        drag = self.ROLLING * dt
        free = math.copysign(max(0.0, abs(free) - drag), free)
        slack = self.slack + free * dt - turned
        if slack <= 0.0 or slack >= self.SLOP:
            slack = 0.0 if slack <= 0.0 else self.SLOP
            dist = turned + slack - self.slack
            self.speed = self.wheel_speed
        else:
            dist = free * dt
            self.speed = free
        self.slack = slack
        return dist

    def tyre_lifts(self, x, y, heading):
        """[(lift, cone)] for the left and right front tyres, with the rear axle at (x, y): how high a
        cone's base holds each one up, climbing its edge or on top."""
        axle = offset(x, y, heading, WHEELBASE)
        lifts = []
        for side in (-1, 1):
            best = (0.0, None)
            for across in (TYRE_INNER, (TYRE_INNER + TYRE_OUTER) / 2, TYRE_OUTER):
                px, py = offset(*axle, heading + 90 * side, across)
                for c in self.course.cones:
                    if c['knocked']:
                        continue
                    lift = step_lift(base_distance(c, px, py, heading))
                    if lift > best[0]:
                        best = (lift, c)
            lifts.append(best)
        return lifts

    def bumper_height(self, lifts=None):
        """The bumper's lower edge above the ground (m): raised when the front tyres are on a base."""
        front = sum(lift for lift, _ in (lifts or self.lifts)) / 2
        return BUMPER_BOTTOM + front * BUMPER_AHEAD / WHEELBASE

    def bumper_gap(self, cone, x=None, y=None, heading=None, lifts=None):
        """How far the bumper's face is from the cone's body (m), where they'd meet: negative, into it."""
        x, y, heading = (self.x, self.y, self.heading) if x is None else (x, y, heading)
        cx, cy = offset(x, y, heading, BUMPER_AHEAD)
        ax, ay = offset(cx, cy, heading - 90, BUMPER_HALF_WIDTH)
        bx, by = offset(cx, cy, heading + 90, BUMPER_HALF_WIDTH)
        return _point_segment(cone['x'], cone['y'], ax, ay, bx, by) - cone_radius(self.bumper_height(lifts))

    def tyre_gap(self, cone, x, y, heading, lifts):
        """How far the front tyres' fronts are from the cone's body (m): negative, into it."""
        axle = offset(x, y, heading, WHEELBASE)
        best = float('inf')
        for side, (lift, _) in zip((-1, 1), lifts):
            centre = TYRE_RADIUS + lift
            for across in (TYRE_INNER, (TYRE_INNER + TYRE_OUTER) / 2, TYRE_OUTER):
                for up in (-0.8, -0.5, 0.0, 0.5):           # down the tyre's face, where the body is widest
                    z = centre + up * TYRE_RADIUS
                    if z <= CONE_BASE_HEIGHT:
                        continue                            # the base's edge: tyre_lifts
                    reach = TYRE_RADIUS * math.sqrt(1 - up * up)
                    px, py = offset(*offset(*axle, heading, reach), heading + 90 * side, across)
                    best = min(best, math.hypot(px - cone['x'], py - cone['y']) - cone_radius(z))
        return best

    def gap(self, cone):
        """How far the robot is from touching the cone's body now (m): the bumper or a tyre, the nearer."""
        return min(self.bumper_gap(cone), self.tyre_gap(cone, self.x, self.y, self.heading, self.lifts))

    def cone_touch(self, x, y, heading, lifts):
        """(cone, 'bumper' or 'tyre') for a cone's body the robot is up against there, or None."""
        for c in self.course.cones:
            if c['knocked'] or math.hypot(c['x'] - x, c['y'] - y) > 0.8:
                continue
            if self.bumper_gap(c, x, y, heading, lifts) < 0:
                return c, 'bumper'
            if self.tyre_gap(c, x, y, heading, lifts) < 0:
                return c, 'tyre'
        return None

    def spin(self, turned, slack):
        """Blocked. The motor never stalls: once it has taken up the slack (as it was before this step), the
        tyres spin, and the encoder counts it."""
        self.speed = 0.0
        self.slack = max(0.0, min(self.SLOP, slack - turned))
        spun = abs(slack - turned - self.slack)
        self.spinning = spun > 0.0
        self.spun += spun


# -- devices, as the firmware sees them -----------------------------------------------

class SimEncoder:
    def __init__(self, physics, counts_per_metre, sign):
        self.p = physics
        self.k = counts_per_metre * sign
        self.start = 0.0                  # the wheels' distance when the board started

    def value(self):
        return int(round((self.p.wheel_distance - self.start) * self.k)) % (1 << 31)


class SimDecoder:
    """A channel of the RC receiver. pulse_us 0: no transmitter switched on."""
    def __init__(self):
        self.pulse_us = 0

    def signal(self):
        return self.pulse_us


class SimServo:
    def __init__(self):
        self.pulse_us = 1500

    def position(self, us):
        self.pulse_us = max(1000, min(2000, int(us))) if us else 0


class SimIMU:
    """BNO085 in RVC mode: yaw in its own frame (zero where it powered up); mounted as the config says."""

    def __init__(self, physics, rng, config, noise=0.3, drift_per_s=0.01):
        self.p = physics
        self.rng = rng
        self.c = config
        self.frame = rng.uniform(-180, 180)
        self.noise = noise
        self.drift_per_s = drift_per_s
        self.pitch_centi = self.roll_centi = self.yaw_centi = 0

    def restart(self):
        """It lost power: its yaw starts again from 0 as it faces now."""
        self.frame = -self.p.heading - self.drift_per_s * self.p.t

    def update(self):
        heading = self.p.heading + self.frame + self.drift_per_s * self.p.t + self.rng.gauss(0, self.noise)
        yaw = wrap180(heading) * self.c.imu_yaw_sign
        self.yaw_centi = int(round(wrap180(yaw) * 100))
        pitch = self.p.pitch + self.c.imu_pitch_level + self.rng.gauss(0, 0.5)
        roll = self.p.roll + self.c.imu_roll_level + self.rng.gauss(0, 0.5)
        self.pitch_centi = int(round(pitch * self.c.imu_pitch_sign * 100))
        self.roll_centi = int(round(roll * self.c.imu_roll_sign * 100))

    def age_ms(self):
        return 8

    @property
    def yaw(self):
        return self.yaw_centi / 100.0

    @property
    def pitch(self):
        return self.pitch_centi / 100.0

    @property
    def roll(self):
        return self.roll_centi / 100.0


class SimRange:
    def __init__(self, physics, course, rng, bearing, ahead, max_m, out_of_range_mm, noise_mm, cone_fov=0.0,
                 reading=lambda mm: mm, height=lambda: 0.0):
        self.p = physics
        self.course = course
        self.rng = rng
        self.bearing = bearing
        self.ahead = ahead
        self.max_m = max_m
        self.out_of_range_mm = out_of_range_mm
        self.noise_mm = noise_mm
        self.cone_fov = cone_fov
        self.reading = reading          # true distance (mm) -> what this sensor says
        self.height = height            # () -> its height above the ground now (m): how wide a cone is there
        self.distance = None
        self.working = True

    def update(self):
        x, y = offset(self.p.x, self.p.y, self.p.heading, self.ahead)
        best = None
        for spread in ((-self.cone_fov / 2, 0.0, self.cone_fov / 2) if self.cone_fov else (0.0,)):
            d = self.course.ray(x, y, self.p.heading + self.bearing + spread, self.max_m, height=self.height())
            if d is not None and (best is None or d < best):
                best = d
        if best is None:
            self.distance = self.out_of_range_mm
        else:
            self.distance = max(0, int(round(self.reading(best * 1000) + self.rng.gauss(0, self.noise_mm))))

    def age_ms(self):
        return 10


# -- the Pi's other sensors -------------------------------------------------------------

class SimGPS:
    """Fixes `hz` times a second: the truth plus a slowly wandering bias, noise, and rare
    multipath jumps. The noise, wander and jump rate are for 5 Hz. Faster fixes are no better
    informed: their noise is correlated just enough that averaging a second of them gains nothing."""

    SPEED_LAG = 1.5             # s

    def __init__(self, physics, rng, frame, clock, bias=(0.0, 0.0), noise=1.0, wander=0.02, jump_rate=0.002,
                 hz=5):
        self.p = physics
        self.rng = rng
        self.frame = frame
        self.clock = clock
        self.bias = list(bias)
        self.noise = noise
        self.interval = 1.0 / hz
        self.wander = wander * math.sqrt(self.interval / 0.2)
        self.jump_rate = jump_rate * self.interval / 0.2
        self.carry = max(0.0, (0.2 - self.interval) / (0.2 + self.interval))    # noise kept from the last fix
        self.error = [0.0, 0.0]
        self.speed = 0.0            # a receiver's speed lags
        self.next_fix = 0.5
        self.jumps = 0

    def poll(self):
        t = self.clock()
        if t < self.next_fix - 1e-6:
            return None
        self.next_fix += self.interval
        self.bias[0] += self.rng.gauss(0, self.wander)
        self.bias[1] += self.rng.gauss(0, self.wander)
        fresh = self.noise * math.sqrt(1 - self.carry ** 2)
        self.error = [self.carry * e + self.rng.gauss(0, fresh) for e in self.error]
        x = self.p.x + self.bias[0] + self.error[0]
        y = self.p.y + self.bias[1] + self.error[1]
        if self.rng.random() < self.jump_rate:
            self.jumps += 1
            x += self.rng.choice((-1, 1)) * self.rng.uniform(15, 30)
        lat, lon = self.frame.to_latlon(x, y)
        self.speed += (self.p.speed - self.speed) * min(1.0, self.interval / self.SPEED_LAG)
        speed = abs(self.speed) + abs(self.rng.gauss(0, 0.05))
        course = wrap360(self.p.heading + (180 if self.p.speed < 0 else 0) + self.rng.gauss(0, 3 if speed > 0.4 else 40))
        return GPSFix(t, lat, lon, 9, 1, 1.1, speed, course)


class SimCamera:
    """The OAK-D: cone detections and depth sectors."""

    COLUMNS = 15
    HFOV = 72.0
    DEPTH_MAX = 4.0
    CAMERA_AHEAD = 0.22

    @property
    def detect_fov(self):
        return self.fov

    def __init__(self, physics, course, rng, fov=40.0, max_range=8.0, miss=0.12, decoy_chance=0.3):
        self.p = physics
        self.course = course
        self.rng = rng
        self.fov = fov
        self.max_range = max_range
        self.miss = miss
        self.decoy_chance = decoy_chance

    def read(self, t, pitch=0.0, roll=0.0):
        cx, cy = offset(self.p.x, self.p.y, self.p.heading, self.CAMERA_AHEAD)
        detections = []
        things = [(c['x'], c['y'], c) for c in self.course.cones if not c['knocked']]
        things += [(d[0], d[1], 'decoy') for d in self.course.decoys]
        for x, y, what in things:
            rng = math.hypot(x - cx, y - cy)
            if not 0.35 < rng < self.max_range:
                continue
            rel = heading_difference(math.degrees(math.atan2(x - cx, y - cy)), self.p.heading)
            if abs(rel) > self.fov / 2:
                continue
            if not self.course.visible(cx, cy, x, y, ignore_cone=what if what != 'decoy' else None):
                continue
            if what == 'decoy':
                if self.rng.random() > self.decoy_chance * 0.3:
                    continue
                confidence = self.rng.uniform(0.3, 0.6)
            else:
                if self.rng.random() < self.miss + 0.04 * rng:
                    continue
                confidence = max(0.3, min(1.0, 1.05 - rng / self.max_range * 0.5 + self.rng.gauss(0, 0.05)))
            detections.append(Detection('cone', round(rel + self.rng.gauss(0, 1.5), 2),
                                        round(max(0.2, rng * (1 + self.rng.gauss(0, 0.04)) + self.rng.gauss(0, 0.05)), 3),
                                        round(confidence, 2)))
        if self.course.hills:
            return detections, self.look_at_ground(cx, cy, pitch, roll)
        sectors = []
        width = self.HFOV / self.COLUMNS
        for i in range(self.COLUMNS):
            bearing = -self.HFOV / 2 + width * (i + 0.5)
            best = None
            for spread in (-width / 3, 0.0, width / 3):
                d = self.course.ray(cx, cy, self.p.heading + bearing + spread, self.DEPTH_MAX)
                if d is not None and (best is None or d < best):
                    best = d
            if best is not None:
                best = round(max(0.2, best + self.rng.gauss(0, 0.03 * best)), 3)
            sectors.append(RangeReading('depth{}'.format(i), round(bearing, 2), best, self.DEPTH_MAX, width, 'depth',
                                        self.CAMERA_AHEAD))
        return detections, sectors


    ROWS, VFOV = 9, 42.0        # oak.py's grid, over the colour camera's 1080p view
    DEPTH_NOISE = 0.015         # of the distance

    def look_at_ground(self, cx, cy, pitch, roll):
        """With hills: the depth grid's points on the real ground and what stands on it, through the
        robot's own code. pitch, roll: as the IMU reads them (the look itself is from the true ones)."""
        c, p = self.course, self.p
        lens = c.ground(cx, cy) + CONFIG.camera_height * math.cos(math.radians(p.pitch)) * math.cos(math.radians(p.roll))
        rois = []
        for i in range(self.COLUMNS):
            x = math.tan(math.radians(-self.HFOV / 2 + self.HFOV * (i + 0.5) / self.COLUMNS))
            rays = []
            for j in range(self.ROWS):
                y = -math.tan(math.radians(self.VFOV / 2 - self.VFOV * (j + 0.5) / self.ROWS))
                rays.append((y, level_point(x * 1000, y * 1000, 1000.0, CONFIG.camera_tilt, p.pitch, p.roll)))
            forward, right, _ = rays[self.ROWS // 2][1]
            bearing = p.heading + math.degrees(math.atan2(right, forward))
            thing, top = c.ray(cx, cy, bearing, 6.0, cones=False), 1.5
            cone = c.ray(cx, cy, bearing, 6.0)
            if cone is not None and (thing is None or cone < thing - 1e-6):
                thing, top = cone, CONFIG.cone_height
            base = c.ground(*offset(cx, cy, bearing, thing)) if thing is not None else 0.0
            profile = [(s, c.ground(*offset(cx, cy, bearing, s)) - lens) for s in (0.2 * k for k in range(31))]
            for y, (forward, right, up) in rays:
                along = math.hypot(forward, right)
                rise = up / along
                hit = None
                for (s0, g0), (s1, g1) in zip(profile, profile[1:]):
                    over0, over1 = s0 * rise - g0, s1 * rise - g1
                    if over1 <= 0:
                        hit = s0 + (s1 - s0) * over0 / (over0 - over1)
                        break
                if thing is not None and (hit is None or thing < hit) and lens + thing * rise <= base + top:
                    hit = thing
                if hit is None or hit / along < 0.35:
                    continue
                z = 1000.0 * hit / along * (1 + self.rng.gauss(0, self.DEPTH_NOISE))
                rois.append((i, x * z, y * z, z))
        sectors = depth_sectors(rois, self.COLUMNS, hfov=self.HFOV, camera_height=CONFIG.camera_height,
                                tilt=CONFIG.camera_tilt, pitch=pitch, roll=roll, step=CONFIG.obstacle_step,
                                max_slope=CONFIG.obstacle_slope, max_range=self.DEPTH_MAX)
        for s in sectors:
            s.ahead = self.CAMERA_AHEAD
        return sectors


# -- the URC ------------------------------------------------------------------------------

class ScriptedURC:
    """A handheld URC on the ESP32's UART (the bridge adds "urc", its MAC, to every packet)."""

    def __init__(self, uart, clock, mission, cat='Normal', go_after=1.5, pause_at=None, resume_at=None,
                 silent_from=None, check=True):
        self.uart = uart
        self.clock = clock
        self.mission = mission
        self.cat = cat
        self.script = [(0.1, {'type': 'HELLO', 'name': 'URC ba:74'}),
                       (0.2, {'type': 'MISSION-CATEGORIES'}),
                       (0.4, {'type': 'MISSION-LIST', 'cat': cat}),
                       (0.6, {'type': 'MISSION-STARTED', 'mission_name': mission, 'cat': cat}),
                       (0.6 + go_after, {'type': 'MISSION-STATUS', 'paused': False})]
        if pause_at is not None:
            self.script.append((pause_at, {'type': 'MISSION-STATUS', 'paused': True}))
        if resume_at is not None:
            self.script.append((resume_at, {'type': 'MISSION-STATUS', 'paused': False}))
        self.script.sort(key=lambda s: s[0])
        self.silent_from = silent_from
        self.next_hello = 2.0
        self.received = []
        self.buffer = b''
        self.problems = []
        self.check = check

    def send(self, packet):
        packet = dict(packet, urc=URC_MAC)
        self.uart.feed((json.dumps(packet, separators=(',', ':')) + '\n').encode())

    def update(self):
        t = self.clock()
        silent = self.silent_from is not None and t >= self.silent_from
        while self.script and self.script[0][0] <= t:
            _, packet = self.script.pop(0)
            if not silent:
                self.send(packet)
        if t >= self.next_hello:
            self.next_hello = t + 2.0
            if not silent:
                self.send({'type': 'HELLO', 'name': 'URC ba:74'})
        self.buffer += self.uart.take()
        while b'\n' in self.buffer:
            line, self.buffer = self.buffer.split(b'\n', 1)
            try:
                packet = json.loads(line)
            except ValueError:
                self.problems.append(('not JSON', line[:80]))
                continue
            self.received.append((t, packet))
            if self.check:
                from autonomy import urc_protocol
                problems = urc_protocol.check(packet, 'to_urc')
                if problems:
                    self.problems.append((packet, problems))
            if len(line) > 250 and 'type' not in packet:
                self.problems.append(('telemetry over 250 bytes', len(line)))

    def telemetry(self):
        return [p for _, p in self.received if 'type' not in p]


# -- the Pi's serial port to the simulated STM32 --------------------------------------------------

class FirmwareSerial:
    """pyserial's interface, wired to the firmware's UART1: each write is answered at once."""

    def __init__(self, uart, board):
        self.uart = uart
        self.board = board
        self.buffer = bytearray()
        self.timeout = 0.01

    def reset_input_buffer(self):
        self.buffer.clear()

    def write(self, data):
        if self.board is None:                    # it has no power
            return len(data)
        self.uart.feed(data)
        self.board.service()
        self.buffer += self.uart.take()
        return len(data)

    def read(self, n):
        data = bytes(self.buffer[:n])
        del self.buffer[:n]
        return data

    def close(self):
        pass


# -- the whole robot ---------------------------------------------------------------------------------

class SimCrawler:
    """The simulated robot: physics, firmware and Pi, stepped on one sim clock."""

    STEERS_STRAIGHT = 1530          # us: as on the robot, whose tyres point a little right at 1500 (config: steering_trim)
    PHYSICS_DT = 0.01
    BOARD_DT = 0.02

    def __init__(self, world='park', seed=1, config=CONFIG, web=None, urc_script=None, echo_firmware=False,
                 camera_fov=40.0):
        config = dataclasses.replace(config, battery_sensed=True)     # (the sim's board has its divider)
        self.world = load_world(world)
        self.rng = random.Random(seed)
        self.clock = SimClock(0.0)
        text_log.configure(clock=self.clock)      # the text log on sim time, as the cycle log is
        self.course = Course(self.world, seed)
        self.physics = CrawlerPhysics(self.course, self.world['start'], self.rng)
        self.echo_firmware = echo_firmware
        self.steering_servo, self.motor_servo = SimServo(), SimServo()
        self.rc_steering, self.rc_throttle = SimDecoder(), SimDecoder()
        p, c, r = self.physics, self.course, self.rng
        self.imu = SimIMU(p, r, config)
        # The VL6180X sees about 25 degrees, and reads what the real one read on the bench.
        front = SimRange(p, c, r, 0.0, BUMPER_AHEAD, 0.25, 255, 1.5, 25.0, front_reading,
                         lambda: p.bumper_height() - BUMPER_BOTTOM + FRONT_SENSOR_HEIGHT)
        back = [SimRange(p, c, r, b, forward - REAR_BEHIND, 1.3, 0xFFFF, 8, 20, height=lambda: REAR_SENSOR_HEIGHT)
                for b, forward in zip(config.rear_bearings, config.rear_offsets)]
        self.encoder = SimEncoder(p, config.counts_per_metre, config.encoder_sign)
        self.range_sensors = front, back
        self.board_on_at = None                   # when it gets its power back (None: it's on)
        self.battery_volts = 7.4                  # the electronics' pack: a test may run it down
        self.start_board(self.clock)
        self.serial = FirmwareSerial(self.firmware.uart(1), self.board)
        frame = LocalFrame(*SIM_ORIGIN)
        gps_cfg = self.world['gps']
        self.gps = SimGPS(p, r, frame, self.clock, gps_cfg.get('bias', (0.0, 0.0)), gps_cfg.get('noise', 1.0),
                          gps_cfg.get('wander', 0.02), gps_cfg.get('jump_rate', 0.002), config.gps_hz)
        self.camera = SimCamera(p, c, r, fov=camera_fov)      # the detector's view (oak.py: crop ~40)
        self.stm32 = STM32Board(BioloidMaster(self.serial))
        self.platform = CrawlerPlatform(self.stm32, self.gps, self.camera, web=web, config=config, clock=self.clock)
        self.urc = urc_script(self.firmware.uart(4), self.clock) if urc_script else None
        self.next_board = 0.0
        self.next_battery = 0.0
        self.path = []
        self.platform.sim_log = SimLog(self)

    def start_board(self, clock):
        self.firmware = Firmware(clock, echo=self.echo_firmware)
        fw = self.firmware
        urc = fw.module('urc_link').URCLink(4)
        device = fw.module('bus_device').BusDevice(1, urc)
        front, back = self.range_sensors
        self.board = fw.module('crawler_board').CrawlerBoard(
            urc, device, self.encoder, self.rc_steering, self.rc_throttle,
            self.steering_servo, self.motor_servo, self.imu, front, back,
            read_battery=lambda: int(self.battery_volts * 10 + 0.5))

    def cut_power(self, seconds, imu=True):
        """The electronics lose power for this long (imu=False: only the STM32 resets)."""
        self.board = self.serial.board = None
        self.board_on_at = self.clock() + seconds
        self.imu_lost_power = imu
        self.motor_servo.position(1500)           # no signal: the ESC stops
        self.steering_servo.position(1500)

    def power_back(self):
        started = self.board_on_at
        self.board_on_at = None
        self.encoder.start = self.physics.wheel_distance
        if self.imu_lost_power:
            self.imu.restart()
        self.start_board(lambda: self.clock() - started)
        self.serial.uart, self.serial.board = self.firmware.uart(1), self.board
        if self.urc is not None:
            self.urc.uart = self.firmware.uart(4)

    def step_physics(self):
        steering_us = self.steering_servo.pulse_us
        self.physics.step(self.PHYSICS_DT, self.motor_servo.pulse_us, steering_us and steering_us - self.STEERS_STRAIGHT + 1500)
        self.clock.advance(self.PHYSICS_DT)
        if self.board_on_at is not None and self.clock() >= self.board_on_at:
            self.power_back()
        if self.clock() >= self.next_board:
            self.next_board += self.BOARD_DT
            if self.board is not None:
                self.board.control_cycle()
        if self.board is not None and self.clock() >= self.next_battery:
            self.next_battery = self.clock() + 1.0      # (as the firmware's run() does)
            self.board.voltage_dv = self.board.read_battery()
        if self.urc is not None:
            self.urc.update()
        if self.board is not None:
            self.board.service()

    def advance(self, seconds):
        end = self.clock() + seconds
        while self.clock() < end - 1e-9:
            self.step_physics()

    def truth(self):
        p = self.physics
        return {'x': round(p.x, 3), 'y': round(p.y, 3), 'heading': round(p.heading, 1), 'speed': round(p.speed, 3)}


class SimLog:
    """What the cycle log gets from the simulator: the world (the header's `sim`) and each
    tick's true pose and whether the body hit something (the run viewer draws both)."""

    def __init__(self, sim):
        self.sim = sim
        self.bumps = sim.physics.bumps

    def header(self):
        w, mm = self.sim.world, (lambda v: int(round(v * 1000)))
        return {'world': {
            'name': w.get('name'),
            'walls': [[mm(v) for v in wall] for wall in w['walls']],
            'posts': [[mm(x), mm(y), mm(r)] for x, y, r in w['trees'] + w['snags']],
            'areas': [[mm(x), mm(y), mm(r)] for x, y, r in w['rough'] + [h[:3] for h in w['hills']]],
            'marks': [{'x': mm(c[0]), 'y': mm(c[1]), 'name': str(c[2]) if len(c) > 2 else str(i + 1), 'kind': 'cone'}
                      for i, c in enumerate(w['cones'])] +
                     [{'x': mm(d[0]), 'y': mm(d[1]), 'name': 'decoy', 'kind': 'decoy'} for d in w['decoys']],
            'start': [mm(w['start'][0]), mm(w['start'][1]), w['start'][2]]}}

    def cycle(self):
        p = self.sim.physics
        record = {'true': [int(round(p.x * 1000)), int(round(p.y * 1000)), round(p.heading, 1)]}
        if p.bumps != self.bumps:
            record['bump'] = True
            self.bumps = p.bumps
        return record


def run_sim(controller_factory, world='park', mission='RoboMagellan', seed=1, seconds=600.0, realtime=False,
            web=None, urc_options=None, on_tick=None, echo_firmware=False, camera_fov=40.0):
    """Run a mission in the sim to the end (or `seconds`). Returns (sim, controller)."""
    import time as _time
    options = dict(urc_options or {})

    def script(uart, clock):
        return ScriptedURC(uart, clock, mission, **options)

    sim = SimCrawler(world, seed, web=web, camera_fov=camera_fov, urc_script=None if web is not None else script,
                     echo_firmware=echo_firmware)
    controller = controller_factory(sim.platform, sim.clock)
    tick = controller.TICK_S
    wall_start = _time.monotonic()
    finished_at = None
    while sim.clock() < seconds:
        sim.advance(tick)
        controller.tick()
        sim.path.append((round(sim.clock(), 2), sim.physics.x, sim.physics.y))
        if on_tick:
            on_tick(sim, controller)
        if controller.finished_result is not None and finished_at is None:
            finished_at = sim.clock()
        if finished_at is not None and sim.clock() > finished_at + 2.0 and web is None:
            break
        if realtime:
            delay = sim.clock() - (_time.monotonic() - wall_start)
            if delay > 0:
                _time.sleep(delay)
    return sim, controller
