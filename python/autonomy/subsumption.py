"""Subsumption reflexes under every goal (after David Anderson).

All layers update every tick. The highest-priority layer that triggers controls the robot;
the lowest (the active goal's navigator) always triggers. Goals configure the reflexes: an
`Exclusion` from a goal ("the cone I'm approaching is at this bearing and range") makes the
avoiders ignore the readings that are that object.

After arbitration, guards check the winning intent: the rear guard stops any reversing toward
something close behind, and the speed limit caps everything.

Layers, highest first (a robot may leave any out):

    Failsafe      the platform isn't in AUTONOMOUS (URC pause, RC, link lost): stop
    Bumper        something touching close ahead: back away
    CloseAvoid    something close ahead (ToF): slow and steer away
    FarAvoid      something in the path (depth grid): steer to the side with more room
    Geofence      outside, or heading out of, the mission's boundary: turn back in
    Navigator     the goal engine's intent
"""

import math

from .engine import Intent
from .geometry import clamp, wrap360


class Layer:
    name = 'layer'

    def propose(self, ctx, below, exclusions):
        """An Intent to take control, or None. `below` is the navigator's intent."""
        return None


def _visible(readings, exclusions):
    return [r for r in readings if not any(e.covers(r) for e in exclusions)]


class Failsafe(Layer):
    name = 'failsafe'

    def propose(self, ctx, below, exclusions):
        if ctx.snapshot.mode != 'AUTONOMOUS':
            return Intent.stop('platform {}'.format(ctx.snapshot.mode))
        return None


class Bumper(Layer):
    """Something right at the front while going forward: back away straight."""
    name = 'bumper'

    def propose(self, ctx, below, exclusions):
        if below.speed <= 0:
            return None
        p = ctx.profile
        for r in _visible(ctx.snapshot.ranges('bumper'), exclusions):
            if r.blocked_within(p.stop_range):
                return Intent(-p.reverse_speed * 0.7, None, 0.0, '{} at {:.2f} m'.format(r.name, r.range))
        return None


class CloseAvoid(Layer):
    """ToF sensors ahead (Roz's five, or any forward ToF): slow down and turn away."""
    name = 'close avoid'

    def __init__(self, cone=60.0):
        self.cone = cone

    def propose(self, ctx, below, exclusions):
        if below.speed <= 0:
            return None
        p = ctx.profile
        ahead = [r for r in _visible(ctx.snapshot.ranges('tof'), exclusions) if abs(r.bearing) <= self.cone]
        close = [r for r in ahead if r.blocked_within(p.slow_range * 0.5)]
        if not close:
            return None
        nearest = min(close, key=lambda r: r.range)
        turn = -40.0 if nearest.bearing >= 0 else 40.0
        return Intent(min(below.speed, p.search_speed * 0.6), wrap360(ctx.pose.heading + turn), None,
                      '{} at {:.2f} m'.format(nearest.name, nearest.range))


class FarAvoid(Layer):
    """Depth sectors in the path: steer toward the side with more room, slowing.

    It also remembers what the depth grid saw for a few seconds, in the smooth local frame. A
    robot that can't turn in place swings its nose sideways when it turns, into things that are
    already outside the camera's view (the end of a hedge it's going round): while remembered
    obstacles are close on the side it wants to turn to, it holds its heading instead."""
    name = 'far avoid'
    MEMORY_S = 4.0
    SIDE_CLEARANCE = 0.6          # m beyond half the robot's width

    def __init__(self, path_half_width=22.0, turn=35.0):
        self.path_half_width = path_half_width
        self.turn = turn
        self.memory = []          # [x, y, t] in the local frame

    def remember(self, ctx, sectors):
        local = ctx.snapshot.local
        camera = type(local)(*local.project(0.0, ctx.profile.camera_ahead), local.heading)
        t = ctx.snapshot.t
        self.memory = [m for m in self.memory if t - m[2] < self.MEMORY_S]
        for s in sectors:
            if s.range is not None and s.range < ctx.profile.slow_range * 1.5:
                x, y = camera.project(s.bearing, s.range)
                self.memory.append([x, y, t])
        if len(self.memory) > 600:
            self.memory = self.memory[-600:]

    def side_blocked(self, ctx, side):
        """A remembered obstacle beside the nose, on that side (+1 right, -1 left)?"""
        local = ctx.snapshot.local
        p = ctx.profile
        reach = p.width / 2 + self.SIDE_CLEARANCE
        for x, y, _ in self.memory:
            rel = local.relative_bearing_to(x, y)
            if (rel > 0) != (side > 0) or not 15 <= abs(rel) <= 110:
                continue
            d = local.distance_to(x, y)
            lateral = d * abs(math.sin(math.radians(rel)))
            ahead = d * math.cos(math.radians(rel))
            if lateral < reach + p.turn_radius * 0.5 and -0.2 < ahead < p.front_offset + 1.0:
                return True
        return False

    def propose(self, ctx, below, exclusions):
        sectors = _visible(ctx.snapshot.ranges('depth'), exclusions)
        self.remember(ctx, sectors)
        if below.speed <= 0:
            return None
        p = ctx.profile
        want_turn = 0.0
        if below.heading is not None:
            want_turn = ((below.heading - ctx.pose.heading) + 180) % 360 - 180
        elif below.steer is not None:
            want_turn = below.steer * 90
        ahead = self.in_path_intent(ctx, below, sectors)
        if ahead is not None:
            return ahead
        if abs(want_turn) > 12 and self.side_blocked(ctx, 1 if want_turn > 0 else -1):
            return Intent(min(below.speed, p.search_speed), ctx.pose.heading, None,
                          'holding heading: something close on the {}'.format('right' if want_turn > 0 else 'left'))
        return None

    def in_path_intent(self, ctx, below, sectors):
        p = ctx.profile
        if not sectors:
            return None
        # The path: where the navigator wants to go, relative to the nose.
        want = 0.0
        if below.heading is not None:
            want = ((below.heading - ctx.pose.heading) + 180) % 360 - 180
            want = clamp(want, -35.0, 35.0)
        in_path = [s for s in sectors if abs(s.bearing - want) <= self.path_half_width + s.fov / 2
                   and s.blocked_within(p.slow_range)]
        if not in_path:
            return None
        nearest = min(in_path, key=lambda s: s.range)

        def room(side):
            ranges = [s.range if s.range is not None else s.max_range
                      for s in sectors if (s.bearing > 0) == (side > 0) and abs(s.bearing) > 5]
            return min(ranges) if ranges else 0.0

        side = 1.0 if room(1) >= room(-1) else -1.0
        if p.turn_radius > 0 and nearest.range < max(0.35, p.turn_radius * 0.6):
            # Too close to steer round going forward: back up, swinging the nose toward the room.
            return Intent(-p.reverse_speed * 0.7, None, -side,
                          'obstacle {:.2f} m ahead: backing to the {}'.format(nearest.range, 'right' if side > 0 else 'left'))
        speed = min(below.speed, max(p.touch_speed * 2, p.cruise_speed * nearest.range / p.slow_range))
        return Intent(speed, wrap360(ctx.pose.heading + side * self.turn), None,
                      'obstacle {:.1f} m at {:+.0f}: going {}'.format(nearest.range, nearest.bearing,
                                                                      'right' if side > 0 else 'left'))


class Geofence(Layer):
    """Keep inside a polygon (world metres). Near the edge and heading out: turn back in."""
    name = 'geofence'

    def __init__(self, polygon, margin=1.5):
        self.polygon = polygon
        self.margin = margin
        xs = [p[0] for p in polygon]
        ys = [p[1] for p in polygon]
        self.centre = (sum(xs) / len(xs), sum(ys) / len(ys))

    def inside(self, x, y):
        inside = False
        n = len(self.polygon)
        for i in range(n):
            x1, y1 = self.polygon[i]
            x2, y2 = self.polygon[(i + 1) % n]
            if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1:
                inside = not inside
        return inside

    def propose(self, ctx, below, exclusions):
        pose = ctx.pose
        ahead = pose.project(0, self.margin)
        if self.inside(pose.x, pose.y) and self.inside(*ahead):
            return None
        home = pose.bearing_to(*self.centre)
        return Intent(min(abs(below.speed) or ctx.profile.search_speed, ctx.profile.search_speed), home, None,
                      'geofence: turning back in')


class Arbiter:
    """Runs the layers, highest first, then the guards."""

    def __init__(self, layers):
        self.layers = list(layers)

    def decide(self, ctx, navigator_intent, exclusions):
        winner, intent = 'navigator', navigator_intent
        for layer in self.layers:
            proposal = layer.propose(ctx, navigator_intent, exclusions)
            if proposal is not None:
                winner, intent = layer.name, proposal
                break
        intent, guard = self.guard(ctx, intent)
        return intent, winner, guard

    def guard(self, ctx, intent):
        p = ctx.profile
        if intent.speed < 0:
            for r in ctx.snapshot.ranges('tof'):
                if abs(r.bearing) > 120 and r.blocked_within(p.rear_stop_range):
                    return Intent.stop('rear guard: {} at {:.2f} m'.format(r.name, r.range)), 'rear guard'
        limit = max(p.cruise_speed, p.reverse_speed)
        if abs(intent.speed) > limit:
            intent = Intent(clamp(intent.speed, -limit, limit), intent.heading, intent.steer, intent.reason)
        return intent, None


def default_layers(geofence=None):
    layers = [Failsafe(), Bumper(), CloseAvoid(), FarAvoid()]
    if geofence:
        layers.append(Geofence(geofence))
    return layers
