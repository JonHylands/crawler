"""Subsumption reflexes under every goal (after David Anderson).

All layers update every tick. The highest-priority layer that triggers controls the robot;
the lowest (the active goal's navigator) always triggers. Goals configure the reflexes: an
`Exclusion` from a goal ("the cone I'm approaching is at this bearing and range") makes the
avoiders ignore the readings that are that object.

After arbitration, guards check the winning intent: the rear guard stops any reversing toward
something close behind, and the speed limit caps everything.

Layers, highest first (a robot may leave any out):

    Failsafe      the platform isn't in AUTONOMOUS (URC pause, RC, link lost): stop
    Tilt          leaning or climbing too steeply: turn down the slope, or back off it
    Bumper        something touching close ahead: back away
    CloseAvoid    something close ahead (ToF): slow and steer away
    FarAvoid      something in the path (depth grid): steer to the side with more room
    Geofence      outside, or heading out of, the mission's boundary: turn back in
    Navigator     the goal engine's intent
"""

import math
from dataclasses import replace

from .engine import Intent
from .geometry import clamp, wrap180, wrap360


class Layer:
    name = 'layer'

    def propose(self, ctx, below, exclusions):
        """An Intent to take control, or None. `below` is the navigator's intent."""
        return None

    def adjust(self, ctx, intent):
        """The winning intent, changed if this layer can't allow it as it is."""
        return intent

    def limit(self, ctx):
        """A speed limit for now (m/s), or None. Asked every tick, whichever layer won."""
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


class Tilt(Layer):
    """Keep it from tipping over, by the IMU's pitch and roll. Leaning sideways too far: turn down
    the slope, or up it, never right round on ground too steep to turn on. Further, or too
    steep a climb or drop: back out the way it came, then go round to one side. Before any of that,
    it slows as it leans (`limit`), and no layer may steer it across a slope that would lean it too
    far (`adjust`)."""
    name = 'tilt'

    SMOOTH = 0.2              # per tick: a bump isn't a slope
    EASED = 4.0               # degrees under the limit: enough
    TOO_FAR = 1.3             # times max_lean: don't turn, back out
    LEVEL = 0.3               # of a limit: no need to slow
    SLOWEST = 0.35            # of cruise_speed, at the limit
    BACK_M = 0.6              # back at least this far...
    BACK_MOST = 3.0           # (at most this far, for this long: something may be behind)
    BACK_S = 12.0
    ASIDE_M = 1.8             # ...then this far off to the side
    ASIDE = 65.0              # degrees, and each time on the same hill more, so further down it
    ASIDE_MORE = 30.0
    ASIDE_MOST = 125.0
    HILL = 8.0                # degrees: less isn't worth steering for
    AGAIN_M = 15.0            # driven since the last time: a new hill

    def __init__(self):
        self.pitch = self.lean = 0.0
        self.phase = None         # None, 'turning', 'backing', 'aside'
        self.tries, self.tried_at = 0, None
        self.odometer = self.heading = self.since = 0.0

    def limit(self, ctx):
        """The speed limit for how it leans now, or None. Called every tick."""
        p, s = ctx.profile, ctx.snapshot.sensors
        if p.max_climb is None or p.max_lean is None:
            return None
        self.pitch += (s.pitch - self.pitch) * self.SMOOTH
        self.lean += (s.roll - self.lean) * self.SMOOTH
        share = max(abs(self.pitch) / p.max_climb, abs(self.lean) / p.max_lean)
        if share <= self.LEVEL:
            return None
        return p.cruise_speed * max(self.SLOWEST, 1 - (1 - self.SLOWEST) * (share - self.LEVEL) / (1 - self.LEVEL))

    def hill(self, ctx):
        """(steepness in degrees, the heading straight down it), from the smoothed pitch and roll."""
        up, down_right = math.tan(math.radians(self.pitch)), math.tan(math.radians(self.lean))
        return (math.degrees(math.atan(math.hypot(up, down_right))),
                wrap360(ctx.pose.heading + math.degrees(math.atan2(down_right, -up))))

    def along(self, ctx, wanted):
        """Straight up or down the hill, whichever is nearer `wanted`. Where turning round would lean
        it too far on the way, whichever it's facing."""
        steep, down = self.hill(ctx)
        if wanted is None or steep > ctx.profile.max_lean * 0.9:
            wanted = ctx.pose.heading
        return wrap360(down + 180) if abs(wrap180(wanted - down)) > 90 else down

    def adjust(self, ctx, intent):
        p = ctx.profile
        if p.max_climb is None or p.max_lean is None or intent.heading is None or intent.speed <= 0:
            return intent
        steep, _ = self.hill(ctx)
        most = math.tan(math.radians(p.max_lean * 0.9)) / max(1e-6, math.tan(math.radians(steep)))
        if steep < self.HILL or most >= 1:
            return intent
        straight = self.along(ctx, intent.heading)
        off, allowed = wrap180(intent.heading - straight), math.degrees(math.asin(most))
        if abs(off) <= allowed:
            return intent
        return Intent(intent.speed, wrap360(straight + math.copysign(allowed, off)), intent.steer,
                      intent.reason + ', not across the slope')

    def go(self, ctx, phase):
        self.phase, self.odometer, self.since = phase, ctx.snapshot.sensors.odometer, ctx.now

    def propose(self, ctx, below, exclusions):
        p, odometer = ctx.profile, ctx.snapshot.sensors.odometer
        if p.max_climb is None or p.max_lean is None or below.speed == 0:
            return None
        lean, climb = abs(self.lean), abs(self.pitch)
        slow = p.cruise_speed * self.SLOWEST
        downhill = 1.0 if self.lean > 0 else -1.0
        if self.phase != 'backing' and below.speed > 0:
            steep, down = self.hill(ctx)
            facing_up = abs(wrap180(ctx.pose.heading - down)) > 90
            if climb > p.max_climb or lean > p.max_lean * self.TOO_FAR or (facing_up and steep > p.max_climb):
                # Go round on the low side; straight up or down, whichever side it wants to go.
                side = downhill if lean > 5 else 1.0
                if lean <= 5 and below.heading is not None and ((below.heading - ctx.pose.heading) + 180) % 360 < 180:
                    side = -1.0
                again = self.tried_at is not None and odometer - self.tried_at < self.AGAIN_M
                self.tries, self.tried_at = (self.tries + 1 if again else 1), odometer
                off = min(self.ASIDE_MOST, self.ASIDE + self.ASIDE_MORE * (self.tries - 1))
                self.heading = wrap360(ctx.pose.heading + side * off)
                self.go(ctx, 'backing')
            elif lean > p.max_lean and self.phase is None:
                self.go(ctx, 'turning')
        if self.phase == 'backing':
            back = self.odometer - odometer
            if back < self.BACK_M or self.hill(ctx)[0] > p.max_lean * 0.9:      # to where it can turn
                if back < self.BACK_MOST and ctx.now - self.since < self.BACK_S:
                    return Intent(-slow, None, 0.0, 'too steep ({:.0f} up, {:.0f} over): backing out'.format(self.pitch, self.lean))
            self.go(ctx, 'aside')
        if self.phase == 'aside':
            if odometer - self.odometer < self.ASIDE_M * self.tries and lean <= p.max_lean and not self.in_the_way(ctx, self.heading):
                return Intent(slow, self.heading, None, 'going round the steep part')
            self.phase = None
        if self.phase == 'turning':
            if lean > p.max_lean - self.EASED and not self.in_the_way(ctx):
                return Intent(slow, self.along(ctx, below.heading), None,
                              'leaning {:.0f}: turning along the slope'.format(self.lean))
            self.phase = None
        return None

    def in_the_way(self, ctx, heading=None):
        """Something close the way it's going (ahead, or on `heading`), or very close ahead: leave
        the driving to the avoiders."""
        p = ctx.profile
        toward = 0.0 if heading is None else wrap180(heading - ctx.pose.heading)
        return any((abs(wrap180(r.bearing - toward)) < 30 and r.blocked_within(p.slow_range * 0.6)) or
                   (abs(r.bearing) < 30 and r.blocked_within(p.slow_range * 0.3))
                   for r in ctx.snapshot.ranges('depth'))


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

    It also remembers what the depth grid saw, in the smooth local frame. A robot that can't turn
    in place swings its nose sideways when it turns, into things that are already outside the
    camera's view (the end of a hedge it's going round): while remembered obstacles are close on
    the side it wants to turn to, it holds its heading instead.

    A point is remembered until the robot has driven past it (behind the rear bumper, or out of
    reach), not for a fixed time: a slow turn round the end of a wall takes as long as it takes.
    Where the camera now sees something farther off, what it remembered nearer there is dropped.

    One reading isn't enough: stereo sees things that aren't there for a frame (Crawler, 2026-12-28). It has to be
    there in the reading before too, in that sector or the next one."""
    name = 'far avoid'
    MAX_AGE_S = 60.0              # a backstop: the local frame is good for this long, standing still
    BEHIND = 0.5                  # m behind the rear bumper: passed
    BEYOND = 1.0                  # m beyond the depth range it remembers: out of reach
    CELL = 0.1                    # m: one point per cell
    CLEAR_FROM = 0.6              # m from the camera: closer, it can't vouch for clear space
    CLEAR_MARGIN = 0.3            # m short of a sector's reading counts as seen clear
    SIDE_CLEARANCE = 0.6          # m beyond half the robot's width
    PATH_MARGIN = 0.25            # m beyond half the robot's width: closer to its path than this is in the way

    SAME = 0.5                    # m: a range within this of the one before is the same thing

    def __init__(self, path_half_width=22.0, turn=35.0):
        self.path_half_width = path_half_width
        self.turn = turn
        self.memory = {}          # cell: [x, y, t] in the local frame
        self.before = None        # the last reading: [(bearing, range)]

    def confirmed(self, seen):
        """The sectors, without the ranges that weren't there in the reading before."""
        before, self.before = self.before, [(s.bearing, s.range) for s in seen if s.range is not None]
        if before is None:
            return seen           # the first reading: nothing to go by
        return [s if s.range is None or any(abs(wrap180(s.bearing - b)) <= 1.5 * s.fov and abs(s.range - r) <= self.SAME
                                            for b, r in before)
                else replace(s, range=None) for s in seen]

    def remember(self, ctx, sectors, seen):
        local = ctx.snapshot.local
        p = ctx.profile
        camera = type(local)(*local.project(0.0, p.camera_ahead), local.heading)
        t = ctx.snapshot.t
        remember_within = p.slow_range * 1.5
        behind = -(p.length - p.front_offset) - self.BEHIND
        beyond = remember_within + p.camera_ahead + self.BEYOND
        kept = {}
        for cell, m in self.memory.items():
            if t - m[2] > self.MAX_AGE_S:
                continue
            d = local.distance_to(m[0], m[1])
            if d > beyond or d * math.cos(math.radians(local.relative_bearing_to(m[0], m[1]))) < behind:
                continue           # driven past it
            if self.seen_clear(camera, m, seen):
                continue
            kept[cell] = m
        for s in sectors:
            if s.range is not None and s.range < remember_within:
                x, y = camera.project(s.bearing, s.range)
                kept[(round(x / self.CELL), round(y / self.CELL))] = [x, y, t]
        self.memory = kept

    def seen_clear(self, camera, point, seen):
        """Does a sector the camera sees now show clear space where this point is?"""
        d = camera.distance_to(point[0], point[1])
        if d < self.CLEAR_FROM:
            return False
        rel = camera.relative_bearing_to(point[0], point[1])
        for s in seen:
            # No reading isn't proof of clear space: stereo finds nothing on a plain fence either.
            if s.range is not None and abs(((rel - s.bearing) + 180) % 360 - 180) <= s.fov / 2:
                if d < s.range - self.CLEAR_MARGIN:
                    return True
        return False

    @staticmethod
    def expected(local, x, y, exclusions):
        """Is this remembered point the object a goal is closing on (its exclusions)? Worked out
        relative to the robot, so the world pose and the local frame can differ."""
        rel = local.relative_bearing_to(x, y)
        d = local.distance_to(x, y)
        for e in exclusions:
            if 'depth' not in e.kinds:
                continue
            if e.x is not None:
                ox, oy = local.project(e.bearing, e.range)
                if math.hypot(x - ox, y - oy) <= e.radius + 0.35:
                    return True
            elif abs(((rel - e.bearing) + 180) % 360 - 180) <= e.tolerance and d >= e.range - 0.6:
                return True
        return False

    def side_blocked(self, ctx, side, exclusions=()):
        """A remembered obstacle beside the nose, on that side (+1 right, -1 left)?"""
        local = ctx.snapshot.local
        p = ctx.profile
        reach = p.width / 2 + self.SIDE_CLEARANCE
        for x, y, _ in self.memory.values():
            if exclusions and self.expected(local, x, y, exclusions):
                continue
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
        seen = self.confirmed(ctx.snapshot.ranges('depth'))
        sectors = _visible(seen, exclusions)
        self.remember(ctx, sectors, seen)
        if below.speed <= 0:
            return None
        p = ctx.profile
        want_turn = 0.0
        if below.heading is not None:
            want_turn = ((below.heading - ctx.pose.heading) + 180) % 360 - 180
        elif below.steer is not None:
            want_turn = below.steer * 90
        ahead = self.in_path_intent(ctx, below, sectors, exclusions=exclusions)
        if ahead is not None:
            return ahead
        if abs(want_turn) > 12 and self.side_blocked(ctx, 1 if want_turn > 0 else -1, exclusions):
            blocked = 1 if want_turn > 0 else -1
            # Holding the heading means going straight on: that path has to be clear too.
            ahead = self.in_path_intent(ctx, below, sectors, want=0.0, not_side=blocked, exclusions=exclusions)
            if ahead is not None:
                return ahead
            return Intent(min(below.speed, p.search_speed), ctx.pose.heading, None,
                          'holding heading: something close on the {}'.format('right' if want_turn > 0 else 'left'))
        return None

    def in_path_intent(self, ctx, below, sectors, want=None, not_side=0, exclusions=()):
        """Something in the path (toward `want`, relative degrees; default where the navigator
        wants to go): steer round it, to the side with more room (not toward something remembered
        close beside the nose, or `not_side`, unless the other side is blocked too)."""
        p = ctx.profile
        if not sectors:
            return None
        if want is None:
            want = 0.0
            if below.heading is not None:
                want = ((below.heading - ctx.pose.heading) + 180) % 360 - 180
                want = clamp(want, -35.0, 35.0)
        half = p.width / 2 + self.PATH_MARGIN

        def aside(s):
            """How far to the side of the path it is (m), at the nearest edge of its sector."""
            return s.range * math.sin(math.radians(max(0.0, abs(s.bearing - want) - s.fov / 2)))

        in_path = [s for s in sectors if abs(s.bearing - want) <= self.path_half_width + s.fov / 2
                   and s.blocked_within(p.slow_range) and aside(s) < half]
        if not in_path:
            return None
        nearest = min(in_path, key=lambda s: s.range)

        def room(side):
            ranges = [s.range if s.range is not None else s.max_range
                      for s in sectors if (s.bearing > 0) == (side > 0) and abs(s.bearing) > 5]
            return min(ranges) if ranges else 0.0

        side = 1.0 if room(1) >= room(-1) else -1.0
        if (side == not_side or self.side_blocked(ctx, side, exclusions)) and not self.side_blocked(ctx, -side, exclusions):
            side = -side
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
        limit = max(p.cruise_speed, p.reverse_speed)
        for layer in self.layers:
            limit = min(limit, layer.limit(ctx) or limit)
        for layer in self.layers:
            intent = layer.adjust(ctx, intent)
        if intent.speed < 0:
            for r in ctx.snapshot.ranges('tof'):
                if abs(r.bearing) > 120 and r.blocked_within(p.rear_stop_range):
                    return Intent.stop('rear guard: {} at {:.2f} m'.format(r.name, r.range)), 'rear guard'
        if abs(intent.speed) > limit:
            intent = Intent(clamp(intent.speed, -limit, limit), intent.heading, intent.steer, intent.reason)
        return intent, None


def default_layers(geofence=None):
    layers = [Failsafe(), Bumper(), Tilt(), CloseAvoid(), FarAvoid()]
    if geofence:
        layers.append(Geofence(geofence))
    return layers
