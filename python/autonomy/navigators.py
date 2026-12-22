"""Navigators: how to move this tick.

A navigator is a small state machine with entry, execute and exit handlers per state, as in
the 2005 AvStateMachine, and per-state timeouts. It outputs an Intent (desired heading and
speed, or direct steering), never actuator values: the robot's motion model turns that into
steering and throttle (Crawler) or a gait (Roz).

The goal that owns a navigator judges success; a navigator only reports `arrived`.
"""

import math

from .engine import Intent
from .geometry import heading_difference, clamp, wrap360


class Navigator:
    """States are methods: enter_<state>, execute_<state> (returns an Intent), exit_<state>."""

    initial = 'idle'
    timeouts = {}                 # state -> seconds; on timeout, go to timeout_<state> or 'timed_out'

    def __init__(self):
        self.state = None
        self.entered = None
        self.arrived = False
        self.failed = None        # a reason, once the navigator has given up

    def goto(self, state, ctx):
        if self.state is not None:
            exit_ = getattr(self, 'exit_' + self.state, None)
            if exit_:
                exit_(ctx)
        self.state = state
        self.entered = ctx.now
        enter = getattr(self, 'enter_' + state, None)
        if enter:
            enter(ctx)

    def in_state(self, ctx):
        return ctx.now - self.entered

    def step(self, ctx):
        if self.state is None:
            self.goto(self.initial, ctx)
        limit = self.timeouts.get(self.state)
        if limit is not None and self.in_state(ctx) > limit:
            self.goto(getattr(self, 'after_timeout', {}).get(self.state, 'timed_out'), ctx)
        execute = getattr(self, 'execute_' + self.state, None)
        if execute is None:
            return Intent.stop(self.state)
        return execute(ctx)

    def execute_timed_out(self, ctx):
        self.failed = self.failed or 'timed out'
        return Intent.stop('navigator timed out')


class PointNavigator(Navigator):
    """Drive to a point: steer at it, slow down near it.

    For a robot with a turning radius (Ackermann), a point inside the turning circle can't be
    reached by steering at it: it reverses on the opposite lock first (half a three-point turn)."""

    initial = 'driving'
    timeouts = {'reversing': 6.0}
    after_timeout = {'reversing': 'driving'}

    def __init__(self, x, y, speed, radius, slow_radius=3.0, min_speed=0.2):
        super().__init__()
        self.x, self.y = x, y
        self.speed = speed
        self.radius = radius
        self.slow_radius = slow_radius
        self.min_speed = min_speed
        self.reverse_from = None

    def target_bearing(self, ctx):
        return ctx.pose.bearing_to(self.x, self.y)

    def unreachable(self, ctx):
        r = ctx.profile.turn_radius
        if r <= 0:
            return False
        rel = math.radians(abs(ctx.pose.relative_bearing_to(self.x, self.y)))
        dist = ctx.pose.distance_to(self.x, self.y)
        # In the robot's frame, on the target's side: the full-lock circle is centred r out
        # to that side. A point inside it can't be reached going forward (margin 10%).
        lateral, forward = dist * math.sin(rel), dist * math.cos(rel)
        return math.hypot(lateral - r, forward) < r * 0.9

    def execute_driving(self, ctx):
        dist = ctx.pose.distance_to(self.x, self.y)
        if dist <= self.radius:
            self.arrived = True
            return Intent(0.0, None, 0.0, 'arrived')
        if self.unreachable(ctx):
            self.goto('reversing', ctx)
            return self.execute_reversing(ctx)
        speed = self.speed
        if dist < self.slow_radius:
            speed = max(self.min_speed, self.speed * dist / self.slow_radius)
        rel = abs(ctx.pose.relative_bearing_to(self.x, self.y))
        if rel > 45:
            speed = min(speed, max(self.min_speed, self.speed * 0.6))
        return Intent(speed, self.target_bearing(ctx), None, 'to target {:.1f} m'.format(dist))

    def enter_reversing(self, ctx):
        self.reverse_from = (ctx.pose.x, ctx.pose.y)

    def execute_reversing(self, ctx):
        rel = ctx.pose.relative_bearing_to(self.x, self.y)
        backed = ctx.pose.distance_to(*self.reverse_from)
        if backed > 1.2 * ctx.profile.turn_radius or abs(rel) < 35:
            self.goto('driving', ctx)
            return Intent(0.0, None, 0.0, 'reversed')
        # Reversing with the wheels turned away from the target swings the nose toward it.
        steer = -1.0 if rel > 0 else 1.0
        return Intent(-ctx.profile.reverse_speed, None, steer, 'three-point turn')


class HeadingNavigator(Navigator):
    """Hold a heading at a speed (go distance, go until)."""

    initial = 'driving'

    def __init__(self, heading, speed):
        super().__init__()
        self.heading = heading
        self.speed = speed

    def execute_driving(self, ctx):
        return Intent(self.speed, self.heading, None, 'holding {:.0f}'.format(self.heading))


class TrackNavigator(Navigator):
    """Close on a tracked object (by id in the world model), slowing as it gets near.

    A robot with a turning radius can't fix a sideways error in the last metre, so it lines up
    first: it drives to a point `line_up` metres short of the object on the line it's coming in
    on, then closes straight in. (Turning in place, it goes straight to closing.)"""

    initial = 'lining_up'

    def __init__(self, object_id, speed, stop_at, slow_from=2.0, min_speed=0.1, line_up=1.4):
        super().__init__()
        self.object_id = object_id
        self.speed = speed
        self.stop_at = stop_at
        self.slow_from = slow_from
        self.min_speed = min_speed
        self.line_up = line_up
        self.point = None
        self.point_for = None

    def enter_lining_up(self, ctx):
        self.point = None

    def execute_lining_up(self, ctx):
        obj = self.target(ctx)
        if obj is None:
            self.failed = 'lost the object'
            return Intent.stop('lost the object')
        dist = ctx.pose.distance_to(obj.x, obj.y)
        rel = abs(ctx.pose.relative_bearing_to(obj.x, obj.y))
        if ctx.profile.turn_radius <= 0 or (dist <= self.stop_at + self.line_up + 0.3 and rel < 12):
            self.goto('tracking', ctx)
            return self.execute_tracking(ctx)
        if self.point is None or math.hypot(obj.x - self.point_for[0], obj.y - self.point_for[1]) > 0.3:
            # The line-up point: line_up short of the object, on the line from here.
            back = ctx.pose.bearing_to(obj.x, obj.y) + 180
            from .geometry import offset as _offset
            px, py = _offset(obj.x, obj.y, back, self.stop_at + self.line_up)
            self.point = PointNavigator(px, py, self.speed, 0.35, slow_radius=1.5, min_speed=self.min_speed * 1.5)
            self.point_for = (obj.x, obj.y)
        intent = self.point.step(ctx)
        if self.point.arrived:
            self.goto('tracking', ctx)
            return self.execute_tracking(ctx)
        return Intent(intent.speed, intent.heading, intent.steer, 'lining up: ' + intent.reason)

    def target(self, ctx):
        for obj in ctx.snapshot.objects:
            if obj.id == self.object_id:
                return obj
        return None

    def execute_tracking(self, ctx):
        obj = self.target(ctx)
        if obj is None:
            self.failed = 'lost the object'
            return Intent.stop('lost the object')
        dist = ctx.pose.distance_to(obj.x, obj.y)
        if dist <= self.stop_at:
            self.arrived = True
            return Intent(0.0, None, 0.0, 'close enough')
        speed = self.speed
        if dist < self.slow_from:
            speed = max(self.min_speed, self.speed * (dist - self.stop_at) / (self.slow_from - self.stop_at))
        return Intent(speed, ctx.pose.bearing_to(obj.x, obj.y), None, 'object {:.2f} m'.format(dist))


class CreepNavigator(Navigator):
    """Creep straight at a bearing until told to stop (touching)."""

    initial = 'creeping'

    def __init__(self, heading, speed):
        super().__init__()
        self.heading = heading
        self.speed = speed

    def execute_creeping(self, ctx):
        return Intent(self.speed, self.heading, None, 'creeping')


class ReverseNavigator(Navigator):
    """Reverse a distance with fixed steering."""

    initial = 'reversing'

    def __init__(self, speed, steer=0.0):
        super().__init__()
        self.speed = speed
        self.steer = steer

    def execute_reversing(self, ctx):
        return Intent(-abs(self.speed), None, self.steer, 'reversing')


class SequenceNavigator(Navigator):
    """A fixed list of moves: (seconds, speed, steer). For escapes."""

    initial = 'moving'

    def __init__(self, moves):
        super().__init__()
        self.moves = list(moves)
        self.index = 0
        self.move_started = None

    def enter_moving(self, ctx):
        self.move_started = ctx.now

    def execute_moving(self, ctx):
        while self.index < len(self.moves):
            seconds, speed, steer = self.moves[self.index]
            if ctx.now - self.move_started < seconds - 0.01:      # off the tick's edge, so replays decide the same
                return Intent(speed, None, steer, 'escape move {}'.format(self.index + 1))
            self.index += 1
            self.move_started = ctx.now
        self.arrived = True
        return Intent.stop('escape done')
