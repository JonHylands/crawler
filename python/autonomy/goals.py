"""The goal vocabulary: a small fixed set, so behaviour stays predictable.

Each goal drives one navigator (navigators.py) or pushes sub-goals, and judges its own
success. Object-specific details are parameters: "search for cone" is the same goal as
"search for mailbox" with a different kind.

    GoToward      drive to a point (a target region's centre)
    GoDistance    drive a distance along a heading
    Search        look for an object kind within a region (visits viewpoints)
    Approach      close on a seen object, slowing near it
    Touch         gentle contact, by the bumper sensor or from it by odometer
    BackOff       reverse away
    GetUnstuck    escalating escapes (a monitor pushes it)
    Wait          dwell
    ConeObjective the cone recipe: go toward, search, approach, touch, back off
    Visit         go to a waypoint (no object), arrival by position
"""

import math

from .engine import Goal, Intent, Push, Done, Exclusion, SUCCEEDED, FAILED, TIMED_OUT, ABANDONED
from .geometry import offset, distance, heading_difference, wrap360
from .navigators import (PointNavigator, HeadingNavigator, TrackNavigator, CreepNavigator,
                         ReverseNavigator, SequenceNavigator)


def travel_budget(dist, speed, slack=2.5, extra=20.0):
    return dist / max(speed, 0.05) * slack + extra


class GoToward(Goal):
    name = 'Go toward'

    def __init__(self, x, y, radius=None, speed=None, label='', budget_s=None):
        super().__init__(name='Go toward {}'.format(label) if label else None, budget_s=budget_s)
        self.x, self.y = x, y
        self.radius = radius
        self.speed = speed

    def on_start(self, ctx):
        radius = self.radius if self.radius is not None else ctx.profile.arrive_radius
        speed = self.speed or ctx.profile.cruise_speed
        if self.budget_s is None:
            self.budget_s = travel_budget(ctx.pose.distance_to(self.x, self.y), speed)
        self.navigator = PointNavigator(self.x, self.y, speed, radius)
        self.set_phase('driving')

    def succeeded(self, ctx):
        radius = self.navigator.radius if self.navigator else ctx.profile.arrive_radius
        if ctx.pose.distance_to(self.x, self.y) <= radius:
            return 'within {:.1f} m'.format(radius)
        return None

    def step(self, ctx):
        intent = self.navigator.step(ctx)
        if self.navigator.failed:
            return Done(FAILED, self.navigator.failed)
        self.set_phase(self.navigator.state)
        return intent


class Visit(GoToward):
    name = 'Visit'


class GoDistance(Goal):
    name = 'Go distance'

    def __init__(self, dist, heading=None, speed=None, budget_s=None):
        super().__init__(budget_s=budget_s)
        self.dist = dist
        self.heading = heading

        self.speed = speed

    def on_start(self, ctx):
        self.start_odometer = ctx.snapshot.sensors.odometer
        heading = self.heading if self.heading is not None else ctx.pose.heading
        self.start_yaw = ctx.snapshot.sensors.yaw if self.heading is None else None
        speed = self.speed or ctx.profile.cruise_speed
        if self.budget_s is None:
            self.budget_s = travel_budget(self.dist, speed)
        self.navigator = HeadingNavigator(heading, speed)
        self.set_phase('driving')

    def succeeded(self, ctx):
        if abs(ctx.snapshot.sensors.odometer - self.start_odometer) >= self.dist:
            return 'drove {:.1f} m'.format(self.dist)
        return None

    def step(self, ctx):
        # No heading given: straight on, as the IMU has it. The GPS finds out where north is on the way, and
        # holding the heading it seemed to start with would swing the robot round by the difference.
        yaw = ctx.snapshot.sensors.yaw
        if self.start_yaw is not None and yaw is not None:
            self.navigator.heading = wrap360(ctx.pose.heading + heading_difference(self.start_yaw, yaw))
        return self.navigator.step(ctx)


class Wait(Goal):
    name = 'Wait'
    normal = frozenset({'stopped'})

    def __init__(self, seconds):
        super().__init__()
        self.seconds = seconds

    def succeeded(self, ctx):
        return 'waited' if ctx.now - self.started >= self.seconds else None

    def step(self, ctx):
        self.set_phase('waiting')
        return Intent.stop('waiting')


class Search(Goal):
    """Look for an object kind in a circle. Visits viewpoints (a spiral of points round the
    centre); succeeds as soon as the world model holds such an object, confident enough,
    inside the region (checked every tick, so a cone seen on the way pops the whole search)."""

    name = 'Search'

    def __init__(self, kind, x, y, radius, min_confidence=0.5, budget_s=None):
        super().__init__(name='Search for {}'.format(kind), budget_s=budget_s)
        self.kind = kind
        self.x, self.y = x, y
        self.radius = radius
        self.min_confidence = min_confidence
        self.found = None

    def viewpoints(self, ctx):
        points = [(self.x, self.y)]
        ring = 3.0
        while ring <= self.radius + 0.01:
            count = max(4, int(2 * math.pi * ring / 3.0))
            start = ctx.pose.bearing_to(self.x, self.y) + 180   # start on the near side
            for i in range(count):
                points.append(offset(self.x, self.y, start + 360.0 * i / count, ring))
            ring += 3.0
        return points

    def on_start(self, ctx):
        self.found = None
        self.points = self.viewpoints(ctx)
        self.index = 0
        if self.budget_s is None:
            self.budget_s = 30 + 12 * len(self.points)
        self.set_phase('looking')

    def candidate(self, ctx):
        best = None
        for obj in ctx.snapshot.objects_of(self.kind, self.min_confidence):
            if distance(obj.x, obj.y, self.x, self.y) <= self.radius + 2.0:
                if best is None or obj.confidence > best.confidence:
                    best = obj
        return best

    def succeeded(self, ctx):
        obj = self.candidate(ctx)
        if obj is not None:
            self.found = obj
            return 'found {} {} at {:.1f}, {:.1f}'.format(self.kind, obj.id, obj.x, obj.y)
        return None

    def step(self, ctx):
        if self.index >= len(self.points):
            return Done(FAILED, 'no {} in {:.0f} m of the listed spot'.format(self.kind, self.radius))
        x, y = self.points[self.index]
        self.index += 1
        self.set_phase('viewpoint {}/{}'.format(self.index, len(self.points)))
        return Push(GoToward(x, y, radius=1.2, speed=ctx.profile.search_speed, label='viewpoint {}'.format(self.index)))

    def child_finished(self, child, result, ctx):
        return None     # a viewpoint that couldn't be reached: go on to the next


class Approach(Goal):
    """Close on a tracked object until it's just ahead."""

    name = 'Approach'

    def __init__(self, object_id, kind='cone', standoff=0.35, budget_s=60.0):
        super().__init__(budget_s=budget_s)
        self.object_id = object_id
        self.kind = kind
        self.standoff = standoff      # m from the bumper to the object's centre, when done

    def on_start(self, ctx):
        self.stop_at = ctx.profile.front_offset + self.standoff
        self.navigator = TrackNavigator(self.object_id, ctx.profile.approach_speed, self.stop_at)
        self.set_phase('approaching')

    def target(self, ctx):
        return self.navigator.target(ctx) if self.navigator else None

    def succeeded(self, ctx):
        obj = self.target(ctx)
        if obj is None:
            return None
        rel = abs(ctx.pose.relative_bearing_to(obj.x, obj.y))
        if ctx.pose.distance_to(obj.x, obj.y) <= self.stop_at + 0.05 and rel < 20:
            return 'in front, {:.2f} m'.format(ctx.pose.distance_to(obj.x, obj.y))
        return None

    def step(self, ctx):
        intent = self.navigator.step(ctx)
        if self.navigator.failed:
            return Done(FAILED, 'lost visual contact')
        if self.navigator.arrived:
            # Close but not lined up (an Ackermann robot can't pivot): back off and come again.
            return Done(FAILED, 'arrived off-line')
        return intent

    def exclusions(self, ctx):
        obj = self.target(ctx)
        if obj is None:
            return []
        return [Exclusion.object(ctx.pose, obj.x, obj.y, radius=ctx.profile.object_radius)]


class Touch(Goal):
    """Creep at the object until the bumper touches it, then stop: the cone must not move or
    fall over. How it knows, by what the robot's profile says its bumper sensor can do:

    - `touch_range`: the sensor reads this or less on contact.
    - `touch_from`: the sensor can't tell touching from nearly touching, but measures well a
      little further off. So measure the gap on the way in, and from `touch_from` drive the rest
      by odometer (closing), plus `touch_press`. Too few readings by then: stop and take more
      (measuring).

    Either way, if the robot's motor can stall (`motor_stalls`), up against something close with the
    wheels stopped is contact too."""

    name = 'Touch'
    normal = frozenset({'stopped'})     # pressed against the cone, or measuring, isn't being stuck
    budget_s = 25.0

    PRESSED_RANGE = 0.06      # m: the bumper this close and the wheels stopped is contact too
    PRESSED_S = 0.6
    PRESSED_M = 0.004         # m: the wheels have turned less than this meanwhile
    START_S = 1.0             # s: time to get moving, before stopped wheels mean anything
    EDGE_S = 0.01             # s: off the tick's edge, so a replay's rounded times decide the same
    GAP_READINGS = 5          # the gap is the median of at least this many
    LOST_READINGS = 6         # this many ticks in a row with nothing there: it's gone

    def __init__(self, object_id, kind='cone', max_creep=1.6):
        super().__init__()
        self.object_id = object_id
        self.kind = kind
        self.max_creep = max_creep
        self.touched = False

    def on_start(self, ctx):
        self.touched = False
        self.pressed_since = None
        self.driving_since = ctx.now
        self.contacts = []          # where each reading puts the contact, on the odometer
        self.contact_at = None      # the odometer at contact, once closing
        self.unseen = 0
        self.start_odometer = ctx.snapshot.sensors.odometer
        obj = self.target(ctx)
        heading = ctx.pose.bearing_to(obj.x, obj.y) if obj else ctx.pose.heading
        self.navigator = CreepNavigator(heading, ctx.profile.touch_speed)
        self.set_phase('creeping')

    def target(self, ctx):
        for obj in ctx.snapshot.objects:
            if obj.id == self.object_id:
                return obj
        return None

    def contact(self, ctx):
        """Why it's touching now, or None."""
        p = ctx.profile
        gaps = [r.range for r in ctx.snapshot.ranges('bumper') if r.range is not None]
        gap = min(gaps) if gaps else None
        if gap is not None and p.touch_range is not None and gap <= p.touch_range:
            return 'bumper contact'
        if p.touch_from is not None and self.measure(ctx, gap):
            return 'contact, by odometer'
        # Up against it: the bumper reads close and the wheels have stopped while creeping.
        close = self.PRESSED_RANGE if p.touch_from is None else p.bumper_min_range + 0.01
        if (p.motor_stalls and gap is not None and gap <= close
                and self.phase != 'measuring' and ctx.now - self.driving_since >= self.START_S - self.EDGE_S):
            odometer = ctx.snapshot.sensors.odometer
            if self.pressed_since is None or abs(odometer - self.pressed_odometer) >= self.PRESSED_M:
                self.pressed_since, self.pressed_odometer = ctx.now, odometer
            elif ctx.now - self.pressed_since >= self.PRESSED_S - self.EDGE_S:
                return 'bumper contact, stopped against it'
        else:
            self.pressed_since = None
        return None

    def measure(self, ctx, gap):
        """Follow the gap in. True once the odometer says the bumper has reached the object."""
        p, odometer = ctx.profile, ctx.snapshot.sensors.odometer
        self.unseen = self.unseen + 1 if gap is None else 0
        if self.unseen >= self.LOST_READINGS and (self.contacts or self.contact_at is not None):
            self.contacts, self.contact_at = [], None       # moved, or never there: look again
            self.go(ctx, 'creeping')
            return False
        if self.phase == 'closing':
            return odometer >= self.contact_at and self.unseen == 0
        if gap is None:
            return False
        if p.bumper_min_range <= gap <= 2 * p.touch_from:
            self.contacts.append(odometer + gap)
        if gap > p.touch_from:
            return False
        if len(self.contacts) >= self.GAP_READINGS:
            self.contact_at = sorted(self.contacts)[len(self.contacts) // 2] + p.touch_press
            self.go(ctx, 'closing')
        elif gap < p.bumper_min_range:
            self.contact_at = odometer + p.bumper_min_range + p.touch_press     # the most it can be
            self.go(ctx, 'closing')
        elif self.phase != 'measuring':
            self.set_phase('measuring')
        return False

    def go(self, ctx, phase):
        if self.phase == 'measuring':
            self.driving_since = ctx.now
        p = ctx.profile
        self.navigator.speed = (p.touch_close_speed or p.touch_speed) if phase == 'closing' else p.touch_speed
        self.set_phase(phase)

    def succeeded(self, ctx):
        reason = self.contact(ctx)
        if reason is not None:
            self.touched = True
        return reason

    def step(self, ctx):
        if abs(ctx.snapshot.sensors.odometer - self.start_odometer) > self.max_creep:
            return Done(FAILED, 'no contact after {:.1f} m'.format(self.max_creep))
        obj = self.target(ctx)
        if obj is not None and ctx.pose.distance_to(obj.x, obj.y) > 0.4:
            self.navigator.heading = ctx.pose.bearing_to(obj.x, obj.y)   # keep aiming while it's seen
        if self.phase == 'measuring':
            return Intent(0.0, self.navigator.heading, None, 'measuring the gap')
        return self.navigator.step(ctx)

    def exclusions(self, ctx):
        obj = self.target(ctx)
        bearing = ctx.pose.relative_bearing_to(obj.x, obj.y) if obj else 0.0
        # Everything ahead is the cone now: the bumper and close reflexes must let it come.
        return [Exclusion(bearing, 0.0, tolerance=35.0)]


class BackOff(Goal):
    name = 'Back off'
    budget_s = 15.0

    def __init__(self, dist=1.0, steer=0.0):
        super().__init__()
        self.dist = dist
        self.steer = steer

    def on_start(self, ctx):
        self.start_odometer = ctx.snapshot.sensors.odometer
        self.navigator = ReverseNavigator(ctx.profile.reverse_speed, self.steer)
        self.set_phase('reversing')

    def succeeded(self, ctx):
        if self.start_odometer - ctx.snapshot.sensors.odometer >= self.dist:
            return 'backed {:.1f} m'.format(self.dist)
        return None

    def step(self, ctx):
        for reading in ctx.snapshot.ranges('tof'):
            if abs(reading.bearing) > 120 and reading.blocked_within(ctx.profile.rear_stop_range):
                return Done(SUCCEEDED, 'something behind: backed as far as it could')
        return self.navigator.step(ctx)


class GetUnstuck(Goal):
    """Escalating escapes. A monitor pushes it; getting stuck again while it runs escalates
    it instead of pushing another."""

    name = 'Get unstuck'
    LEVELS = 3

    def __init__(self, level=1):
        super().__init__()
        self.level = level
        self.budget_s = 25.0

    def moves(self, ctx):
        p = ctx.profile
        r = p.reverse_speed
        side = 1.0 if (self.level % 2) else -1.0
        if self.level == 1:
            return [(2.0, -r, 0.0), (1.0, 0.0, 0.0)]
        if self.level == 2:
            return [(2.5, -r, side), (1.5, p.search_speed, -side), (0.5, 0.0, 0.0)]
        return [(3.0, -r, side), (3.0, p.search_speed, -side), (2.0, p.search_speed, 0.0)]

    def on_start(self, ctx):
        self.navigator = SequenceNavigator(self.moves(ctx))
        self.set_phase('level {}'.format(self.level))
        if self.level >= 2:
            x, y = ctx.pose.project(0, ctx.profile.length * 0.8)
            ctx.world.mark_blocked(x, y, 1.0, ctx.now)

    def escalate(self, ctx):
        if self.level >= self.LEVELS:
            return False
        self.level += 1
        self.started = ctx.now
        self.on_start(ctx)
        return True

    def step(self, ctx):
        intent = self.navigator.step(ctx)
        if self.navigator.arrived:
            return Done(SUCCEEDED, 'escape level {} done'.format(self.level))
        return intent


class ConeObjective(Goal):
    """The recipe every cone uses: go toward the vicinity, search, approach, touch, back off.
    The final cone ends after the touch. Failures expand into retries within the budget."""

    name = 'Cone'
    APPROACH_TRIES = 3
    TOUCH_TRIES = 3

    def __init__(self, objective, search_radius=6.0, budget_s=None):
        super().__init__(name='Cone {}'.format(objective.name), budget_s=budget_s)
        self.objective = objective
        self.search_radius = search_radius

    def on_start(self, ctx):
        self.listed = (self.objective.x, self.objective.y)
        self.cx, self.cy = ctx.world.corrected(*self.listed)
        self.object_id = None
        self.approach_tries = 0
        self.touch_tries = 0
        self.touched = False
        self.backed = False
        self.set_phase('toward')
        known = self.known_cone(ctx)
        if known is not None:            # a retry, or seen on the way: no need to go and look
            self.object_id = known.id
            self.set_phase('approach')
        if self.budget_s is None:
            self.budget_s = travel_budget(ctx.pose.distance_to(self.cx, self.cy), ctx.profile.cruise_speed) + 120

    def handles(self, condition):
        # The reserve is kept for the final cone: don't unwind the final cone itself.
        return condition == 'reserve' and self.objective.role == 'final'

    def on_condition(self, condition, reason, ctx):
        return None     # carry on: step() pushes this phase's sub-goal again

    def step(self, ctx):
        if self.phase == 'toward':
            return Push(GoToward(self.cx, self.cy, radius=2.5, label='cone {}'.format(self.objective.name)))
        if self.phase == 'search':
            return Push(Search('cone', self.cx, self.cy, self.search_radius))
        if self.phase == 'approach':
            self.approach_tries += 1
            return Push(Approach(self.object_id))
        if self.phase == 'touch':
            self.touch_tries += 1
            return Push(Touch(self.object_id))
        if self.phase == 'back off':
            return Push(BackOff(1.0))
        if self.phase == 'done':
            return Done(SUCCEEDED, 'touched')
        return Done(FAILED, 'unknown phase {}'.format(self.phase))

    def known_cone(self, ctx):
        """A confident cone near the search centre, if the world model already has one."""
        best = None
        for obj in ctx.snapshot.objects_of('cone', 0.5):
            if distance(obj.x, obj.y, self.cx, self.cy) <= self.search_radius + 2:
                if best is None or distance(obj.x, obj.y, ctx.pose.x, ctx.pose.y) < distance(best.x, best.y, ctx.pose.x, ctx.pose.y):
                    best = obj
        return best

    def child_finished(self, child, result, ctx):
        if child.interrupt:
            return None
        if isinstance(child, GoToward):
            # Arrived or not (blocked, out of time), look from wherever it got to.
            cone = self.known_cone(ctx)
            if cone is not None:
                self.object_id = cone.id
                self.set_phase('approach')
            else:
                self.set_phase('search')
        elif isinstance(child, Search):
            if result.ok and child.found is not None:
                self.object_id = child.found.id
                self.set_phase('approach')
            else:
                return Done(FAILED, result.reason)
        elif isinstance(child, Approach):
            if result.ok:
                self.set_phase('touch')
            elif self.approach_tries >= self.APPROACH_TRIES:
                return Done(FAILED, 'approach failed {} times: {}'.format(self.approach_tries, result.reason))
            elif result.reason == 'arrived off-line':
                return Push(BackOff(1.2, steer=0.6))
            else:
                self.set_phase('search')
        elif isinstance(child, Touch):
            if result.ok:
                self.touched = True
                self.objective.touched = True
                self.objective.touched_at = ctx.now
                obj = child.target(ctx)
                if obj is not None:
                    ctx.world.learn_offset(self.listed[0], self.listed[1], obj.x, obj.y)
                self.set_phase('done' if self.objective.role == 'final' else 'back off')
            elif self.touch_tries >= self.TOUCH_TRIES:
                return Done(FAILED, 'touch failed {} times: {}'.format(self.touch_tries, result.reason))
            else:
                return Push(BackOff(1.0))
        elif isinstance(child, BackOff):
            if self.touched:
                self.set_phase('done')
            else:
                self.set_phase('approach' if self.object_id is not None else 'search')
        return None

    def on_resume(self, ctx):
        # After an escape the cone may be behind us: approach from where we are now.
        if self.phase in ('approach', 'touch') and self.object_id is not None:
            self.set_phase('approach')
        return None

    def describe(self, now=None):
        d = super().describe(now)
        if self.object_id is not None:
            d['object'] = self.object_id
        return d


class TouchAhead(Goal):
    """Touch the cone in plain view ahead, once: for a first try, or indoors. It doesn't set off until it
    has seen a cone well, and doesn't search or try again: whatever goes wrong, it stops there."""

    name = 'Touch the cone ahead'
    LOOK_S = 5.0                # to see one, standing still
    SIGHTINGS = 10
    WITHIN = 25.0               # degrees either side of straight ahead
    MAX_CREEP = 0.8             # m, once it's just ahead

    def __init__(self, max_range=4.0, back_off=0.5, budget_s=60.0):
        super().__init__(budget_s=budget_s)
        self.max_range = max_range
        self.back_off = back_off

    def on_start(self, ctx):
        self.object_id = None
        self.touched = False
        self.looking_since = ctx.now
        self.set_phase('looking')

    def cone(self, ctx):
        """The nearest cone seen well, ahead and near enough."""
        ahead = [o for o in ctx.snapshot.objects_of('cone', 0.8)
                 if o.sightings >= self.SIGHTINGS and abs(ctx.pose.relative_bearing_to(o.x, o.y)) <= self.WITHIN
                 and ctx.pose.distance_to(o.x, o.y) <= self.max_range]
        return min(ahead, key=lambda o: ctx.pose.distance_to(o.x, o.y), default=None)

    def step(self, ctx):
        if self.phase == 'looking':
            cone = self.cone(ctx)
            if cone is not None:
                self.object_id = cone.id
                self.set_phase('approach')
            elif ctx.now - self.looking_since > self.LOOK_S:
                return Done(FAILED, 'no cone seen within {:.0f} m ahead'.format(self.max_range))
            else:
                return Intent(0.0, None, 0.0, 'looking for a cone')
        if self.phase == 'approach':
            return Push(Approach(self.object_id))
        if self.phase == 'touch':
            return Push(Touch(self.object_id, max_creep=self.MAX_CREEP))
        if self.phase == 'back off':
            return Push(BackOff(self.back_off))
        return Done(SUCCEEDED, 'touched the cone')

    def child_finished(self, child, result, ctx):
        if child.interrupt:
            return None
        if not result.ok and not self.touched:
            return Done(FAILED, '{}: {}'.format(child.name.lower(), result.reason))
        if isinstance(child, Approach):
            self.set_phase('touch')
        elif isinstance(child, Touch):
            self.touched = True
            self.set_phase('back off')
        elif isinstance(child, BackOff):
            self.set_phase('done')
        return None
