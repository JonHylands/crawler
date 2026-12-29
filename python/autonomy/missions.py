"""Missions: a short list of objectives plus a policy that picks the next goal.

When the goal stack is empty the engine asks the mission for its next goal; the policy
chooses from the remaining objectives, the time and battery left and where the robot is now.
Nothing is scripted ahead of time. Every mission keeps a reserve for the goal it must be able
to finish (the final cone; getting home).

Mission files are JSON:

    {"name": "Backyard", "type": "robomagellan", "time_limit": 900,
     "origin": [43.6532, -79.3832],          # optional: cones by lat/lon need it
     "cones": [{"name": "1", "x": 12.0, "y": 8.0, "role": "bonus", "multiplier": 0.5},
               {"name": "2", "lat": 43.65331, "lon": -79.38305, "role": "bonus", "multiplier": 0.3},
               {"name": "F", "x": 30.0, "y": -4.0, "role": "final"}],
     "geofence": [[x, y], ...]}               # optional, world metres

Types: robomagellan, waypoints, out-and-back, drive (a straight test run), touch-ahead (the cone in
view, once), by-hand (logs a person driving). "record": true records the cameras too.
x and y are metres east and north of the start (or of origin, if given).
"""

import itertools
import json
from dataclasses import dataclass, field
from typing import Optional

from .engine import Result, SUCCEEDED, FAILED, ABANDONED
from .geometry import LocalFrame, distance
from .goals import ConeObjective, Visit, Wait, GoDistance, GoToward, TouchAhead, travel_budget


@dataclass
class Objective:
    name: str
    x: float
    y: float
    role: str = 'bonus'             # bonus, final, waypoint, destination
    multiplier: float = 1.0         # RoboMagellan: the run time is multiplied by this if touched
    required: bool = False
    order: Optional[int] = None     # fixed order, if the rules want one
    touched: bool = False
    touched_at: Optional[float] = None
    attempts: int = 0
    failed: bool = False
    note: str = ''

    def to_dict(self):
        return {'name': self.name, 'x': round(self.x, 2), 'y': round(self.y, 2), 'role': self.role,
                'touched': self.touched, 'failed': self.failed}


class Mission:
    name = 'Mission'
    kind = 'mission'
    by_hand = False               # a person drives: no goals, no reflexes (ByHand)
    record = False                # record the robot's cameras (recording.py); a file's "record" sets it
    MAX_ATTEMPTS = 2

    def __init__(self, name=None, objectives=(), time_limit=None, geofence=None, frame=None,
                 start_heading=None):
        if name:
            self.name = name
        self.objectives = list(objectives)
        self.time_limit = time_limit
        self.geofence = geofence
        self.frame = frame
        self.start_heading = start_heading
        self.started = None
        self.home = None
        self.current = None           # the objective being worked on
        self.ended_reason = None
        self.log = []

    # -- the engine's questions --

    def next_goal(self, ctx):
        if self.started is None:
            self.started = ctx.now
            self.home = (ctx.pose.x, ctx.pose.y)
        return None

    def goal_finished(self, goal, result, ctx):
        obj = getattr(goal, 'objective', None)
        if obj is None:
            return
        obj.attempts += 1
        if result.ok:
            obj.touched = True
            obj.touched_at = obj.touched_at or ctx.now
        elif obj.attempts >= self.MAX_ATTEMPTS:
            obj.failed = True
            obj.note = str(result)
        self.log.append({'t': round(ctx.now, 2), 'objective': obj.name, 'result': str(result)})

    def on_condition(self, condition, reason, ctx):
        if condition in ('time_up', 'battery_low'):
            self.ended_reason = reason
            return 'end'
        return None

    def final_result(self, ctx):
        missed = [o.name for o in self.objectives if o.required and not o.touched]
        if missed:
            return Result(FAILED, 'missed {}'.format(', '.join(missed)))
        return Result(SUCCEEDED, 'all objectives done')

    def elapsed(self, ctx):
        return 0.0 if self.started is None else ctx.now - self.started

    def time_left(self, ctx):
        if self.time_limit is None or self.started is None:
            return None
        return self.time_limit - self.elapsed(ctx)

    def reserve_needed(self, ctx):
        return 0.0

    def describe(self, ctx):
        d = {'name': self.name, 'elapsed': round(self.elapsed(ctx), 1)}
        left = self.time_left(ctx)
        if left is not None:
            d['left'] = round(left, 1)
        if self.current is not None:
            d['current'] = self.current.name
        return d

    def summary(self):
        return {'name': self.name, 'kind': self.kind, 'objectives': [o.to_dict() for o in self.objectives],
                'log': self.log}


class RoboMagellan(Mission):
    """Cones: bonuses (time multipliers) and a final cone. Score = run time x the multipliers
    of the bonuses touched; any finish ranks above any non-finish. Bonuses are almost always
    worth it: one with multiplier m pays if its extra time is under T(1 - m)/m."""

    kind = 'robomagellan'
    CONE_OVERHEAD_S = 25.0          # search, approach, touch and back off, on top of driving
    RESERVE_MARGIN_S = 45.0

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.bonuses_allowed = True

    def final(self):
        for o in self.objectives:
            if o.role == 'final':
                return o
        return None

    def leg_time(self, ctx, x1, y1, x2, y2):
        return distance(x1, y1, x2, y2) / ctx.profile.cruise_speed + self.CONE_OVERHEAD_S

    def plan(self, ctx):
        """The order of the remaining cones with the best expected score."""
        final = self.final()
        bonuses = [o for o in self.objectives if o.role == 'bonus' and not o.touched and not o.failed]
        if not self.bonuses_allowed:
            bonuses = [o for o in bonuses if o.required]
        fixed = [o for o in bonuses if o.order is not None]
        elapsed = self.elapsed(ctx)
        limit = self.time_limit or float('inf')
        touched_m = 1.0
        for o in self.objectives:
            if o.role == 'bonus' and o.touched:
                touched_m *= o.multiplier
        best, best_score = [final] if final else [], None
        sx, sy = ctx.pose.x, ctx.pose.y
        for size in range(len(bonuses) + 1):
            for subset in itertools.combinations(bonuses, size):
                if any(o.required and o not in subset for o in bonuses):
                    continue
                orders = [sorted(subset, key=lambda o: o.order)] if fixed else itertools.permutations(subset)
                for order in orders:
                    route = list(order) + ([final] if final and not final.touched else [])
                    t, x, y = 0.0, sx, sy
                    for o in route:
                        cx, cy = ctx.world.corrected(o.x, o.y)
                        t += self.leg_time(ctx, x, y, cx, cy)
                        x, y = cx, cy
                    if elapsed + t + self.RESERVE_MARGIN_S > limit and size > 0:
                        continue
                    m = touched_m
                    for o in order:
                        m *= o.multiplier
                    score = (elapsed + t) * m
                    if best_score is None or score < best_score:
                        best, best_score = route, score
        return best

    def next_goal(self, ctx):
        super().next_goal(ctx)
        final = self.final()
        if final is not None and final.touched:
            return None
        route = self.plan(ctx)
        route = [o for o in route if o is not None and not o.touched and not (o.failed and o.role != 'final')]
        if not route:
            return None
        self.current = route[0]
        return ConeObjective(self.current)

    def goal_finished(self, goal, result, ctx):
        obj = getattr(goal, 'objective', None)
        super().goal_finished(goal, result, ctx)
        if obj is not None and obj.role == 'final':
            obj.failed = False      # never give up on the finish while there's time

    def reserve_needed(self, ctx):
        final = self.final()
        if final is None or final.touched:
            return 0.0
        fx, fy = ctx.world.corrected(final.x, final.y)
        return self.leg_time(ctx, ctx.pose.x, ctx.pose.y, fx, fy) + self.RESERVE_MARGIN_S

    def on_condition(self, condition, reason, ctx):
        if condition in ('reserve', 'battery_low'):
            self.bonuses_allowed = False
            return None
        if condition == 'stuck' and self.current is not None:
            self.current.attempts += 1
            if self.current.role != 'final' and self.current.attempts >= self.MAX_ATTEMPTS:
                self.current.failed = True
            return None
        return super().on_condition(condition, reason, ctx)

    def final_result(self, ctx):
        final = self.final()
        if final is not None and not final.touched:
            return Result(FAILED, 'final cone not touched')
        return Result(SUCCEEDED, 'finished in {:.1f} s, score {:.1f}'.format(*self.score(ctx)))

    def score(self, ctx):
        final = self.final()
        end = final.touched_at if final is not None and final.touched_at is not None else ctx.now
        run = end - (self.started or 0.0)
        m = 1.0
        for o in self.objectives:
            if o.role == 'bonus' and o.touched:
                m *= o.multiplier
        return run, run * m


class Waypoints(Mission):
    """Visit each waypoint in order; one that can't be reached is skipped."""

    kind = 'waypoints'

    def next_goal(self, ctx):
        super().next_goal(ctx)
        for o in self.objectives:
            if not o.touched and not o.failed:
                self.current = o
                goal = Visit(o.x, o.y, label=o.name)
                goal.objective = o
                return goal
        return None


class OutAndBack(Mission):
    """Go to a destination, dwell, and come home."""

    kind = 'out-and-back'

    def __init__(self, *args, dwell=5.0, arrive_radius=3.0, **kwargs):
        super().__init__(*args, **kwargs)
        self.dwell = dwell
        self.arrive_radius = arrive_radius
        self.stage = 'out'

    def next_goal(self, ctx):
        super().next_goal(ctx)
        dest = self.objectives[0]
        if self.stage == 'out':
            self.stage = 'dwell'
            self.current = dest
            goal = Visit(dest.x, dest.y, radius=self.arrive_radius, label=dest.name)
            goal.objective = dest
            return goal
        if self.stage == 'dwell':
            self.stage = 'home'
            return Wait(self.dwell)
        if self.stage == 'home':
            self.stage = 'done'
            self.current = None
            return Visit(self.home[0], self.home[1], radius=self.arrive_radius, label='home')
        return None

    def on_condition(self, condition, reason, ctx):
        if condition == 'battery_low':
            self.stage = 'home'         # (on the way home already: the goal was dropped, so set off again)
            return None
        return super().on_condition(condition, reason, ctx)


class OneGoal(Mission):
    """A mission that is a single goal, tried once: how that went is how the mission went."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.goal = None
        self.result = None

    def make_goal(self):
        raise NotImplementedError

    def next_goal(self, ctx):
        super().next_goal(ctx)
        if self.goal is not None:
            return None
        self.goal = self.make_goal()
        return self.goal

    def goal_finished(self, goal, result, ctx):
        super().goal_finished(goal, result, ctx)
        if goal is self.goal:
            self.result = result

    def on_condition(self, condition, reason, ctx):
        # The goal has been abandoned (stuck, say), and goal_finished isn't told.
        if self.goal is not None and self.result is None:
            self.result = Result(FAILED, reason)
        return super().on_condition(condition, reason, ctx)

    def final_result(self, ctx):
        return self.result or super().final_result(ctx)


class DriveTest(OneGoal):
    """Drive straight a distance: for checking speed control, steering trim and the encoder."""

    kind = 'drive'

    def __init__(self, *args, dist=5.0, speed=None, **kwargs):
        super().__init__(*args, **kwargs)
        self.dist = dist
        self.speed = speed              # m/s; None: the robot's cruise speed

    def make_goal(self):
        return GoDistance(self.dist, speed=self.speed)


class TouchTest(OneGoal):
    """Touch the cone it can see ahead, once, and back off (goals.TouchAhead). Needs no GPS."""

    kind = 'touch-ahead'

    def __init__(self, *args, max_range=4.0, **kwargs):
        super().__init__(*args, **kwargs)
        self.max_range = max_range

    def make_goal(self):
        return TouchAhead(self.max_range)


class ByHand(Mission):
    """A person drives with the robot's own remote control; the robot only watches and logs. The
    URC starts and pauses it like any mission, and pausing still stops the robot."""

    kind = 'by-hand'
    by_hand = True
    record = True


MISSION_TYPES = {'by-hand': ByHand, 'robomagellan': RoboMagellan, 'waypoints': Waypoints, 'out-and-back': OutAndBack,
                 'drive': DriveTest, 'touch-ahead': TouchTest}


def mission_from_dict(d):
    frame = LocalFrame(*d['origin']) if d.get('origin') else None
    objectives = []
    points = d.get('cones') or d.get('waypoints') or ([d['destination']] if d.get('destination') else [])
    for i, c in enumerate(points):
        if 'lat' in c:
            if frame is None:
                raise ValueError('{}: a point by lat/lon needs the mission\'s "origin"'.format(c.get('name', i)))
            x, y = frame.to_local(c['lat'], c['lon'])
        else:
            x, y = c['x'], c['y']
        default_role = {'robomagellan': 'bonus', 'waypoints': 'waypoint'}.get(d['type'], 'destination')
        objectives.append(Objective(str(c.get('name', i + 1)), x, y, c.get('role', default_role),
                                    c.get('multiplier', 1.0), c.get('required', False), c.get('order')))
    cls = MISSION_TYPES[d['type']]
    kwargs = dict(name=d.get('name'), objectives=objectives, time_limit=d.get('time_limit'),
                  geofence=d.get('geofence'), frame=frame, start_heading=d.get('start_heading'))
    if d['type'] == 'out-and-back':
        kwargs['dwell'] = d.get('dwell', 5.0)
    if d['type'] == 'drive':
        kwargs['dist'] = d.get('distance', 5.0)
        kwargs['speed'] = d.get('speed')
    if d['type'] == 'touch-ahead':
        kwargs['max_range'] = d.get('max_range', 4.0)
    mission = cls(**kwargs)
    if 'record' in d:
        mission.record = bool(d['record'])
    return mission


def load_mission(path):
    with open(path) as f:
        return mission_from_dict(json.load(f))
