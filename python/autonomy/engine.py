"""The goal engine: a stack of goals, run one tick at a time.

The goal on top is active; interruptions are pushed on top; a goal is popped when it ends.
When the stack is empty the engine asks the mission's policy for the next goal.

- **Frames.** A parent stays under its children. When a child pops, the parent's
  `child_finished(child, result, ctx)` decides what's next: done, retry, or another sub-goal.
- **Results.** Every pop carries a status (succeeded, failed, timed_out, abandoned) and a reason.
- **Resume.** A goal that comes back to the top after an interruption gets `on_resume(ctx)`,
  to re-check its assumptions (the robot is somewhere else now).
- **Unwinding.** `signal(condition)` pops frames down to the first goal that `handles()` it,
  calling each popped goal's `cleanup()`; if none does, the mission gets it.
- **Success down the whole stack.** Every tick, every goal's `succeeded(ctx)` is checked,
  bottom first; one that has succeeded pops with everything above it.
- **Budgets.** Each goal may carry a time budget; when it runs out the goal pops timed_out.
- **Monitors** run every tick, separately from goals, and push temporary goals or signal.
- **Records.** Every transition makes one event with a reason; every tick makes a decision
  record (the stack, the navigator, the final command).
- **Determinism.** Goals never read the clock or sensors: tick(snapshot, now) passes both in.

Every push and pop goes through `_push` and `_pop`, so rare paths behave like common ones
(the 2005 Av system's failure paths skipped setup: lessons in the design doc).
"""

from dataclasses import dataclass, field
from typing import List, Optional

SUCCEEDED = 'succeeded'
FAILED = 'failed'
TIMED_OUT = 'timed_out'
ABANDONED = 'abandoned'


@dataclass
class Result:
    status: str
    reason: str = ''

    @property
    def ok(self):
        return self.status == SUCCEEDED

    def __str__(self):
        return '{}{}'.format(self.status, ': ' + self.reason if self.reason else '')


@dataclass
class Intent:
    """What to do this tick: a speed (m/s, negative to reverse) and either a compass heading
    to hold (the motion model steers to it) or a direct steering value (-1..1, + right)."""
    speed: float = 0.0
    heading: Optional[float] = None
    steer: Optional[float] = None
    reason: str = ''

    @classmethod
    def stop(cls, reason=''):
        return cls(0.0, None, 0.0, reason)

    def to_dict(self):
        d = {'speed': round(self.speed, 3)}
        if self.heading is not None:
            d['heading'] = round(self.heading, 1)
        if self.steer is not None:
            d['steer'] = round(self.steer, 3)
        if self.reason:
            d['reason'] = self.reason
        return d


@dataclass
class Push:
    goal: 'Goal'
    reason: str = ''


@dataclass
class Done:
    status: str
    reason: str = ''


@dataclass
class Exclusion:
    """A goal's word to the reflexes: an expected object is here; don't avoid it.

    Either a bearing and range from the pose's point, or (better) the object itself: a point in
    the world and its radius, with the pose. Then each reading is checked from where its sensor
    is, and the object's width up close is allowed for."""
    bearing: float = 0.0    # relative, degrees
    range: float = 0.0      # metres
    tolerance: float = 12.0
    kinds: tuple = ('depth', 'tof', 'bumper')
    x: float = None
    y: float = None
    radius: float = 0.0
    pose: object = None

    @classmethod
    def object(cls, pose, x, y, radius=0.2, tolerance=8.0, kinds=('depth', 'tof', 'bumper')):
        return cls(pose.relative_bearing_to(x, y), pose.distance_to(x, y), tolerance, kinds, x, y, radius, pose)

    def covers(self, reading):
        if reading.kind not in self.kinds or reading.range is None:
            return False
        if self.x is not None and self.pose is not None:
            import math
            from .geometry import Pose
            origin = Pose(*self.pose.project(0.0, getattr(reading, 'ahead', 0.0)), self.pose.heading)
            if reading.ahead < 0:
                origin = Pose(*self.pose.project(180.0, -reading.ahead), self.pose.heading)
            bearing = origin.relative_bearing_to(self.x, self.y)
            d = origin.distance_to(self.x, self.y)
            half = math.degrees(math.atan2(self.radius + 0.05, max(d, 0.05)))
            if abs(((reading.bearing - bearing) + 180) % 360 - 180) > self.tolerance + half + reading.fov / 2:
                return False
            return reading.range >= d - self.radius - 0.35
        if abs(((reading.bearing - self.bearing) + 180) % 360 - 180) > self.tolerance + reading.fov / 2:
            return False
        return reading.range >= self.range - 0.6


class Context:
    """What a goal gets each tick."""

    def __init__(self, snapshot, now, engine):
        self.snapshot = snapshot
        self.now = now
        self.engine = engine

    @property
    def pose(self):
        return self.snapshot.pose

    @property
    def world(self):
        return self.snapshot.world

    @property
    def profile(self):
        return self.engine.profile

    @property
    def mission(self):
        return self.engine.mission


class Goal:
    """A goal: what to achieve and how to tell it's done.

    Configuration is set in __init__ and never changes. Runtime state is made fresh by
    `start()` on every activation (in `self.phase`, `self.started`, and whatever `on_start`
    sets), so a retried goal never inherits stale state.
    """

    name = 'Goal'
    budget_s = None               # time budget, or None
    normal = frozenset()          # conditions that are normal while this goal runs ('stopped')
    interrupt = False             # pushed by a monitor, on top of whatever ran

    def __init__(self, name=None, budget_s=None):
        if name is not None:
            self.name = name
        if budget_s is not None:
            self.budget_s = budget_s
        self.phase = None
        self.started = None
        self.reason = ''
        self.navigator = None

    # -- the engine calls these --

    def start(self, ctx):
        self.phase = 'start'
        self.started = ctx.now
        self.reason = ''
        self.navigator = None
        self.on_start(ctx)

    def budget_left(self, now):
        if self.budget_s is None or self.started is None:
            return None
        return self.budget_s - (now - self.started)

    # -- goals override these --

    def on_start(self, ctx):
        pass

    def step(self, ctx):
        """An Intent, a Push of a sub-goal, or Done."""
        return Done(SUCCEEDED, 'nothing to do')

    def succeeded(self, ctx):
        """A reason string if this goal has achieved what it's for (checked every tick, for
        every goal on the stack), else None."""
        return None

    def child_finished(self, child, result, ctx):
        """A sub-goal popped. Return Done to finish, a Push for another sub-goal, or None to
        carry on stepping."""
        if not result.ok and not child.interrupt:
            return Done(result.status, '{}: {}'.format(child.name, result.reason))
        return None

    def on_resume(self, ctx):
        """Back on top after an interruption. Return a Push to do something first, or None."""
        return None

    def handles(self, condition):
        return False

    def on_condition(self, condition, reason, ctx):
        return Done(ABANDONED, reason)

    def cleanup(self, ctx):
        """Popped, for any reason: undo whatever this goal set up."""

    def exclusions(self, ctx):
        return []

    def set_phase(self, phase):
        self.phase = phase

    def describe(self, now=None):
        d = {'name': self.name, 'phase': self.phase}
        left = self.budget_left(now) if now is not None else None
        if left is not None:
            d['budget'] = round(left, 1)
        if self.navigator is not None:
            d['nav'] = self.navigator.state
        return d


class Monitor:
    """Runs every tick, outside the goal stack: pushes temporary goals or signals conditions."""

    name = 'Monitor'

    def check(self, ctx):
        pass

    def reset(self):
        pass


@dataclass
class TickOutput:
    intent: Intent
    events: List[dict] = field(default_factory=list)
    record: dict = field(default_factory=dict)
    finished: bool = False


class GoalEngine:

    MAX_TRANSITIONS = 12          # pushes and pops in one tick before giving up for this tick

    def __init__(self, mission, profile, monitors=()):
        self.mission = mission
        self.profile = profile
        self.monitors = list(monitors)
        self.stack = []
        self.events = []
        self.finished = False
        self.result = None
        self.started = None
        self.ctx = None

    # -- the stack --

    def top(self):
        return self.stack[-1] if self.stack else None

    def find(self, goal_class):
        for goal in self.stack:
            if isinstance(goal, goal_class):
                return goal
        return None

    def expects(self, condition):
        """True if some goal on the stack declares the condition normal ('stopped' while
        touching a cone is not being stuck)."""
        return any(condition in g.normal for g in self.stack)

    def exclusions(self):
        result = []
        for goal in self.stack:
            result.extend(goal.exclusions(self.ctx))
        return result

    def _event(self, kind, goal=None, reason='', **extra):
        event = {'t': round(self.ctx.now, 3), 'event': kind}
        if goal is not None:
            event['goal'] = goal.name
        if reason:
            event['reason'] = reason
        event.update(extra)
        self.events.append(event)

    def _push(self, goal, reason, interrupt=False):
        if interrupt:
            goal.interrupt = True
        self.stack.append(goal)
        goal.start(self.ctx)
        self._event('push', goal, reason, depth=len(self.stack))

    def _pop(self, goal, result):
        """Pop goal (which must be on top), then tell its parent."""
        assert self.stack and self.stack[-1] is goal
        self.stack.pop()
        try:
            goal.cleanup(self.ctx)
        finally:
            self._event('pop', goal, result.reason, status=result.status)
        parent = self.top()
        if parent is None:
            self.mission.goal_finished(goal, result, self.ctx)
            return
        answer = parent.child_finished(goal, result, self.ctx)
        if answer is None and goal.interrupt:
            answer = parent.on_resume(self.ctx)
        self._apply(parent, answer)

    def _apply(self, goal, answer):
        if answer is None:
            return
        if isinstance(answer, Push):
            self._push(answer.goal, answer.reason or 'sub-goal of {}'.format(goal.name))
        elif isinstance(answer, Done):
            self._pop(goal, Result(answer.status, answer.reason))
        else:
            raise TypeError('{} answered {!r}'.format(goal.name, answer))

    def _unwind_above(self, index, reason):
        """Pop every goal above stack[index], abandoned, without telling the parents (they
        are being unwound too, or are about to hear about it)."""
        while len(self.stack) > index + 1:
            goal = self.stack.pop()
            try:
                goal.cleanup(self.ctx)
            finally:
                self._event('pop', goal, reason, status=ABANDONED)

    # -- what monitors and goals may call --

    def push_interrupt(self, goal, reason):
        self._push(goal, reason, interrupt=True)

    def signal(self, condition, reason):
        """Unwind to the first goal (from the top) that handles condition, or to the mission."""
        self._event('signal', None, reason, condition=condition)
        for index in range(len(self.stack) - 1, -1, -1):
            goal = self.stack[index]
            if goal.handles(condition):
                self._unwind_above(index, '{}: {}'.format(condition, reason))
                self._apply(goal, goal.on_condition(condition, reason, self.ctx))
                return
        self._unwind_above(-1, '{}: {}'.format(condition, reason))
        if self.mission.on_condition(condition, reason, self.ctx) == 'end':
            self._finish(Result(ABANDONED, reason))

    def _finish(self, result):
        self._unwind_above(-1, result.reason)
        self.finished = True
        self.result = result
        self._event('mission_end', None, result.reason, status=result.status)

    # -- one tick --

    def tick(self, snapshot, now):
        self.ctx = Context(snapshot, now, self)
        self.events = []
        if self.started is None:
            self.started = now
            self._event('mission_start', None, self.mission.name)
        if self.finished:
            return TickOutput(Intent.stop('mission finished'), self.events, self.record(None), True)

        for monitor in self.monitors:
            monitor.check(self.ctx)
            if self.finished:
                break

        # Success, bottom first: a parent that has succeeded takes its children with it.
        for index, goal in enumerate(self.stack):
            reason = goal.succeeded(self.ctx)
            if reason:
                self._unwind_above(index, 'parent {} succeeded'.format(goal.name))
                self._pop(goal, Result(SUCCEEDED, reason))
                break

        # Budgets, bottom first too.
        for index, goal in enumerate(self.stack):
            left = goal.budget_left(now)
            if left is not None and left <= 0:
                self._unwind_above(index, 'parent {} out of time'.format(goal.name))
                self._pop(goal, Result(TIMED_OUT, 'budget of {:.0f} s used up'.format(goal.budget_s)))
                break

        intent = None
        for _ in range(self.MAX_TRANSITIONS):
            if self.finished:
                break
            if not self.stack:
                goal = self.mission.next_goal(self.ctx)
                if goal is None:
                    self._finish(self.mission.final_result(self.ctx))
                    break
                self._push(goal, 'mission policy')
                continue
            top = self.stack[-1]
            answer = top.step(self.ctx)
            if isinstance(answer, Intent):
                intent = answer
                break
            self._apply(top, answer)
        if intent is None:
            intent = Intent.stop('mission finished' if self.finished else 'no command this tick')
        return TickOutput(intent, self.events, self.record(intent), self.finished)

    def record(self, intent):
        now = self.ctx.now
        return {
            'stack': [g.describe(now) for g in self.stack],
            'intent': intent.to_dict() if intent is not None else None,
            'mission': self.mission.describe(self.ctx),
        }
