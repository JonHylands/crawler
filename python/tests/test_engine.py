"""The goal engine: the stack, success checked all the way down, budgets, interrupts, and
unwinding on conditions."""

import pytest

from autonomy.engine import (ABANDONED, FAILED, SUCCEEDED, TIMED_OUT, Done, Goal, GoalEngine, Intent, Monitor,
                             Push)
from autonomy.geometry import Pose
from autonomy.missions import Mission
from autonomy.robot import RobotProfile
from autonomy.world import Sensors, Snapshot, WorldModel


def snapshot(t, x=0.0):
    sensors = Sensors(t, 'AUTONOMOUS', 0.0, 0.0, 0.0, x, 0.0, [], [], None, None, 0.0)
    pose = Pose(x, 0.0, 0.0)
    return Snapshot(t, pose, pose, 0.5, 5.0, sensors, [], WorldModel())


class Scripted(Mission):
    """Hands out the goals it's given, in turn, and records how each ended."""

    def __init__(self, goals):
        super().__init__('test')
        self.queue = list(goals)
        self.results = []
        self.conditions = []

    def next_goal(self, ctx):
        super().next_goal(ctx)
        return self.queue.pop(0) if self.queue else None

    def goal_finished(self, goal, result, ctx):
        self.results.append((goal.name, result.status, result.reason))

    def on_condition(self, condition, reason, ctx):
        self.conditions.append(condition)
        return 'end' if condition == 'abort' else None


class Drive(Goal):
    """Drives until x reaches `to`."""

    def __init__(self, name, to, **kw):
        super().__init__(name, **kw)
        self.to = to
        self.steps = 0

    def on_start(self, ctx):
        self.steps = 0

    def succeeded(self, ctx):
        return 'reached' if ctx.pose.x >= self.to else None

    def step(self, ctx):
        self.steps += 1
        return Intent(0.5, 0.0, None, self.name)


class Parent(Goal):
    def __init__(self, name, children, **kw):
        super().__init__(name, **kw)
        self.children = children
        self.heard = []

    def on_start(self, ctx):
        self.todo = list(self.children)

    def step(self, ctx):
        if self.todo:
            return Push(self.todo.pop(0))
        return Done(SUCCEEDED, 'all children done')

    def child_finished(self, child, result, ctx):
        self.heard.append((child.name, result.status))
        return super().child_finished(child, result, ctx)


class Handler(Parent):
    def handles(self, condition):
        return condition == 'lost'

    def on_condition(self, condition, reason, ctx):
        return Done(FAILED, 'gave up: ' + reason)


def run(engine, xs, t0=0.0, dt=0.1):
    outs = []
    for i, x in enumerate(xs):
        outs.append(engine.tick(snapshot(t0 + i * dt, x), t0 + i * dt))
    return outs


def profile():
    return RobotProfile(name='test')


def test_children_in_turn_then_parent_succeeds():
    a, b = Drive('a', 1.0), Drive('b', 2.0)
    parent = Parent('p', [a, b])
    mission = Scripted([parent])
    engine = GoalEngine(mission, profile())
    outs = run(engine, [0.0, 0.5, 1.0, 1.5, 2.0, 2.0])
    assert parent.heard == [('a', SUCCEEDED), ('b', SUCCEEDED)]
    assert mission.results == [('p', SUCCEEDED, 'all children done')]
    assert outs[-1].finished and engine.result.status == SUCCEEDED
    assert outs[0].intent.reason == 'a'


def test_success_is_checked_down_the_stack():
    """The parent's objective is met while a child is still working: both go, at once."""
    class Reach(Parent):
        def succeeded(self, ctx):
            return 'there' if ctx.pose.x >= 1.0 else None

    child = Drive('child', 5.0)
    parent = Reach('p', [child])
    mission = Scripted([parent])
    engine = GoalEngine(mission, profile())
    run(engine, [0.0, 0.5, 1.0])
    pops = [(e['goal'], e['status']) for e in engine.events if e['event'] == 'pop']
    assert pops == [('child', ABANDONED), ('p', SUCCEEDED)]
    assert mission.results[0][:2] == ('p', SUCCEEDED)


def test_budget_times_out_and_takes_children():
    child = Drive('child', 99.0)
    parent = Parent('p', [child], budget_s=0.5)
    mission = Scripted([parent])
    engine = GoalEngine(mission, profile())
    run(engine, [0.0] * 8)
    assert mission.results == [('p', TIMED_OUT, 'budget of 0 s used up')] or mission.results[0][1] == TIMED_OUT


def test_child_failure_fails_parent_by_default():
    class Fails(Goal):
        def step(self, ctx):
            return Done(FAILED, 'nope')
    parent = Parent('p', [Fails('f')])
    mission = Scripted([parent])
    engine = GoalEngine(mission, profile())
    run(engine, [0.0])
    assert mission.results == [('p', FAILED, 'f: nope')]


def test_interrupt_failure_does_not_fail_parent_and_resume_is_called():
    resumed = []

    class Resumes(Drive):
        def on_resume(self, ctx):
            resumed.append(ctx.now)

    class Escape(Goal):
        name = 'escape'

        def step(self, ctx):
            return Done(FAILED, 'could not')

    class Once(Monitor):
        done = False

        def check(self, ctx):
            if not self.done and ctx.now >= 0.2:
                self.done = True
                ctx.engine.push_interrupt(Escape(), 'test')

    goal = Resumes('drive', 1.0)
    mission = Scripted([goal])
    engine = GoalEngine(mission, profile(), [Once()])
    outs = run(engine, [0.0, 0.0, 0.0, 0.0, 1.0, 1.0])
    assert resumed and abs(resumed[0] - 0.2) < 1e-9
    assert mission.results == [('drive', SUCCEEDED, 'reached')]
    assert outs[3].intent.reason == 'drive'


def test_signal_unwinds_to_handler():
    child = Drive('child', 99.0)
    handler = Handler('h', [Parent('mid', [child])])
    mission = Scripted([handler])
    engine = GoalEngine(mission, profile())
    run(engine, [0.0, 0.0])
    engine.signal('lost', 'cone gone')
    names = [g.name for g in engine.stack]
    assert names == []
    assert mission.results == [('h', FAILED, 'gave up: cone gone')]
    pops = [(e['goal'], e['status']) for e in engine.events if e['event'] == 'pop']
    assert pops[:2] == [('child', ABANDONED), ('mid', ABANDONED)]


def test_unhandled_signal_goes_to_mission():
    mission = Scripted([Drive('a', 99.0), Drive('b', 99.0)])
    engine = GoalEngine(mission, profile())
    run(engine, [0.0])
    engine.signal('abort', 'stop now')
    assert mission.conditions == ['abort']
    assert engine.finished and engine.result.status == ABANDONED
    assert engine.tick(snapshot(1.0), 1.0).intent.speed == 0.0


def test_retried_goal_starts_fresh():
    goal = Drive('again', 1.0)
    mission = Scripted([goal, goal])
    engine = GoalEngine(mission, profile())
    run(engine, [0.0, 0.0, 0.0])
    assert goal.steps == 3
    run(engine, [1.0], t0=0.3)         # succeeds; the retry is pushed, started afresh, and steps once
    assert goal.steps == 1
    assert [e['event'] for e in engine.events] == ['pop', 'push']


def test_determinism():
    def once():
        mission = Scripted([Parent('p', [Drive('a', 1.0), Drive('b', 2.0)])])
        engine = GoalEngine(mission, profile())
        return [(o.intent.to_dict(), o.events) for o in run(engine, [0.0, 0.5, 1.0, 1.5, 2.0])]
    assert once() == once()


# -- far avoid's memory: kept until driven past ---------------------------------------------

def _far_avoid_ctx(x=0.0, y=0.0, heading=0.0, t=0.0, depth=()):
    from types import SimpleNamespace
    from autonomy.geometry import Pose
    from autonomy.robot import RobotProfile
    profile = RobotProfile(length=0.55, width=0.28, front_offset=0.34, turn_radius=0.65,
                           camera_ahead=0.3, slow_range=1.6)
    local = Pose(x, y, heading)
    snapshot = SimpleNamespace(local=local, t=t, ranges=lambda kind: list(depth) if kind == 'depth' else [])
    return SimpleNamespace(snapshot=snapshot, profile=profile, pose=local)


def test_far_avoid_remembers_until_driven_past():
    from autonomy.subsumption import FarAvoid
    from autonomy.world import RangeReading
    layer = FarAvoid()
    # A post seen 1 m ahead and 30 degrees right of the camera, then out of view.
    post = RangeReading('d', 30.0, 1.0, 4.0, 10.0, 'depth')
    layer.remember(_far_avoid_ctx(depth=[post]), [post], [post])
    assert len(layer.memory) == 1
    (px, py, _), = layer.memory.values()
    # Ten seconds on, beside the nose (well past the old 4 s): still remembered, and blocking a right turn.
    ctx = _far_avoid_ctx(y=py - 0.2, t=10.0)
    layer.remember(ctx, [], [])
    assert len(layer.memory) == 1 and layer.side_blocked(ctx, 1) and not layer.side_blocked(ctx, -1)
    # Driven past it (behind the rear bumper and then some): gone.
    ctx = _far_avoid_ctx(y=py + 0.9, t=12.0)
    layer.remember(ctx, [], [])
    assert layer.memory == {}


@pytest.mark.parametrize('bearing, rng, avoids', [
    (-24.0, 1.5, False),        # a box in the basement, 2026-12-26: 0.6 m to the left, and it swerved 25 degrees
    (-24.0, 0.8, True),         # the same angle nearer: 0.3 m to the side
    (0.0, 1.5, True), (-12.0, 1.5, True)])
def test_far_avoid_leaves_alone_what_it_will_pass_clear_of(bearing, rng, avoids):
    from autonomy.engine import Intent
    from autonomy.subsumption import FarAvoid
    from autonomy.world import RangeReading
    ctx = _far_avoid_ctx(depth=[RangeReading('d', bearing, rng, 4.0, 4.8, 'depth')])
    intent = FarAvoid().propose(ctx, Intent(0.35, 0.0, None, 'ahead'), [])
    assert (intent is not None) == avoids


def test_far_avoid_does_not_dodge_into_what_is_beside_it():
    from autonomy.engine import Intent
    from autonomy.subsumption import FarAvoid
    from autonomy.world import RangeReading
    ahead = [RangeReading('l', -9.6, 1.4, 4.0, 4.8, 'depth'), RangeReading('r', 9.6, None, 4.0, 4.8, 'depth')]
    ctx, layer = _far_avoid_ctx(depth=ahead), FarAvoid()
    assert 'going right' in layer.propose(ctx, Intent(0.9, 0.0, None, 'ahead'), []).reason       # more room there
    layer = FarAvoid()
    layer.memory = {(0, 0): [0.5, 0.6, 0.0]}             # a tree beside the nose on the right, out of view
    assert 'going left' in layer.propose(ctx, Intent(0.9, 0.0, None, 'ahead'), []).reason


def test_far_avoid_wants_to_see_it_twice():
    from autonomy.engine import Intent
    from autonomy.subsumption import FarAvoid
    from autonomy.world import RangeReading

    def see(layer, *ranges):
        depth = [RangeReading('d{}'.format(i), b, r, 4.0, 4.8, 'depth') for i, (b, r) in enumerate(ranges)]
        return layer.propose(_far_avoid_ctx(depth=depth), Intent(0.9, 0.0, None, 'ahead'), [])

    layer = FarAvoid()
    assert see(layer, (9.6, None), (14.4, None)) is None
    assert see(layer, (9.6, None), (14.4, 1.35)) is None        # there for one frame (Crawler, 2026-12-28)
    assert layer.memory == {}                                   # nor is it remembered
    assert see(layer, (9.6, None), (14.4, None)) is None
    assert see(layer, (9.6, 1.35), (14.4, None)) is None
    assert see(layer, (9.6, None), (14.4, 1.30)) is not None    # there again, one sector over


def test_far_avoid_forgets_what_it_now_sees_past():
    from autonomy.subsumption import FarAvoid
    from autonomy.world import RangeReading
    layer = FarAvoid()
    near = RangeReading('d', 0.0, 1.2, 4.0, 10.0, 'depth')
    layer.remember(_far_avoid_ctx(depth=[near]), [near], [near])
    assert len(layer.memory) == 1
    # No reading there isn't clear space (stereo sees nothing on a plain fence): kept.
    blank = RangeReading('d', 0.0, None, 4.0, 10.0, 'depth')
    layer.remember(_far_avoid_ctx(t=1.0, depth=[blank]), [], [blank])
    assert len(layer.memory) == 1
    # A reading well beyond it, through where it was: it wasn't there (or has gone).
    far = RangeReading('d', 0.0, 3.5, 4.0, 10.0, 'depth')
    layer.remember(_far_avoid_ctx(t=2.0, depth=[far]), [], [far])
    assert layer.memory == {}


def test_far_avoid_ignores_the_object_being_approached():
    from autonomy.engine import Exclusion
    from autonomy.geometry import Pose
    from autonomy.subsumption import FarAvoid
    layer = FarAvoid()
    ctx = _far_avoid_ctx()
    layer.memory = {(0, 0): [0.45, 0.4, 0.0]}            # beside the nose, on the right
    assert layer.side_blocked(ctx, 1)
    cone = Exclusion.object(Pose(0.0, 0.0, 0.0), 0.45, 0.4, radius=0.2)
    assert not layer.side_blocked(ctx, 1, [cone])
