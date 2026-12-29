"""Monitors: watch every tick, outside the goals, and push temporary goals or signal.

Rules: no duplicates (stuck again while getting unstuck escalates it); respect what the
current goal expects (stopped against a cone during a touch isn't stuck); keep time scales
apart (reflexes react within a tick, monitors to situations over seconds).
"""

from .battery import Below
from .engine import Monitor
from .goals import GetUnstuck
from .progress import Progress


class StuckMonitor(Monitor):
    """Commanded to move but not moving: push GetUnstuck. Either the encoder shows no progress for
    stall_seconds, or it does and everything else says otherwise (progress.py): wheels spinning."""

    name = 'stuck'
    MIN_COMMAND = 0.08        # m/s commanded counts as "trying to move"
    MIN_PROGRESS = 0.05       # m in the window counts as moving

    def __init__(self):
        self.progress = Progress()
        self.reset()

    RECENT_S = 20.0           # stuck again this soon after an escape, near the same place...
    RECENT_M = 2.5            # ...starts at the next level

    def reset(self):
        self.window_start = None
        self.window_odometer = None
        self.commanded = 0.0
        self.count = 0
        self.last_escape = None   # (t, x, y, level)
        self.slip = None          # (dx, dy) the local pose moved while the wheels spun, for the brain to undo
        self.progress.reset()

    def note_command(self, speed):
        self.commanded = speed

    def check(self, ctx):
        engine = ctx.engine
        odo = ctx.snapshot.sensors.odometer
        trying = abs(self.commanded) >= self.MIN_COMMAND and ctx.snapshot.mode == 'AUTONOMOUS'
        if not trying or engine.expects('stopped'):
            self.window_start, self.window_odometer = ctx.now, odo
            self.progress.reset()
            return
        if self.progress.update(ctx.now, ctx.snapshot, 1 if self.commanded > 0 else -1, ctx.profile.turn_radius):
            odo_then, x, y = self.progress.start
            local = ctx.snapshot.local
            self.slip = (local.x - x, local.y - y)
            reason = 'wheels turned {:.1f} m but it isn\'t moving, by {}'.format(
                abs(odo - odo_then), ' and '.join(sorted(self.progress.votes)))
            self.progress.reset()
            self.stuck(ctx, reason)
            return
        if self.window_start is None:
            self.window_start, self.window_odometer = ctx.now, odo
            return
        if abs(odo - self.window_odometer) >= self.MIN_PROGRESS:
            self.window_start, self.window_odometer = ctx.now, odo
            return
        if ctx.now - self.window_start < ctx.profile.stall_seconds:
            return
        self.stuck(ctx, 'no encoder progress for {:.1f} s at {:.2f} m/s'.format(ctx.profile.stall_seconds, self.commanded))

    def take_slip(self):
        slip, self.slip = self.slip, None
        return slip

    def stuck(self, ctx, reason):
        engine = ctx.engine
        self.window_start, self.window_odometer = ctx.now, ctx.snapshot.sensors.odometer
        self.count += 1
        current = engine.find(GetUnstuck)
        if current is not None:
            if current.escalate(ctx):
                self.last_escape = (ctx.now, ctx.snapshot.local.x, ctx.snapshot.local.y, current.level)
                engine._event('escalate', current, reason, level=current.level)
            else:
                engine.signal('stuck', 'still stuck after every escape: ' + reason)
            return
        level = 1
        pose = ctx.snapshot.local
        if self.last_escape is not None:
            t, x, y, last_level = self.last_escape
            if ctx.now - t < self.RECENT_S and pose.distance_to(x, y) < self.RECENT_M:
                level = last_level + 1
        if level > GetUnstuck.LEVELS:
            self.last_escape = None
            engine.signal('stuck', 'still stuck after every escape: ' + reason)
            return
        self.last_escape = (ctx.now, pose.x, pose.y, level)
        engine.push_interrupt(GetUnstuck(level), reason + ' (level {})'.format(level))


class MissionClockMonitor(Monitor):
    """The mission's time limit and its must-end-safely reserve."""

    name = 'clock'

    def __init__(self):
        self.reserve_signalled = False

    def reset(self):
        self.reserve_signalled = False

    def check(self, ctx):
        mission = ctx.mission
        left = mission.time_left(ctx)
        if left is None:
            return
        if left <= 0:
            ctx.engine.signal('time_up', 'mission time used up')
            return
        if not self.reserve_signalled and mission.reserve_needed(ctx) >= left:
            self.reserve_signalled = True
            ctx.engine.signal('reserve', '{:.0f} s left: keeping it for the finish'.format(left))


class BatteryMonitor(Monitor):
    """Tells the mission, once, that the battery is low, so it can finish up. (Warning a person, and
    shutting down, happen without a mission too: battery.py.)"""

    name = 'battery'
    HOLD_S = 10.0             # low for this long: not a dip, or one bad reading

    def __init__(self, low_volts):
        self.low = Below(low_volts, self.HOLD_S)
        self.signalled = False

    def reset(self):
        self.low.since = None
        self.signalled = False

    def check(self, ctx):
        v = ctx.snapshot.sensors.voltage
        if self.low.update(ctx.now, v) and not self.signalled:
            self.signalled = True
            ctx.engine.signal('battery_low', 'battery {:.1f} V'.format(v))


def default_monitors(battery_low=None):
    monitors = [StuckMonitor(), MissionClockMonitor()]
    if battery_low:
        monitors.append(BatteryMonitor(battery_low))
    return monitors
