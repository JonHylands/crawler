"""Watching the battery that runs the robot's computer, whether or not a mission is running.

A robot left switched on, on the bench, runs its pack flat with nobody watching: Crawler's went down
to 4.6 V that way (2026-12-28), which can ruin a LiPo. So the controller asks this every tick, and
warns at the profile's battery_low, then shuts the computer down at its battery_critical. (What a
running mission does about a low battery is its own affair: monitors.BatteryMonitor.)

A level only counts once it has lasted: one low reading, or a dip as something starts, isn't a flat
battery. No reading (None or 0) says nothing either way. A shutdown doesn't cut the power: only the
robot's switch stops the last of the drain.
"""

LOW, CRITICAL = 'low', 'critical'


class Below:
    """Whether the volts have stayed under a limit for hold_s."""

    def __init__(self, limit, hold_s):
        self.limit = limit
        self.hold_s = hold_s
        self.since = None

    def update(self, now, volts):
        if not self.limit or not volts or volts >= self.limit:
            self.since = None
            return False
        if self.since is None:
            self.since = now
        return now - self.since >= self.hold_s


class BatteryWatch:

    LOW_HOLD_S = 10.0
    CRITICAL_HOLD_S = 30.0
    REMIND_S = 600.0              # still low: say so again this often
    RECOVERED = 0.3               # V over the low limit: charged or changed, so the next low is news again

    def __init__(self, low=None, critical=None):
        self.low = Below(low, self.LOW_HOLD_S)
        self.critical = Below(critical, self.CRITICAL_HOLD_S)
        self.warned_at = None
        self.finished = False

    def update(self, now, volts):
        """LOW when it's time to warn (again), CRITICAL once when it's time to shut down, else None."""
        if self.finished:
            return None
        if self.critical.update(now, volts):
            self.finished = True
            return CRITICAL
        low = self.low.update(now, volts)
        if low and (self.warned_at is None or now - self.warned_at >= self.REMIND_S):
            self.warned_at = now
            return LOW
        if volts and self.low.limit and volts >= self.low.limit + self.RECOVERED:
            self.warned_at = None
        return None


class IdleWatch:
    """Says when the robot has been left on with nothing happening, long before its battery is low."""

    MOVED_M = 0.05                # the wheels have turned this far: somebody is driving it

    def __init__(self, remind_s=None):
        self.remind_s = remind_s
        self.since = None         # when it last did something, or last said so
        self.active_at = None
        self.odometer = None

    def update(self, now, busy, odometer):
        """The seconds it has been idle, when it's time to say so (again), else None."""
        moved = self.odometer is None or abs(odometer - self.odometer) >= self.MOVED_M
        if busy or moved:
            self.odometer = odometer
            self.since = self.active_at = now
            return None
        if not self.remind_s or now - self.since < self.remind_s:
            return None
        self.since = now
        return now - self.active_at
