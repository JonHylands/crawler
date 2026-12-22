"""Is the robot really moving, or are its wheels just turning?

An encoder can't tell: a strong motor spins its tyres against a rock, a wall or in loose ground
and the encoder counts on. (The idea, and the voting, are Roz's StuckDetector's.) `Progress`
compares what the odometer claims over the last few seconds with everything else that would show
it, and each votes 'moving', 'stuck' or nothing:

- range: something straight ahead (behind, reversing) should come closer by the distance driven;
- turn: with the steering over, the heading should change;
- gps: its speed should be about the wheels'. It lags, so it counts only after a while.

Stuck needs a stuck vote and no moving vote, for CONFIRM_S. With nothing to go by (no GPS,
nothing in range, going straight) it can't tell, and says nothing.
"""

import math
from collections import deque

from .geometry import heading_difference


def median(values):
    values = sorted(values)
    return values[len(values) // 2]


class Progress:
    WINDOW_S = 3.0
    CONFIRM_S = 1.0
    EDGE_S = 0.3              # each end of the window: a range is the median over this
    TICK_EDGE = 0.01          # s: off the tick's edge, so a replay's rounded times decide the same
    STUCK = 0.25              # real progress over claimed, below this: stuck
    MOVING = 0.5              # above this: moving
    MIN_TRAVEL = 0.10         # m claimed over the window before a range can be compared...
    TRAVEL_PER_RANGE = 0.3    # ...and this much of the range itself: far ranges are noisier
    MAX_RANGE = 2.5
    AHEAD = 12.0              # degrees off straight ahead that still counts
    MAX_TURN = 10.0           # degrees turned in the window: beyond this, ranges don't compare
    MIN_TURN = 25.0           # degrees it should have turned, to judge by the heading
    GPS_AFTER_S = 5.0         # driving this long before the GPS's speed has caught up
    GPS_SPAN_S = 1.5
    GPS_MIN_SPEED = 0.3       # m/s claimed: below this the GPS's speed is mostly noise

    def __init__(self):
        self.reset()

    def reset(self):
        self.history = deque()
        self.fixes = deque()
        self.since = None         # driving this way since
        self.stuck_since = None
        self.start = None         # (odometer, local x, y) at the start of the window first judged stuck
        self.votes = {}

    def update(self, now, snapshot, direction, turn_radius):
        """Call each tick while trying to move `direction` (+1, -1). True: stuck, wheels turning."""
        s = snapshot.sensors
        if self.since is None or direction != self.direction:
            self.reset()
            self.since, self.direction = now, direction
        ranges = {r.name: r.range for r in s.ranges
                  if (abs(r.bearing) if direction > 0 else 180 - abs(r.bearing)) <= self.AHEAD}
        self.history.append((now, s.odometer, s.yaw, s.steering, ranges, snapshot.local.x, snapshot.local.y))
        if s.gps is not None and s.gps.quality > 0 and s.gps.speed is not None:
            self.fixes.append((now, s.gps.speed))
        while now - self.history[0][0] > self.WINDOW_S + self.TICK_EDGE:
            self.history.popleft()
        while self.fixes and now - self.fixes[0][0] > self.GPS_SPAN_S + self.TICK_EDGE:
            self.fixes.popleft()
        self.votes = {}
        if now - self.history[0][0] >= self.WINDOW_S - 0.06:
            for name, progress in (('range', self.by_range()), ('turn', self.by_turn(turn_radius)),
                                   ('gps', self.by_gps(now))):
                if progress is not None and progress < self.STUCK:
                    self.votes[name] = 'stuck'
                elif progress is not None and progress > self.MOVING:
                    self.votes[name] = 'moving'
        found = set(self.votes.values())
        if found != {'stuck'}:
            self.stuck_since = self.start = None
            return False
        if self.stuck_since is None:
            first = self.history[0]
            self.stuck_since, self.start = now, (first[1], first[5], first[6])
        return now - self.stuck_since >= self.CONFIRM_S - self.TICK_EDGE

    def claimed(self):
        return (self.history[-1][1] - self.history[0][1]) * self.direction

    def turned(self):
        yaws = [h[2] for h in self.history]
        if None in yaws:
            return None
        return sum(heading_difference(b, a) for a, b in zip(yaws, yaws[1:]))

    def by_range(self):
        travel, turned = self.claimed(), self.turned()
        if travel < self.MIN_TRAVEL or turned is None or abs(turned) > self.MAX_TURN:
            return None
        t0, t1 = self.history[0][0], self.history[-1][0]
        early = [h[4] for h in self.history if h[0] - t0 <= self.EDGE_S + self.TICK_EDGE]
        late = [h[4] for h in self.history if t1 - h[0] <= self.EDGE_S + self.TICK_EDGE]
        found = []
        for name in self.history[-1][4]:
            a = [r[name] for r in early if r.get(name) is not None]
            b = [r[name] for r in late if r.get(name) is not None]
            if len(a) * 2 < len(early) or len(b) * 2 < len(late):
                continue
            before = median(a)
            if before > self.MAX_RANGE or travel < self.TRAVEL_PER_RANGE * before:
                continue
            progress = (before - median(b)) / travel
            if progress > -self.STUCK:            # further away: it's looking at something else now
                found.append(progress)
        return median(found) if found else None

    def by_turn(self, turn_radius):
        """How far the heading swung, over how far the steering should have swung it. (Swings, not
        the net turn: weaving left and right comes to nothing.)"""
        if not turn_radius or self.turned() is None:
            return None
        turned = expected = 0.0
        turns, expecteds = [0.0], [0.0]
        h = list(self.history)
        for a, b in zip(h, h[1:]):
            turned += heading_difference(b[2], a[2])
            expected += math.degrees((b[1] - a[1]) * b[3] / turn_radius)
            turns.append(turned)
            expecteds.append(expected)
        swing = max(expecteds) - min(expecteds)
        if swing < self.MIN_TURN:
            return None
        return (max(turns) - min(turns)) / swing

    def by_gps(self, now):
        if now - self.since < self.GPS_AFTER_S - self.TICK_EDGE or len(self.fixes) < 2:
            return None
        recent = [h for h in self.history if now - h[0] <= self.GPS_SPAN_S + self.TICK_EDGE]
        speed = abs(recent[-1][1] - recent[0][1]) / max(0.05, recent[-1][0] - recent[0][0])
        if speed < self.GPS_MIN_SPEED:
            return None
        return median([v for _, v in self.fixes]) / speed
