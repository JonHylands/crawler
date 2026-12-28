"""Crawler's motion model: an Intent (heading and speed) to steering and throttle.

Ackermann steering: steer toward the wanted heading in proportion to the error, plus an integral on it for
what it takes to go straight (the trim being off, a side slope), or it would settle a few degrees to one side.
Reversing, the wheels turn the other way to swing the nose toward it. Speed: feed-forward from the
measured throttle curve (which skips over the ESC's deadband), an integral on the encoder speed's
error (the ESC holds its speed on hills, so that's small), and a slew limit so the drivetrain isn't shocked.
"""

from autonomy.geometry import heading_difference, clamp


def interpolate(points, x):
    """y at x along ((x, y), ...) in rising x, held at its ends."""
    if x <= points[0][0]:
        return points[0][1]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return points[-1][1]


class AckermannModel:

    def __init__(self, config):
        self.c = config
        self.throttle_at = tuple((speed, percent) for percent, speed in config.throttle_curve)
        self.integral = 0.0
        self.expected = 0.0     # m/s: what the speed should have got to by now
        self.throttle = 0.0
        self.steering = 0.0
        self.straight = 0.0     # steering units found to be needed to go straight, besides the trim (+ right)
        self.stretch = None     # (heading at its start, m driven since)

    SLOWING = 0.1           # m/s: the most overspeed the integral takes notice of
    LAG = 0.4               # s: how far the speed trails what's asked for, from the ESC and the slew limit (GUESS)

    def reset(self):
        self.integral = 0.0
        self.expected = 0.0
        self.throttle = 0.0
        self.steering = 0.0
        self.stretch = None         # `straight` is kept, for the next mission: a drive to a cone is too short to learn it

    def steering_for(self, intent, heading):
        c = self.c
        if intent.steer is not None:
            units = intent.steer * 100.0
        elif intent.heading is not None:
            error = heading_difference(intent.heading, heading)
            units = c.heading_gain * error
            if intent.speed < 0:
                units = -units
        else:
            units = 0.0
        return clamp(units, -c.max_steering, c.max_steering)

    NEARLY = 8.0            # degrees: only this close to the heading does the error say what going straight takes
    STRETCH = 0.1           # m driven between looks at whether it's still turning
    SETTLED = 0.5           # degrees in a stretch: turning less than this, it isn't on its way to the heading any more

    def learn_straight(self, intent, heading, measured_speed, dt):
        """Integrate the heading error, by the metre driven: turning goes by distance, not time.
        Not while it's still turning: it wound up in the turns, and missed cones on the sim's hilly course."""
        c = self.c
        if intent.heading is None or intent.steer is not None or intent.speed <= 0 or measured_speed <= 0.02:
            self.stretch = None
            return
        if self.stretch is None:
            self.stretch = (heading, 0.0)
            return
        start, driven = self.stretch
        driven += measured_speed * min(dt, 0.2)
        self.stretch = (start, driven)
        if driven < self.STRETCH:
            return
        self.stretch = (heading, 0.0)
        error = heading_difference(intent.heading, heading)
        if abs(heading_difference(heading, start)) <= self.SETTLED and abs(error) <= self.NEARLY:
            self.straight = clamp(self.straight + c.heading_integral * error * driven, -c.max_straight, c.max_straight)

    def throttle_for(self, intent, measured_speed, dt):
        c = self.c
        want = intent.speed
        if abs(want) < 1e-3:
            self.integral = 0.0
            self.expected = measured_speed
            target = 0.0
        else:
            if (want > 0) != (measured_speed > 0.05) and abs(measured_speed) > 0.05:
                self.integral = 0.0          # changing direction: start the integral again
            # Never throttle the other way to slow down: across the deadband that's a lurch backwards.
            # The least is none, and the motor's drag brake slows it.
            way = 1.0 if want > 0 else -1.0
            # Judged against a speed that catches up as the motor does. Against `want` itself it would wind up
            # while the robot gets going, and overshoot: the throttle curve is steep there.
            self.expected += (want - self.expected) * min(1.0, dt / self.LAG)
            error = self.expected - measured_speed
            if way * error < -self.SLOWING:                # much too fast: it's slowing already, so don't
                error = -way * self.SLOWING                # wind the integral down as if it weren't
            self.integral += c.speed_gain * error * dt
            start = way * interpolate(self.throttle_at, abs(want))
            self.integral = clamp(self.integral, -c.max_throttle / 2, c.max_throttle / 2)
            if way * (start + self.integral) < 0:
                self.integral = -start
            target = clamp(start + self.integral, -c.max_throttle, c.max_throttle)
        step = c.throttle_slew * dt if dt > 0 else c.throttle_slew * 0.05
        self.throttle += clamp(target - self.throttle, -step, step)
        if target == 0.0 and abs(self.throttle) < c.throttle_curve[0][0]:
            self.throttle = 0.0
        return self.throttle

    def command(self, intent, heading, measured_speed, dt):
        """(throttle, steering), -100..100 each, in the robot's own signs."""
        steering = self.steering_for(intent, heading)
        self.steering = steering                       # without `straight`, which is there to turn nothing
        self.learn_straight(intent, heading, measured_speed, dt)
        throttle = self.throttle_for(intent, measured_speed, dt)
        steering = clamp(steering + self.straight, -self.c.max_steering, self.c.max_steering)
        return throttle, self.c.steering_sign * steering + self.c.steering_trim

    def steer_fraction(self):
        """What the robot is steering now, -1..1 (+ right), for the estimator."""
        return self.steering / 100.0
