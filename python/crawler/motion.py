"""Crawler's motion model: an Intent (heading and speed) to steering and throttle.

Ackermann steering: steer toward the wanted heading in proportion to the error. Reversing,
the wheels turn the other way to swing the nose toward it. Speed: feed-forward from the
throttle-to-speed slope, an integral on the encoder speed's error (hills, grass), the ESC's
deadband skipped over, and a slew limit so the drivetrain isn't shocked.
"""

from autonomy.geometry import heading_difference, clamp


class AckermannModel:

    def __init__(self, config):
        self.c = config
        self.integral = 0.0
        self.throttle = 0.0
        self.steering = 0.0

    SLOWING = 0.1           # m/s: the most overspeed the integral takes notice of

    def reset(self):
        self.integral = 0.0
        self.throttle = 0.0
        self.steering = 0.0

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

    def throttle_for(self, intent, measured_speed, dt):
        c = self.c
        want = intent.speed
        if abs(want) < 1e-3:
            self.integral = 0.0
            target = 0.0
        else:
            if (want > 0) != (measured_speed > 0.05) and abs(measured_speed) > 0.05:
                self.integral = 0.0          # changing direction: start the integral again
            # Never throttle the other way to slow down: across the deadband that's a lurch backwards.
            # The least is none, and the motor's drag brake slows it.
            way = 1.0 if want > 0 else -1.0
            error = want - measured_speed
            if way * error < -self.SLOWING:                # much too fast: it's slowing already, so don't
                error = -way * self.SLOWING                # wind the integral down as if it weren't
            self.integral += c.speed_gain * error * dt
            start = way * c.throttle_deadband + 100.0 * want / c.full_throttle_speed
            self.integral = clamp(self.integral, -c.max_throttle / 2, c.max_throttle / 2)
            if way * (start + self.integral) < 0:
                self.integral = -start
            target = clamp(start + self.integral, -c.max_throttle, c.max_throttle)
        step = c.throttle_slew * dt if dt > 0 else c.throttle_slew * 0.05
        self.throttle += clamp(target - self.throttle, -step, step)
        if target == 0.0 and abs(self.throttle) < c.throttle_deadband:
            self.throttle = 0.0
        return self.throttle

    def command(self, intent, heading, measured_speed, dt):
        """(throttle, steering), -100..100 each, in the robot's own signs."""
        steering = self.steering_for(intent, heading)
        self.steering = steering
        throttle = self.throttle_for(intent, measured_speed, dt)
        return throttle, self.c.steering_sign * steering + self.c.steering_trim

    def steer_fraction(self):
        """What the robot is steering now, -1..1 (+ right), for the estimator."""
        return self.steering / 100.0
