"""The simulated drivetrain's slop: the tyres move a little without turning the motor, which is
what the encoder counts."""
import random

import pytest

from crawler import sim as simulation

SLOP = simulation.CrawlerPhysics.SLOP


def physics(**world):
    p = simulation.CrawlerPhysics(simulation.Course(simulation.load_world(world)), (0.0, 0.0, 0.0), random.Random(1))
    p.rng.random = lambda: 0.0          # no wheel slip
    return p


def drive(p, throttle_us, seconds):
    for _ in range(int(round(seconds / 0.01))):
        p.step(0.01, throttle_us, 1500)


def test_changing_direction_the_motor_takes_up_the_slack_first():
    p = physics()
    drive(p, 1560, 3.0)
    assert p.slack == 0.0                                   # pushing
    y, motor = p.y, p.wheel_distance
    drive(p, 1440, 3.0)
    assert p.slack == SLOP                                  # pulling back
    assert (p.y - y) - (p.wheel_distance - motor) == pytest.approx(SLOP)


def test_one_way_with_the_slack_taken_up_the_encoder_is_right():
    p = physics()
    drive(p, 1560, 2.0)
    y, motor = p.y, p.wheel_distance
    drive(p, 1560, 3.0)
    assert p.y - y > 0.5
    assert p.y - y == pytest.approx(p.wheel_distance - motor)


def test_with_the_motor_stopped_it_rolls_no_further_than_the_slack():
    p = physics()
    p.slack, p.speed = 0.0, 0.5
    drive(p, 1500, 2.0)
    assert 0.0 < p.y <= SLOP + 1e-9
    assert p.speed == 0.0 and p.wheel_distance == 0.0


def test_on_a_slope_it_settles_back_through_the_slack():
    p = physics()
    p.slack, p.pitch = 0.0, 10.0
    p.course.slope = lambda x, y, heading: (10.0, 0.0)
    drive(p, 1500, 2.0)
    assert p.slack == 0.0 and p.y == 0.0                    # nose up: it already leans on the motor
    p.slack = SLOP
    drive(p, 1500, 2.0)
    assert p.slack == 0.0 and p.y < 0.0 and p.wheel_distance == 0.0


def test_no_slop_no_difference():
    p = physics()
    p.SLOP = p.slack = 0.0
    for throttle_us in (1560, 1500, 1440):
        drive(p, throttle_us, 2.0)
        assert p.y == pytest.approx(p.wheel_distance)
