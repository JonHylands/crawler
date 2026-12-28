"""The simulated drivetrain's slop: the tyres move a little without turning the motor, which is
what the encoder counts."""
import math
import random

import pytest

from crawler import sim as simulation
from crawler.motion import AckermannModel

from test_missions import run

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
    drive(p, 1625, 3.0)
    assert p.slack == 0.0                                   # pushing
    y, motor = p.y, p.wheel_distance
    drive(p, 1375, 3.0)
    assert p.slack == SLOP                                  # pulling back
    assert (p.y - y) - (p.wheel_distance - motor) == pytest.approx(SLOP)


def test_one_way_with_the_slack_taken_up_the_encoder_is_right():
    p = physics()
    drive(p, 1625, 2.0)
    y, motor = p.y, p.wheel_distance
    drive(p, 1625, 3.0)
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
    for throttle_us in (1625, 1500, 1375):
        drive(p, throttle_us, 2.0)
        assert p.y == pytest.approx(p.wheel_distance)


def test_in_a_tight_turn_the_odometer_goes_by_the_rear_axle():
    """The locked wheels scrub at full lock, and the motor turns about a quarter more than the robot goes."""
    sim = simulation.SimCrawler('open', 1)
    p, platform = sim.physics, sim.platform
    sim.rc_throttle.pulse_us, sim.rc_steering.pulse_us = 1625, 2000
    sim.advance(3.0)
    platform.read()
    before, motor, heading, away = platform.odometer, p.wheel_distance, p.heading, 0.0
    for _ in range(400):
        x, y = p.x, p.y
        sim.advance(0.02)
        platform.read()
        away += math.hypot(p.x - x, p.y - y)
    assert p.heading != heading and away > 1.0
    assert (p.wheel_distance - motor) / away == pytest.approx(1.25, abs=0.05)
    assert (platform.odometer - before) / away == pytest.approx(1.0, abs=0.04)


def test_it_drives_straight_with_the_trim():
    config = simulation.CONFIG
    assert 1500 + 5 * config.steering_trim == simulation.SimCrawler.STEERS_STRAIGHT
    sim = simulation.SimCrawler('open', 1)
    sim.rc_throttle.pulse_us, sim.rc_steering.pulse_us = 1625, simulation.SimCrawler.STEERS_STRAIGHT
    heading = sim.physics.heading
    sim.advance(8.0)
    assert sim.physics.wheel_distance > 1.0 and sim.physics.heading == pytest.approx(heading, abs=0.1)


@pytest.mark.parametrize('pull', [-10, 10])
def test_it_learns_what_going_straight_takes(monkeypatch, pull):
    """The trim 10 units out: in proportion only, it ends over 8 degrees to one side."""
    monkeypatch.setattr(simulation.SimCrawler, 'STEERS_STRAIGHT', simulation.SimCrawler.STEERS_STRAIGHT + 5 * pull)
    headings = []
    sim, controller = run('Drive 5 m', 'open', 'Tests', seconds=60,
                          on_tick=lambda s, c: headings.append((s.physics.y, s.physics.heading)))
    assert controller.finished_result.ok and abs(sim.physics.x) < 0.27      # 0.22 at most; 0.38 to 0.40 without
    late = [(h + 180) % 360 - 180 for y, h in headings if y > 4.0]
    assert late and max(map(abs, late)) < 3.2           # 2.6 at most; over 8 without


def test_it_remembers_what_going_straight_takes(monkeypatch):
    """A drive to a cone is too short to learn it: the second one starts with what the first one found."""
    monkeypatch.setattr(simulation.SimCrawler, 'STEERS_STRAIGHT', simulation.SimCrawler.STEERS_STRAIGHT + 5 * 10)
    sim, controller = run('Drive 5 m', 'open', 'Tests', seconds=60)
    learned = sim.platform.motion.straight
    assert learned == pytest.approx(-10, abs=3)                 # it pulls 10 units right
    sim.platform.stop()
    assert sim.platform.motion.straight == learned and sim.platform.motion.steering == 0.0

    first = AckermannModel.__init__
    monkeypatch.setattr(AckermannModel, '__init__', lambda self, c: (first(self, c), setattr(self, 'straight', learned))[0])
    again, controller = run('Drive 5 m', 'open', 'Tests', seconds=60)
    assert controller.finished_result.ok and abs(again.physics.x) < abs(sim.physics.x) / 2
