"""Touching a cone with a bumper sensor that can't feel contact: measure the gap a little way off,
then drive it by odometer (goals.Touch)."""
import random
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest

from autonomy.goals import Touch
from autonomy.robot import RobotProfile
from crawler import sim as simulation
from crawler.config import CONFIG, PROFILE, front_gap, front_reading
from test_missions import run

DT = 0.05


def creep(start_gap, profile=PROFILE, scale=1.0, stuck_at=None, vanish_at=None, sensor=None, seconds=20.0, seed=1,
          slides=False):
    """Drive a Touch at a cone start_gap metres off. Returns (its reason or None, the true gap then,
    the phases it went through). scale: the odometer's error. stuck_at: the wheels stop at this gap.
    vanish_at: the cone is gone once it's this close. slides: the robot can push it along (the gap
    returned is then negative: how far it was pushed)."""
    rng = random.Random(seed)
    sensor = sensor or (lambda gap: front_gap(front_reading(gap * 1000) + rng.gauss(0, 1.5)) / 1000)
    goal, gap, odometer, speed, phases, gone = Touch(1), start_gap, 5.0, 0.0, [], False
    now = 0.0
    while now < seconds:
        gone = gone or (vanish_at is not None and gap <= vanish_at)
        seen = None if gone or gap > 0.17 else max(0.0, sensor(max(gap, 0.0)))
        ctx = NS(profile=profile, now=now, pose=NS(heading=0.0),
                 snapshot=NS(objects=[], sensors=NS(odometer=odometer, speed=speed),
                             ranges=lambda kind, seen=seen: [NS(range=seen)]))
        if now == 0.0:
            goal.on_start(ctx)
        reason = goal.succeeded(ctx)
        if not phases or phases[-1] != goal.phase:
            phases.append(goal.phase)
        if reason:
            return reason, gap, phases
        answer = goal.step(ctx)
        if not hasattr(answer, 'speed'):
            return None, gap, phases
        speed += (answer.speed - speed) * 0.4
        spins = gap <= 0.0 and not slides and not profile.motor_stalls
        if (gap <= 0.0 and not slides and profile.motor_stalls) or (stuck_at is not None and gap <= stuck_at):
            speed = 0.0
        gap = gap - speed * DT if gone or slides else 0.0 if spins else max(0.0, gap - speed * DT)
        odometer += speed * DT * scale
        now += DT
    return None, gap, phases


def test_the_sensor_correction_undoes_the_sensor():
    for gap in (10, 20, 35, 50, 80, 100, 150):
        assert front_gap(front_reading(gap)) == pytest.approx(gap)
    assert front_gap(19) == front_gap(22) == 0.0            # too close to tell


@pytest.mark.parametrize('scale', [0.9, 1.0, 1.1])
@pytest.mark.parametrize('seed', range(5))
def test_touches_from_a_measured_gap(seed, scale):
    reason, gap, phases = creep(0.4, scale=scale, seed=seed)
    assert reason and gap <= 0.003
    assert phases == ['creeping', 'closing']


@pytest.mark.parametrize('scale', [0.95, 1.0, 1.05])
@pytest.mark.parametrize('seed', range(5))
def test_a_cone_that_slides_is_pushed_only_a_little(seed, scale):
    reason, gap, phases = creep(0.4, scale=scale, seed=seed, slides=True)
    assert reason == 'contact, by odometer' and phases == ['creeping', 'closing']
    assert -0.025 <= gap <= 0.0


def test_starting_close_it_stops_to_measure():
    reason, gap, phases = creep(0.04)
    assert reason and gap <= 0.003
    assert phases == ['measuring', 'closing']


@pytest.mark.parametrize('start', [0.0, 0.005, 0.01])
def test_starting_too_close_to_measure(start):
    reason, gap, _ = creep(start)
    assert reason and gap <= 0.003


@pytest.mark.parametrize('stalls,short', [(False, 0.035), (False, 0.01), (True, 0.035)])
def test_wheels_held_short_of_the_cone_are_not_a_touch(stalls, short):
    assert creep(0.4, profile=replace(PROFILE, motor_stalls=stalls), stuck_at=short)[0] is None


def test_a_motor_that_stalls_against_the_cone_has_touched_it():
    reason, gap, _ = creep(0.4, profile=replace(PROFILE, motor_stalls=True), scale=0.7)
    assert reason == 'bumper contact, stopped against it' and gap <= 0.003


def test_a_cone_that_goes_away_is_not_a_touch():
    reason, _, phases = creep(0.4, vanish_at=0.04)
    assert reason is None
    assert phases == ['creeping', 'closing', 'creeping']


def test_a_sensor_that_feels_contact_still_works():
    feels = RobotProfile(touch_range=0.02)
    reason, gap, phases = creep(0.4, profile=feels, sensor=lambda gap: gap)
    assert reason == 'bumper contact' and gap <= 0.02 and phases == ['creeping']


def true_gaps(monkeypatch, seed, encoder_error=1.0):
    """The bumper's true gap (m) at each touch the robot claims, over the park course."""
    init = simulation.SimEncoder.__init__

    def off(self, physics, counts_per_metre, sign):
        init(self, physics, counts_per_metre * encoder_error, sign)
    monkeypatch.setattr(simulation.SimEncoder, '__init__', off)
    gaps, claimed = [], set()

    def on_tick(sim, controller):
        if controller.brain is None:
            return
        for o in controller.brain.mission.objectives:
            if o.touched and o.name not in claimed:
                claimed.add(o.name)
                gaps.append(min(sim.physics.gap(c) for c in sim.course.cones if not c['knocked']))
    sim, controller = run('Park course', 'park', 'Courses', seed=seed, on_tick=on_tick)
    return gaps, sim, controller


@pytest.mark.parametrize('seed,encoder_error', [(1, 1.0), (2, 0.95), (3, 1.05)])
def test_every_touch_claimed_in_the_park_is_real(monkeypatch, seed, encoder_error):
    # With the encoder out, it may go after a decoy instead of a cone: it must not claim to touch it.
    gaps, sim, controller = true_gaps(monkeypatch, seed, encoder_error)
    assert controller.finished_result is not None and controller.finished_result.ok
    assert len(gaps) >= len(sim.course.cones) - (encoder_error > 1.0)
    assert max(gaps) <= 0.005, gaps
    assert not any(c['knocked'] for c in sim.course.cones)
    assert max(c['pushed'] for c in sim.course.cones) <= 0.03


def drive_at_cone(yaw=0.0, across=0.0, seconds=12.0, speed_us=1545):
    """Crawler creeping (3 cm/s) straight at one of Jon's cones 0.25 m ahead, its base turned yaw degrees
    and the cone `across` m right of the robot's line. Returns the physics, the cone, and the bumper's
    gap to the body when the first tyre met the base."""
    course = simulation.Course(simulation.load_world({'cones': [[across, 0.25 + simulation.BUMPER_AHEAD + simulation.CONE_RADIUS, 'c']],
                                                      'cone_yaw': yaw}))
    p = simulation.CrawlerPhysics(course, (0.0, 0.0, 0.0), random.Random(1))
    cone, met = course.cones[0], None
    for _ in range(int(seconds / 0.01)):
        p.step(0.01, speed_us, 1500)
        if met is None and any(lift > 0 for lift, _ in p.lifts):
            met = p.bumper_gap(cone)
    return p, cone, met


def test_the_tyres_climb_the_base_before_the_bumper_meets_the_cone():
    # Worked out from Jon's measurements: about 60 mm short square on, 35 corner first (NOTES).
    p, cone, met = drive_at_cone(yaw=0.0)
    assert 0.05 <= met <= 0.07
    assert p.touch_events == [(pytest.approx(p.touch_events[0][0]), 'c', 'touched by the bumper')]
    assert p.pitch == pytest.approx(4.2, abs=0.1) and abs(p.roll) < 0.1     # both front tyres up on it
    _, _, met = drive_at_cone(yaw=45.0)
    assert 0.025 <= met <= 0.045


def test_standing_on_its_base_the_robot_holds_the_cone_down():
    p, cone, _ = drive_at_cone()
    assert p.spinning and cone['pushed'] == 0.0 and not cone['knocked']
    assert 0.0 <= p.bumper_gap(cone) < 0.001          # the next step would be into it


def test_a_cone_off_to_the_side_meets_a_tyre():
    p, cone, _ = drive_at_cone(across=0.11)
    assert [e[2] for e in p.touch_events] == ['touched by the tyre'] and p.tyre_touches
    assert p.roll != pytest.approx(0.0, abs=0.5)       # one tyre up on the base


def test_the_bumper_sensor_reads_the_body_at_its_own_height():
    # The body leans away: at the sensor's height it is narrower than at the bumper's lower edge.
    course = simulation.Course(simulation.load_world({'cones': [[0.0, 0.5, 'c']]}))
    low, high = (course.ray(0.0, 0.0, 0.0, 1.0, height=h) for h in (0.0, simulation.FRONT_SENSOR_HEIGHT))
    assert low == pytest.approx(0.5 - simulation.CONE_RADIUS)
    assert high - low == pytest.approx((simulation.FRONT_SENSOR_HEIGHT - 0.025) * 75 / 430, abs=1e-4)
