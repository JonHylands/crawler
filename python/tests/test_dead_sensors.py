"""A dead IMU or front sensor (both were, after two cold starts): no mission sets off without them, and one
whose IMU dies stops and waits for the URC's go."""
from crawler import control_table as ct
from test_missions import run


def fastest(seen, a, b):
    return max(v for t, v, _ in seen if a < t < b)


def kill(part, a, b, seen):
    """An on_tick with this sensor (an attribute of the sim's firmware board) dead from a to b."""
    def on_tick(sim, controller):
        sensor = getattr(sim.board, part)
        sensor.__dict__.pop('age_ms', None)
        if a <= sim.clock() < b:
            sensor.age_ms = lambda: None
        seen.append((sim.clock(), abs(sim.physics.speed), controller.paused))
    return on_tick


def test_it_wont_set_off_without_the_imu_or_the_front_sensor():
    for part in ('imu', 'front_range'):
        seen = []
        sim, controller = run('Park course', 'park', 'Courses', seconds=15, on_tick=kill(part, 0, 99, seen))
        assert controller.brain is not None and controller.paused, part
        assert fastest(seen, 0, 15) < 0.02, part
        assert sim.platform.last_state.mode != ct.MODE_AUTONOMOUS, part


def test_it_goes_once_the_sensor_is_back():
    seen = []
    run('Park course', 'park', 'Courses', seconds=30, resume_at=15.0, on_tick=kill('imu', 0, 10, seen))
    assert fastest(seen, 0, 14.9) < 0.02                       # back at 10, but it waits for go
    assert fastest(seen, 17, 30) > 0.3


def test_it_stops_if_the_imu_dies_and_waits_for_go():
    seen = []
    run('Park course', 'park', 'Courses', seconds=35, resume_at=25.0, on_tick=kill('imu', 10, 15, seen))
    assert fastest(seen, 5, 10) > 0.3
    assert fastest(seen, 12, 24.9) < 0.02
    assert all(paused for t, _, paused in seen if 11 < t < 24.9)
    assert fastest(seen, 27, 35) > 0.2


def test_a_moment_without_the_imu_doesnt_stop_it():
    seen = []
    run('Park course', 'park', 'Courses', seconds=16, on_tick=kill('imu', 10, 10.3, seen))
    assert not any(paused for t, _, paused in seen if t > 3)


def test_it_carries_on_if_the_front_sensor_dies_on_the_way():
    seen = []
    run('Park course', 'park', 'Courses', seconds=16, on_tick=kill('front_range', 10, 99, seen))
    assert not any(paused for t, _, paused in seen if t > 3)
