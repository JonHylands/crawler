"""The STM32 losing its power in mid-mission: its encoder count and the IMU's yaw start again from 0,
but the robot mustn't seem to jump or turn; and the mission waits for the URC's go."""
import math

import pytest

from autonomy.geometry import heading_difference
from crawler import control_table as ct
from crawler.stm32 import TICKS_MODULO, restarted
from test_by_hand import drive
from test_missions import run


def test_telling_a_restart_from_a_gap():
    assert not restarted(100050, 100000, 0.05)
    assert not restarted(106600, 100000, 6.6)                  # unplugged for a while: it ran on
    assert not restarted(20, TICKS_MODULO - 30, 0.05)          # its clock wrapped
    assert restarted(300, 100000, 1.5)
    assert restarted(9000, 5000, 20.0)                         # further on than before, but not by enough
    assert not restarted(100020, 100000, 0.9)                  # (a slow tick here isn't one)


def cut(at, seconds, imu=True):
    """An on_tick that cuts the board's power, and notes how the estimate and the truth move."""
    seen, done = [], []

    def on_tick(sim, controller):
        if not done and sim.clock() >= at:
            done.append(True)
            sim.cut_power(seconds, imu)
        p, b = sim.physics, controller.brain
        pose = b.snapshot.local if b is not None and b.snapshot is not None else None
        seen.append((sim.clock(), abs(p.speed), controller.paused, sim.platform.odometer, p.wheel_distance,
                     pose and heading_difference(pose.heading, p.heading), pose and (pose.x, pose.y)))
    return on_tick, seen


@pytest.mark.parametrize('seconds,imu', [(0.8, True), (0.8, False), (5.0, True)])
def test_the_position_goes_on_from_where_it_was(seconds, imu):
    on_tick, seen = cut(12.0, seconds, imu)
    sim, controller = run('Park course', 'park', 'Courses', seconds=300, on_tick=on_tick, resume_at=25.0)
    before = [s for s in seen if s[0] < 11.95][-1]
    after = [s for s in seen if 12.2 + seconds < s[0] < 24.5]
    assert before[3] > 2.0
    for s in after:
        assert s[3] == pytest.approx(before[3], abs=0.6)                       # the odometer didn't jump back
        assert math.dist(s[6], before[6]) < 0.6
        assert abs(heading_difference(s[5], before[5])) < 6.0                  # nor the heading
    assert all(s[2] for s in after) and max(s[1] for s in after if s[0] > 14) < 0.02     # it waits for go
    assert controller.finished_result is not None and controller.finished_result.ok      # and then finishes


def test_a_paused_mission_stays_paused_with_the_stick_held():
    """The board comes back with no mission, when the transmitter drives: the Pi must tell it otherwise."""
    on_tick, _ = cut(7.0, 0.8)
    sim, controller, seen = drive(seconds=12, script=on_tick, pause_at=6.0)
    late = [s for s in seen if 8.0 < s[0]]
    assert late and all(mode == ct.MODE_STOPPED and out == 1500 for _, mode, out, _ in late)


def test_by_hand_the_transmitter_drives_again():
    on_tick, _ = cut(7.0, 0.8)
    sim, controller, seen = drive(seconds=14, script=on_tick)
    assert not controller.paused and seen[-1][1] == ct.MODE_RC and sim.physics.speed > 0.3
