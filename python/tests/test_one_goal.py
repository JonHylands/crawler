"""A mission of one goal (Drive 3 m, Drive 5 m, Touch cone) says how that goal went."""

import pytest

from autonomy.engine import FAILED, SUCCEEDED, TIMED_OUT, Result
from autonomy.missions import DriveTest
from crawler import sim as simulation

from test_missions import run
from test_stuck import OPEN


@pytest.mark.parametrize('mission, world', [('Drive 3 m', OPEN), ('Drive 5 m', OPEN),
                                            ('Touch cone', dict(OPEN, cones=[[0.0, 3.0, '1']]))])
def test_going_nowhere_is_a_failure(monkeypatch, mission, world):
    # The motor's switch is off (2026-12-28): it was stuck, gave up, and said "all objectives done".
    monkeypatch.setattr(simulation.CrawlerPhysics, 'THROTTLE_CURVE', ((0.0, 0.0), (100.0, 0.0)))
    sim, controller = run(mission, world, 'Tests', seconds=100)
    result = controller.finished_result
    assert abs(sim.physics.x) + abs(sim.physics.y) < 0.02
    assert result is not None and result.status == FAILED and 'stuck' in result.reason, result


@pytest.mark.parametrize('mission', ['Drive 3 m', 'Drive 5 m'])
def test_driving_the_distance_is_a_success(mission):
    _, controller = run(mission, 'open', 'Tests', seconds=60)
    result = controller.finished_result
    assert result is not None and result.status == SUCCEEDED and 'drove' in result.reason, result


def test_a_drive_that_runs_out_of_time_did_not_succeed():
    mission = DriveTest(dist=3.0)
    mission.goal = mission.make_goal()
    mission.goal_finished(mission.goal, Result(TIMED_OUT, 'budget of 20 s used up'), None)
    assert not mission.final_result(None).ok
