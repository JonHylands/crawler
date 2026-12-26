"""The "Touch cone" mission: the cone in view ahead, once, indoors (no GPS)."""

import pytest

from crawler import sim as simulation

from test_missions import run
from test_stuck import OPEN


def touch(monkeypatch, cones, seed=1, **world):
    monkeypatch.setattr(simulation.SimGPS, 'poll', lambda self: None)
    far = [0.0]

    def on_tick(sim, controller):
        far[0] = max(far[0], abs(sim.physics.x) + abs(sim.physics.y))

    sim, controller = run('Touch cone', dict(OPEN, cones=cones, **world), 'Tests', seed=seed, seconds=100, on_tick=on_tick)
    return sim, controller.finished_result, far[0]


@pytest.mark.parametrize('seed', [1, 2, 3])
@pytest.mark.parametrize('x, y', [(0.0, 3.0), (-0.45, 3.0), (0.3, 2.0)])
def test_touches_the_cone_gently_and_backs_off(monkeypatch, x, y, seed):
    # A room: walls 1.2 m either side, and 2 m behind the cone.
    walls = [[-1.6, -1, -1.6, y + 2], [1.6, -1, 1.6, y + 2], [-1.6, y + 2, 1.6, y + 2]]
    sim, result, _ = touch(monkeypatch, [[x, y, '1']], seed, walls=walls)
    cone, = sim.course.cones
    assert result is not None and result.ok, result
    assert cone['touched'] and not cone['knocked'] and sim.physics.bumps == 0
    assert sim.physics.y < y - 0.6                # backed off, and stopped
    assert sim.physics.speed == pytest.approx(0, abs=0.01)


@pytest.mark.parametrize('cones', [[], [[0.0, 6.0, '1']]])
def test_stays_put_without_a_cone_near_ahead(monkeypatch, cones):
    sim, result, far = touch(monkeypatch, cones)
    assert result is not None and not result.ok and 'no cone' in result.reason
    assert far < 0.02
