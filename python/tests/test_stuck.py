"""Noticing it's stuck while its tyres spin (progress.py), and the throttle at a crawl. The sim's
motor never stalls: blocked, the encoder counts on."""
import pytest

from autonomy import replay as replay_mod
from autonomy.monitors import StuckMonitor
from autonomy.engine import Intent
from crawler import sim as simulation
from crawler.config import CrawlerConfig
from crawler.motion import AckermannModel, interpolate
from test_missions import run

# On the Wall run's way to its first waypoint, without the wall.
OPEN = dict(name='trap', start=[0, 0, 0], cones=[], trees=[], walls=[], rough=[], decoys=[], snags=[],
            gps={'bias': [0.3, -0.2], 'noise': 0.8})
SNAG = {'snags': [[2.2, 6.0, 0.3]]}
FENCE = {'walls': [[1.5, 8.0, 5.0, 7.0]]}


def drive(seed=1, mission='Wall run', cat='Sim tests', world=None, **kw):
    """Returns (controller, sim, [(noticed at, seconds spinning by then or None if it wasn't)])."""
    found, spell = [], {'from': None, 'to': -9.0, 'count': 0}

    def on_tick(sim, controller):
        now = sim.clock()
        if sim.physics.spinning:
            if now - spell['to'] > 0.5:
                spell['from'] = now
            spell['to'] = now
        monitor = next((m for m in controller.brain.monitors if isinstance(m, StuckMonitor)), None) if controller.brain else None
        if monitor is not None and monitor.count != spell['count']:
            spell['count'] = monitor.count
            found.append((now, now - spell['from'] if now - spell['to'] < 0.6 else None))
    sim, controller = run(mission, dict(OPEN, **world) if isinstance(world, dict) else world, cat, seconds=300,
                          seed=seed, on_tick=on_tick, **kw)
    return controller, sim, found


@pytest.mark.parametrize('trap', [SNAG, {'rough': [[2.2, 6.0, 0.8]]}, dict(SNAG, **FENCE)])
@pytest.mark.parametrize('seed', [1, 2])
def test_notices_and_gets_free(trap, seed):
    controller, sim, found = drive(seed, world=trap)
    assert controller.finished_result is not None and controller.finished_result.ok
    assert found and all(spun is not None for _, spun in found), found       # never a false alarm
    assert found[0][1] < 6.0


def test_without_gps_the_ranges_show_it(monkeypatch):
    monkeypatch.setattr(simulation.SimGPS, 'poll', lambda self: None)
    controller, sim, found = drive(world=dict(SNAG, **FENCE))
    assert controller.finished_result is not None and controller.finished_result.ok
    assert found and found[0][1] is not None and found[0][1] < 5.0


@pytest.mark.parametrize('mission,world,cat,seed', [('Wall run', {}, 'Sim tests', 3), ('Wall run', 'wall', 'Sim tests', 2),
                                                    ('Yard loop', 'yard', 'Courses', 3), ('Out and back', 'yard', 'Normal', 3)])
def test_no_false_alarms(mission, world, cat, seed):     # the wall's seed 2 weaves left and right
    controller, sim, found = drive(seed, mission, cat, world)
    assert controller.finished_result is not None and controller.finished_result.ok
    assert found == [] and sim.physics.spun == 0


def test_replays_with_the_position_put_right(tmp_path):
    drive(world=SNAG, log_dir=str(tmp_path))
    header, ticks, _ = replay_mod.load(str(next((tmp_path / 'runs').glob('*.jsonl'))))
    assert 'wheels turned' in open(str(next((tmp_path / 'runs').glob('*.jsonl')))).read()
    assert replay_mod.replay(header, ticks) == []


def motor(throttle, starts_early=0.0, strength=1.0):
    """The speed a throttle gives (m/s), from a motor a little different from the measured one."""
    speed = interpolate(simulation.CrawlerPhysics.THROTTLE_CURVE, abs(throttle) + starts_early) * strength
    return speed if throttle > 0 else -speed


def test_slowing_to_a_crawl_never_throttles_backwards():
    config = CrawlerConfig()
    model, speed, lowest = AckermannModel(config), 0.9, 0.0
    for i in range(200):
        throttle, _ = model.command(Intent(0.9 if i < 40 else 0.03, 0.0, None, ''), 0.0, speed, 0.05)
        pushing = motor(throttle, starts_early=1.5)
        speed += (pushing - speed) * 0.15
        lowest = min(lowest, throttle)
    assert lowest >= 0.0
    assert speed == pytest.approx(0.03, abs=0.01)


@pytest.mark.parametrize('encoder', [0.95, 1.0, 1.05])
@pytest.mark.parametrize('starts_early,strength', [(0.0, 1.0), (1.5, 1.0), (-1.5, 1.0), (0.0, 0.8), (0.0, 1.3)])
def test_speed_settles_and_does_not_hunt(encoder, starts_early, strength):
    model, speed, read = AckermannModel(CrawlerConfig()), 0.0, 0.0
    for want in (0.9, 0.35, 0.12, 0.03, 0.9):
        seen = []
        for _ in range(140):
            throttle, _ = model.command(Intent(want, 0.0, None, ''), 0.0, read, 0.05)
            pushing = motor(throttle, starts_early, strength)
            speed += (pushing - speed) * 0.15
            read += (speed * encoder - read) * 0.5
            seen.append(speed)
        assert max(seen[-30:]) - min(seen[-30:]) < 0.05, want
        assert seen[-1] == pytest.approx(want / encoder, abs=0.03)


def test_the_curve_gets_cruise_speed_at_once_and_within_the_limit():
    config = CrawlerConfig()
    model, speed = AckermannModel(config), 0.0
    for _ in range(30):                                        # 1.5 s
        throttle, _ = model.command(Intent(0.9, 0.0, None, ''), 0.0, speed, 0.05)
        speed += (motor(throttle) - speed) * 0.15
    assert speed == pytest.approx(0.9, abs=0.08)
    assert motor(config.max_throttle) < 1.4                    # flat out, if the encoder fails
