"""Whole runs in the simulator: the real firmware, the Pi's platform code and the controller,
with a scripted handheld URC. Slower (a second or two each)."""

import math

import pytest

from autonomy import replay as replay_mod
from autonomy.controller import Controller
from crawler import sim as simulation
from crawler.catalog import make_catalog


def run(mission, world, cat, seconds=900, seed=1, log_dir=None, on_tick=None, **urc):
    catalog = make_catalog(sim=True)
    return simulation.run_sim(lambda p, clock: Controller(p, catalog, clock=clock, log_dir=log_dir, check_packets=True),
                              world=world, mission=mission, seed=seed, seconds=seconds,
                              urc_options=dict(urc, cat=cat), on_tick=on_tick)


@pytest.mark.parametrize('seed', [1, 2])
def test_robomagellan_touches_every_cone(seed):
    sim, controller = run('Park course', 'park', 'Courses', seed=seed)
    assert controller.finished_result is not None and controller.finished_result.ok
    assert all(c['touched'] for c in sim.course.cones)
    assert not any(c['knocked'] for c in sim.course.cones)
    assert sim.urc.problems == [] and controller.packet_problems == []
    telemetry = sim.urc.telemetry()
    assert len(telemetry) > 100
    assert all(p.get('to') == simulation.URC_MAC for p in telemetry)


@pytest.mark.parametrize('mission,world,cat', [('Yard loop', 'yard', 'Courses'),
                                               ('Out and back', 'yard', 'Normal'),
                                               ('Drive 5 m', 'open', 'Tests')])
def test_other_missions(mission, world, cat):
    sim, controller = run(mission, world, cat, seconds=300)
    assert controller.finished_result is not None and controller.finished_result.ok, controller.finished_result
    assert sim.urc.problems == []


@pytest.mark.parametrize('seed', [1, 2, 5])
def test_round_the_end_of_a_long_wall(seed):
    # The far-avoid reflex remembers the wall until it has driven past it: a slow turn round the
    # end of it must not swing the nose into the wall it can no longer see.
    sim, controller = run('Wall run', 'wall', 'Sim tests', seconds=300, seed=seed)
    assert controller.finished_result is not None and controller.finished_result.ok, controller.finished_result
    assert sim.physics.bumps == 0


@pytest.mark.parametrize('seed', [3, 5])
def test_out_and_back_past_the_shed_without_a_bump(seed):
    # Holding its heading beside the shed must not drive it into the tree straight ahead.
    sim, controller = run('Out and back', 'yard', 'Normal', seconds=300, seed=seed)
    assert controller.finished_result is not None and controller.finished_result.ok
    assert sim.physics.bumps == 0


def test_drive_test_distance():
    sim, controller = run('Drive 5 m', 'open', 'Tests', seconds=60)
    start = sim.world['start']
    assert math.hypot(sim.physics.x - start[0], sim.physics.y - start[1]) == pytest.approx(5.0, abs=0.5)


def test_pause_stops_the_robot_and_the_clock():
    speeds = []
    sim, controller = run('Park course', 'park', 'Courses', seconds=40, pause_at=20.0, resume_at=30.0,
                          on_tick=lambda s, c: speeds.append((s.clock(), abs(s.physics.speed), c.mission_time)))
    paused = [(v, mt) for t, v, mt in speeds if 21.5 < t < 30.0]
    assert max(v for v, _ in paused) < 0.02
    assert max(mt for _, mt in paused) - min(mt for _, mt in paused) < 0.1     # mission time stood still
    assert max(v for t, v, _ in speeds if t > 33) > 0.2                         # and it carries on


def test_urc_link_loss_stops_the_robot():
    speeds = []
    sim, controller = run('Park course', 'park', 'Courses', seconds=50, silent_from=15.0,
                          on_tick=lambda s, c: speeds.append((s.clock(), abs(s.physics.speed))))
    assert max(v for t, v in speeds if 5 < t < 15) > 0.3
    # the last HELLO was at 14 s; the STM32 gives it LINK_TIMEOUT_S (6 s), then a moment to stop
    assert max(v for t, v in speeds if t > 21.5) < 0.02


def test_replay_reproduces_every_decision(tmp_path):
    run('Park course', 'park', 'Courses', seconds=120, log_dir=str(tmp_path))
    logs = list((tmp_path / 'runs').glob('*.jsonl'))
    assert len(logs) == 1
    header, ticks, footer = replay_mod.load(str(logs[0]))
    assert len(ticks) > 2000
    assert replay_mod.replay(header, ticks) == []


class FakeWeb:
    """The web URC server, as the platform sees it: packets arrive on another thread."""

    def __init__(self):
        self.on_packet = None
        self.sent = []

    def send(self, packet):
        self.sent.append(packet)

    def stop(self):
        pass


def test_web_urc_drives_a_mission():
    web = FakeWeb()
    script = [(0.2, {'type': 'MISSION-CATEGORIES'}), (0.4, {'type': 'MISSION-LIST', 'cat': 'Tests'}),
              (0.6, {'type': 'MISSION-STARTED', 'mission_name': 'Drive 5 m', 'cat': 'Tests'}),
              (1.0, {'type': 'MISSION-STATUS', 'paused': False})]

    def on_tick(sim, controller):
        while script and sim.clock() >= script[0][0]:
            web.on_packet(dict(script.pop(0)[1], urc='web-test'))

    catalog = make_catalog()
    sim, controller = simulation.run_sim(lambda p, clock: Controller(p, catalog, clock=clock, check_packets=True),
                                         world='open', mission='Drive 5 m', seconds=20, web=web, on_tick=on_tick)
    types = [p.get('type') for p in web.sent if p.get('type') not in (None, 'sensors')]     # (sensors: the battery)
    assert types[:3] == ['control', 'categories', 'missions']      # every packet got through, not just the first
    assert controller.finished_result is not None and controller.finished_result.ok
    assert all(p.get('to') == 'web-test' for p in web.sent if 'type' not in p)


def test_a_quiet_web_urc_pauses_the_mission():
    """A phone that says HELLO, then goes quiet (out of range, screen locked): the board never
    hears a web URC, so the controller pauses, and stays paused until the URC says go again."""
    web = FakeWeb()
    script = [(0.2, {'type': 'HELLO', 'name': 'phone'}),
              (0.6, {'type': 'MISSION-STARTED', 'mission_name': 'Park course', 'cat': 'Courses'}),
              (1.0, {'type': 'MISSION-STATUS', 'paused': False})]
    script += [(t, {'type': 'HELLO', 'name': 'phone'}) for t in range(2, 16, 2)]   # quiet after 14 s
    script += [(26.0, {'type': 'HELLO', 'name': 'phone'}),                    # back, but not saying go
               (30.0, {'type': 'MISSION-STATUS', 'paused': False})]
    script.sort(key=lambda item: item[0])
    seen = []

    def on_tick(sim, controller):
        while script and sim.clock() >= script[0][0]:
            web.on_packet(dict(script.pop(0)[1], urc='web-phone'))
        seen.append((sim.clock(), abs(sim.physics.speed), controller.paused, controller.mission_time))

    catalog = make_catalog()
    sim, controller = simulation.run_sim(lambda p, clock: Controller(p, catalog, clock=clock),
                                         world='park', mission='Park course', seconds=40, web=web,
                                         on_tick=on_tick)
    assert max(v for t, v, _, _ in seen if 5 < t < 14) > 0.3
    assert not any(p for t, _, p, _ in seen if 1.5 < t < 20.0)    # the last HELLO was at 14 s
    stopped = [(v, mt) for t, v, p, mt in seen if 21.5 < t < 30.0]
    assert max(v for v, _ in stopped) < 0.02                      # stopped, and still stopped when it's back
    assert max(mt for _, mt in stopped) - min(mt for _, mt in stopped) < 0.1
    assert max(v for t, v, _, _ in seen if t > 33) > 0.2          # go again: it carries on


def test_a_web_urc_without_hello_gets_no_link_check():
    """An old web URC that never says HELLO isn't paused for being quiet (it couldn't run at all)."""
    web = FakeWeb()
    script = [(0.6, {'type': 'MISSION-STARTED', 'mission_name': 'Park course', 'cat': 'Courses'}),
              (1.0, {'type': 'MISSION-STATUS', 'paused': False})]

    def on_tick(sim, controller):
        while script and sim.clock() >= script[0][0]:
            web.on_packet(dict(script.pop(0)[1], urc='web-old'))

    catalog = make_catalog()
    sim, controller = simulation.run_sim(lambda p, clock: Controller(p, catalog, clock=clock),
                                         world='park', mission='Park course', seconds=20, web=web,
                                         on_tick=on_tick)
    assert controller.paused is False


def test_sim_only_missions_are_not_offered_on_the_robot():
    robot = {c['name']: [m['name'] for m in c['missions']] for c in make_catalog().categories}
    sim = {c['name']: [m['name'] for m in c['missions']] for c in make_catalog(sim=True).categories}
    assert not any('Wall run' in names for names in robot.values()) and 'Sim tests' not in robot
    assert sim['Sim tests'] == ['Wall run'] and 'Wall run' not in sim['Courses']


@pytest.mark.parametrize('seed', [1, 2, 3])
def test_drive_5_m_is_straight_while_the_gps_finds_north(seed):
    sim, controller = run('Drive 5 m', 'open', 'Tests', seed=seed, seconds=60)
    assert controller.finished_result.ok
    assert abs(sim.physics.x) < 0.15 and 4.8 < sim.physics.y < 5.6        # it starts at (0, 0), facing north


@pytest.mark.parametrize('seed', [1, 2, 3])
def test_drive_3_m_is_slow_and_stops_soon(seed):
    fastest = []
    sim, controller = run('Drive 3 m', 'open', 'Tests', seed=seed, seconds=60,
                          on_tick=lambda s, c: fastest.append(s.physics.speed))
    assert controller.finished_result.ok
    assert abs(sim.physics.x) < 0.1 and 2.9 < sim.physics.y < 3.25
    assert max(fastest) < 0.45
