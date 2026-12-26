"""Recording RC driving: the RC transmitter drives, the robot logs it, and the URC's pause still stops it."""
import json

import pytest

from autonomy import replay as replay_mod
from crawler import control_table as ct
from test_missions import run


def drive(tmp_path=None, throttle=1690, steering=1550, seconds=12, script=None, **urc):
    """The sticks held from 3 s. script(sim, controller): more to do each tick."""
    seen = []

    def on_tick(sim, controller):
        if sim.clock() > 3 and throttle:
            sim.rc_throttle.pulse_us, sim.rc_steering.pulse_us = throttle, steering
        if script:
            script(sim, controller)
        s = sim.platform.last_state
        seen.append((sim.clock(), s.mode, s.throttle_out_us, sim.physics.speed))
    sim, controller = run('Record RC', 'open', 'Tests', seconds=seconds, on_tick=on_tick,
                          log_dir=str(tmp_path) if tmp_path else None, **urc)
    return sim, controller, seen


def read_log(controller, tmp_path):
    controller.end_mission('test over')
    path = str(next((tmp_path / 'runs').glob('*.jsonl')))
    return path, [json.loads(line) for line in open(path)]


def test_rc_drives_and_everything_is_logged(tmp_path):
    sim, controller, seen = drive(tmp_path)
    assert sim.physics.speed > 0.3 and seen[-1][1] == ct.MODE_RC
    assert controller.packet_problems == [] and sim.urc.problems == []
    assert sim.urc.telemetry()[-1]['state'] == 'BY HAND'
    path, records = read_log(controller, tmp_path)
    header, last = records[0], [r for r in records if r['k'] == 'c'][-1]
    assert last['nav'] == 'By hand' and last['run'] and last['mode'] == 'RC'
    assert last['thr'] == last['rc_thr'] == 38.0 and last['str'] == last['rc_str'] == 10.0
    assert last['steer'] == pytest.approx(-0.1) and last['speed'] > 0.3 and last['odo'] > 1
    assert last['pos'] != [0, 0] and {'pitch', 'roll', 'rng'} <= set(last)
    keys = [lane['key'] for lane in header['lanes']]
    assert 'thr' in keys and 'roll' in keys and 'spd' not in keys
    head, ticks, _ = replay_mod.load(path)
    assert replay_mod.replay(head, ticks) == []


def test_nothing_moves_until_go():
    sim, controller, seen = drive(go_after=6.0)
    waiting = [s for s in seen if 3.5 < s[0] < 6.4]
    assert waiting and all(mode == ct.MODE_STOPPED and out == 1500 for _, mode, out, _ in waiting)
    assert seen[-1][1] == ct.MODE_RC and sim.physics.speed > 0.3


def test_pause_stops_it_with_the_stick_held():
    sim, controller, seen = drive(pause_at=6.0, resume_at=9.0)
    paused = [s for s in seen if 6.2 < s[0] < 8.9]
    assert all(mode == ct.MODE_STOPPED and out == 1500 for _, mode, out, _ in paused)
    assert abs(paused[-1][3]) < 0.05
    assert seen[-1][1] == ct.MODE_RC and sim.physics.speed > 0.3


def test_a_lost_urc_neither_stops_the_driving_nor_the_log():
    sim, controller, seen = drive(silent_from=5.0, seconds=16)
    assert seen[-1][1] == ct.MODE_RC and sim.physics.speed > 0.3 and controller.brain is not None and not controller.paused


def test_no_transmitter_says_so_and_stays_put():
    sim, controller, seen = drive(throttle=0)
    assert sim.physics.wheel_distance == 0
    assert sim.urc.telemetry()[-1]['state'] == 'NO RC SIGNAL'


def test_a_mission_still_ignores_the_transmitter():
    def full_reverse(sim, controller):
        if sim.clock() > 1.0:                # the mission's open: before that, RC drives
            sim.rc_throttle.pulse_us, sim.rc_steering.pulse_us = 1000, 1000
    sim, controller = run('Drive 5 m', 'open', 'Tests', seconds=60, on_tick=full_reverse)
    assert controller.finished_result.ok and sim.physics.x ** 2 + sim.physics.y ** 2 > 20
