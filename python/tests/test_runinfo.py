"""What each run represents (autonomy/runinfo.py): the header stamp, the current experiment, notes,
the run list, and the live server's notes, marks and runs."""

import http.client
import json
import os

import pytest

from autonomy import runinfo
from autonomy.controller import Controller
from autonomy.live import LiveHub, serve_live
from crawler import sim as simulation
from crawler.catalog import make_catalog


def sim_run(log_dir, mission='Drive 5 m', world='open', cat='Tests', seconds=60, live=None, on_tick=None):
    catalog = make_catalog()
    sim, controller = simulation.run_sim(
        lambda p, clock: Controller(p, catalog, clock=clock, log_dir=log_dir, check_packets=True, live=live),
        world=world, mission=mission, seconds=seconds, urc_options={'cat': cat}, on_tick=on_tick)
    controller.end_mission('test over')
    return sim, controller


def test_experiment_carries_over_until_changed(tmp_path):
    log_dir = str(tmp_path)
    assert runinfo.current_experiment(log_dir) is None
    runinfo.set_experiment(log_dir, 'blocked-walk', 'Does the escape free a held robot?')
    exp = runinfo.current_experiment(log_dir)
    assert exp['id'] == 'blocked-walk' and exp['purpose'].startswith('Does')
    with pytest.raises(ValueError):
        runinfo.set_experiment(log_dir, '../escape')
    runinfo.clear_experiment(log_dir)
    assert runinfo.current_experiment(log_dir) is None


def test_the_header_says_what_the_run_was(tmp_path):
    log_dir = str(tmp_path)
    runinfo.set_experiment(log_dir, 'drive-check', 'Straight?')
    sim_run(log_dir)
    runinfo.set_experiment(log_dir, 'second-look')
    sim_run(log_dir)
    runs = runinfo.list_runs([os.path.join(log_dir, 'runs')])
    assert len(runs) == 2
    first = runs[0]['header']
    assert first['id'] == os.path.basename(runs[0]['path'])[:-len('.jsonl')]
    assert first['experiment']['id'] == 'drive-check' and first['experiment']['purpose'] == 'Straight?'
    assert first['clock'] == 'sim'
    assert first['config']['rear_bearings'] == [-135.0, 180.0, 135.0]   # Crawler: every setting it ran with
    code = first.get('code')
    assert code is None or (code['commit'] and isinstance(code['dirty'], bool))
    assert runs[1]['header']['experiment']['id'] == 'second-look'
    assert [r['id'] for r in runinfo.list_runs([os.path.join(log_dir, 'runs')], experiment='drive-check')] == [runs[0]['id']]
    assert runs[0]['end'] is not None


def test_notes_merge_check_and_clear(tmp_path):
    runs_dir = str(tmp_path)
    notes, problems = runinfo.write_notes(runs_dir, 'r1', {'verdict': 'good', 'interventions': 1, 'comment': 'fine'})
    assert problems == [] and notes['verdict'] == 'good'
    notes, problems = runinfo.write_notes(runs_dir, 'r1', {'verdict': 'great', 'colour': 'red', 'interventions': -1,
                                                           'completed': 'yes'})
    assert len(problems) == 4 and runinfo.read_notes(runs_dir, 'r1')['verdict'] == 'good'   # nothing saved
    notes, problems = runinfo.write_notes(runs_dir, 'r1', {'verdict': None, 'completed': False})
    assert 'verdict' not in notes and notes['completed'] is False and notes['comment'] == 'fine'
    with pytest.raises(ValueError):
        runinfo.notes_path(runs_dir, '../../etc/passwd')


def test_list_and_markdown_table(tmp_path):
    log_dir = str(tmp_path)
    runinfo.set_experiment(log_dir, 'drive-check')
    sim_run(log_dir)
    runs_dir = os.path.join(log_dir, 'runs')
    run_id = runinfo.list_runs([runs_dir])[0]['id']
    runinfo.write_notes(runs_dir, run_id, {'verdict': 'meh', 'comment': 'pulled | left'})
    table = runinfo.markdown_table(runinfo.list_runs([runs_dir], 'drive-check'))
    lines = table.splitlines()
    assert lines[0].startswith('| run | mission |') and len(lines) == 3
    assert run_id in lines[2] and 'meh' in lines[2] and 'pulled / left' in lines[2] and 'sim' in lines[2]


def request(port, method, path, body=None):
    conn = http.client.HTTPConnection('127.0.0.1', port, timeout=10)
    conn.request(method, path, body=body)
    res = conn.getresponse()
    data = res.read()
    conn.close()
    try:
        return res.status, json.loads(data)
    except ValueError:
        return res.status, data


def test_the_robot_serves_notes_marks_and_runs(tmp_path):
    log_dir = str(tmp_path)
    runs_dir = os.path.join(log_dir, 'runs')
    hub = LiveHub()
    server = serve_live(hub, '127.0.0.1', 0, runs_dir=runs_dir)
    port = server.server_address[1]
    seen = {}

    def on_tick(sim, controller):
        if 'id' not in seen and sim.clock() > 3:
            # Mid-run: the run is listed before its log reaches the disk, and can have notes already.
            status, runs = request(port, 'GET', '/runs')
            running = [r for r in runs if r['running']]
            seen['id'] = running[0]['id'] if running else None
            seen['notes'] = request(port, 'POST', '/notes?run=' + str(seen['id']),
                                    json.dumps({'verdict': 'good', 'interventions': 1}))
            seen['mark'] = request(port, 'POST', '/mark', b'cone looked odd')
    try:
        sim_run(log_dir, live=hub, on_tick=on_tick)
        run_id = seen['id']
        assert run_id and seen['notes'][0] == 200 and seen['notes'][1]['verdict'] == 'good'
        assert seen['mark'][0] == 200
        status, notes = request(port, 'GET', '/notes?run=' + run_id)
        assert status == 200 and notes['interventions'] == 1
        assert request(port, 'POST', '/notes?run=' + run_id, json.dumps({'verdict': 'great'}))[0] == 400
        assert request(port, 'GET', '/notes?run=..%2Fexperiment')[0] == 400
        assert request(port, 'GET', '/notes?run=no-such-run')[0] == 404
        status, body = request(port, 'GET', '/runs/' + run_id + '.jsonl')
        assert status == 200
        with open(os.path.join(runs_dir, run_id + '.jsonl')) as f:
            records = [json.loads(line) for line in f]
        marks = [r for r in records if r['k'] == 'ev' and r['src'] == 'Mark']
        assert [m['msg'] for m in marks] == ['cone looked odd']
        status, runs = request(port, 'GET', '/runs')
        assert runs[0]['id'] == run_id and runs[0]['verdict'] == 'good' and not runs[0]['running']
    finally:
        server.shutdown()
