"""The metrics script (autonomy/analyse.py) on real sim logs."""

import json

from autonomy import analyse, runinfo
from autonomy.controller import Controller
from crawler import sim as simulation
from crawler.catalog import make_catalog


def sim_log(tmp_path, mission, world, seconds, seed=1):
    catalog = make_catalog()
    sim, controller = simulation.run_sim(lambda p, clock: Controller(p, catalog, clock=clock, log_dir=str(tmp_path)),
                                         world=world, mission=mission, seconds=seconds, seed=seed)
    controller.end_mission('sim ended')               # as python3 -m crawler --sim does
    logs = sorted((tmp_path / 'runs').glob('*.jsonl'))
    return str(logs[-1])


def test_a_park_course_run(tmp_path):
    m = analyse.metrics(analyse.load(sim_log(tmp_path, 'Park course', 'park', 400)))
    assert m['robot'] == 'CRAWLER' and m['mission'] == 'Park course'
    assert m['result'].startswith('succeeded') and m['score'] is not None and m['finish_s'] > 100
    assert m['objectives'] == 6 and m['objectives_touched'] == 6 and m['final_touched'] is True
    assert [x['objective'] for x in m['objective_times']][-1] == 'F'
    assert m['bumps'] == 0                            # touching the cones isn't bumping into them
    assert m['skipped'] == 0 and m['dropped'] == 0 and m['ended_cleanly']
    assert 0.3 < m['speed_running'] < 1.0
    assert m['verdict'] == ('ok', 'went well')
    table = analyse.markdown([m, m])
    assert table.count('\n') == len(analyse.ROWS) + 2 and '6 of 6 (final: yes)' in table


def test_notes_and_a_run_cut_short(tmp_path):
    path = sim_log(tmp_path, 'Park course', 'park', 30)
    run_id = analyse.load(path)['id']
    runinfo.write_notes(str(tmp_path / 'runs'), run_id, {'verdict': 'meh', 'interventions': 2, 'completed': False})
    lines = open(path).read().splitlines()
    with open(path, 'w') as f:                        # a crash: no end record, a last line cut short
        f.write('\n'.join(lines[:-1]) + '\n' + lines[-1][:20])
    m = analyse.metrics(analyse.load(path))
    assert not m['ended_cleanly'] and m['result'] is None
    assert m['interventions'] == 2 and m['note_verdict'] == 'meh'
    assert m['verdict'][0] == 'bad' and 'not completed' in m['verdict'][1] and 'no end record' in m['verdict'][1]
    assert m['objectives'] == 6                       # from the header, with no end record


def test_the_command_line(tmp_path, capsys):
    sim_log(tmp_path, 'Drive 5 m', 'open', 30)
    runs = str(tmp_path / 'runs')
    assert analyse.main([runs]) == 0
    assert 'Drive 5 m' in capsys.readouterr().out
    assert analyse.main([runs, '--json']) == 0
    assert json.loads(capsys.readouterr().out)[0]['mission'] == 'Drive 5 m'
    assert analyse.main([runs, '--experiment', 'nothing-like-this']) == 1
