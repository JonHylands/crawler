"""The cycle log (autonomy/cyclelog.py): what the run viewer (viewer/timeline.html) reads, as
viewer/cycle-log-format.md describes it."""

import json

from autonomy import cyclelog
from autonomy.controller import Controller
from crawler import sim as simulation
from crawler.catalog import make_catalog


def run_logged(tmp_path, mission='Yard loop', seconds=40):
    def make(platform, clock):
        return Controller(platform, make_catalog(), clock=clock, log_dir=str(tmp_path))
    sim, controller = simulation.run_sim(make, world='yard', mission=mission, seconds=seconds,
                                         urc_options={'cat': 'Courses'})
    controller.end_mission('test over')
    (path,) = (tmp_path / 'runs').glob('*.jsonl')
    return [json.loads(line) for line in open(path)]


def test_the_log_is_what_the_viewer_reads(tmp_path):
    records = run_logged(tmp_path)
    header, end = records[0], records[-1]
    cycles = [r for r in records if r['k'] == 'c']
    events = [r for r in records if r['k'] == 'ev']
    assert header['k'] == 'run' and header['version'] == cyclelog.VERSION
    assert header['robot'] == 'CRAWLER' and header['mission'] == 'Yard loop' and header['frame'] == 'enu'
    for key in ('start', 'ms', 'cycle_ms', 'ranges', 'range_info', 'range_lanes', 'lanes', 'body', 'definition', 'profile'):
        assert key in header, key
    names = header['ranges']
    assert [i['name'] for i in header['range_info']] == names
    for lane in header['range_lanes']:
        assert lane['of'] and set(lane['of']) <= set(names)
    assert header['body']['kind'] == 'car'
    world = header['sim']['world']
    assert world['name'] == 'yard' and world['walls'] and all(isinstance(v, int) for v in world['walls'][0])
    # every tick: in time order, the ranges in the header's order, the truth from the sim
    assert end['k'] == 'end' and end['cycles'] == len(cycles) and end['dropped'] == 0
    assert [c['n'] for c in cycles] == list(range(len(cycles)))
    assert all(b['ms'] > a['ms'] for a, b in zip(cycles, cycles[1:]))
    for c in cycles:
        assert len(c['rng']) == len(names)
        assert {'nav', 'dec', 'pos', 'heading', 'true', 'spd', 'out', 'run', 'mt'} <= set(c)
    assert any(c['run'] for c in cycles) and any(c['dec'] for c in cycles)
    # the text log's lines are events, on the same clock
    texts = [e['msg'] for e in events]
    assert texts[0] == 'Mission Yard loop started (paused)' and events[0]['ms'] == header['ms']
    assert any(t.startswith('Succeeded Go toward') for t in texts)
    assert cycles[0]['ms'] <= events[-1]['ms'] <= end['ms']


def test_the_park_world_has_its_cones():
    marks = simulation.SimLog(simulation.SimCrawler('park', 1)).header()['world']['marks']
    cones = [m['name'] for m in marks if m['kind'] == 'cone']
    assert cones == ['1', '2', '3', '4', '5', 'F'] and any(m['kind'] == 'decoy' for m in marks)


def test_sensors_survive_the_log():
    """The brain is given the logged sensors, so logging them again changes nothing."""
    sim = simulation.SimCrawler('park', 3)
    for _ in range(40):
        sim.advance(0.05)
    sensors = sim.platform.read()
    info = cyclelog.range_info(sensors)
    record = cyclelog.sensors_record(sensors, info)
    again = cyclelog.sensors_record(cyclelog.sensors_from_record(record, info), info)
    assert again == record
    # a tick with a sensor missing still logs (the full list goes in rng_x)
    sensors.ranges = sensors.ranges[1:]
    record = cyclelog.sensors_record(sensors, info)
    assert record['rng'][0] is None and len(record['rng']) == len(info) and 'rng_x' in record
    assert cyclelog.sensors_record(cyclelog.sensors_from_record(record, info), info) == record
