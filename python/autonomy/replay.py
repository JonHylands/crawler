"""Replay a run's cycle log through a fresh brain and compare its decisions with the log's.

    python3 -m autonomy.replay logs/runs/2026-12-17_15-30-06_Park-course.jsonl
    python3 -m autonomy.replay RUN.jsonl --events        # print the engine's events as it goes
    python3 -m autonomy.replay RUN.jsonl --at 120 --window 2   # the ticks round mission time 120 s

The brain sees nothing but what's in the log (sensors, mission time, run/paused), so the same
code makes the same decisions, tick for tick: a difference means the code changed (that's the
point, after a fix: did the decision you meant to change change, and nothing else?), or the
brain read something it shouldn't (the wall clock, a random number).
"""

import argparse
import json
import sys

from . import cyclelog
from .brain import Brain
from .missions import mission_from_dict
from .robot import RobotProfile
from .world import Sensors


def load(path):
    """(header, ticks, footer) from a cycle log (cyclelog.py; version 1, the "type" records
    Crawler wrote before 2026-12-17, too)."""
    header, ticks, footer = None, [], None
    with open(path) as f:
        for line in f:
            if not line.strip():
                continue
            record = json.loads(line)
            kind = record.get('k') or record.get('type')
            if kind in ('run', 'header'):
                header = record
            elif kind in ('c', 'tick'):
                ticks.append(record)
            elif kind in ('end', 'footer'):
                footer = record
    if header is None:
        raise ValueError('{}: no header'.format(path))
    return header, ticks, footer


def tick_sensors(header, tick):
    if 'sensors' in tick:                           # the old format
        return Sensors.from_dict(tick['sensors'])
    return cyclelog.sensors_from_record(tick, header['range_info'])


def make_brain(header, profile=None, layers=None, monitors=None):
    definition = header.get('definition')
    if definition is None:
        raise ValueError('the log has no mission definition (logged before replay was possible)')
    if profile is None:
        fields = RobotProfile.__dataclass_fields__
        profile = RobotProfile(**{k: v for k, v in header['profile'].items() if k in fields})
    return Brain(mission_from_dict(definition), profile, layers=layers, monitors=monitors)


def replay(header, ticks, brain=None, on_tick=None):
    """Run the ticks through a brain. Returns a list of differences:
    (index, mission time, what, logged, replayed)."""
    brain = brain or make_brain(header)
    differences = []
    for i, tick in enumerate(ticks):
        intent, record = brain.tick(tick_sensors(header, tick), tick['mt'], run=tick['run'])
        logged = tick['out']
        if on_tick:
            on_tick(i, tick, record)
        for key in ('final', 'layer', 'events', 'finished'):
            if json.loads(json.dumps(record.get(key))) != logged.get(key):
                differences.append((i, tick['mt'], key, logged.get(key), record.get(key)))
    return differences


def main(argv=None):
    parser = argparse.ArgumentParser(prog='python3 -m autonomy.replay')
    parser.add_argument('log')
    parser.add_argument('--events', action='store_true', help='print the engine events')
    parser.add_argument('--at', type=float, help='print the ticks round this mission time')
    parser.add_argument('--window', type=float, default=1.0)
    parser.add_argument('--max', type=int, default=20, help='differences to show')
    args = parser.parse_args(argv)
    header, ticks, footer = load(args.log)

    def on_tick(i, tick, record):
        if args.events:
            for e in record.get('events', []):
                print('{:8.2f}  {:<10} {:<24} {}'.format(e['t'], e['event'], e.get('goal', ''), e.get('reason', '')))
        if args.at is not None and abs(tick['mt'] - args.at) <= args.window:
            top = (record.get('stack') or [{}])[-1]
            print('{:8.2f}  {:<20} {:<12} {}'.format(tick['mt'], top.get('name', ''), record.get('layer') or '',
                                                     record.get('final')))

    differences = replay(header, ticks, on_tick=on_tick)
    print('{} ticks, {} differences'.format(len(ticks), len(differences)))
    for d in differences[:args.max]:
        print('  tick {} (t {:.2f}) {}:\n    logged   {}\n    replayed {}'.format(*d))
    if footer:
        print('logged result:', footer.get('result'))
    return 1 if differences else 0


if __name__ == '__main__':
    sys.exit(main())
