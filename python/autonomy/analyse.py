"""A robot's figures from its cycle logs: for baselines, and for comparing runs.

    python3 -m autonomy.analyse logs/runs/2026-12-18_09-35-19_Park-course.jsonl
    python3 -m autonomy.analyse logs/runs/                           # every run in a folder
    python3 -m autonomy.analyse logs/runs --experiment park-baseline --markdown
    python3 -m autonomy.analyse RUN.jsonl --json                     # everything, for scripts

Reads the shared cycle log (viewer/cycle-log-format.md) of any robot on the shared controller, and
its notes beside it (`<run id>.notes.json`). Per run:
  - the run: what it was (mission, experiment, code), its length, running and paused time, result;
  - the log's health: cycles skipped and dropped, cycle timing, error events;
  - the goal engine: goals started, failed and abandoned, signals, the reflexes in control, escapes;
  - the mission: objectives touched and when, the score;
  - motion: the estimated path and speed; in the sim, the true path, how far the estimate strayed
    from the truth, and bumps;
  - power, the notes, and marks.

Each run gets a verdict: each figure is checked (✓ fine, ⚠ a warning, ✗ a problem) and the worst
one is the run's. The figures and the checks are the viewer's (viewer/timeline.html,
`genericMetrics`, `genericHealth` and `GENERIC_ROWS`): change both together. Roz's `roz.analyse`
is the same idea for Roz's own logs. Standard library only.
"""

import argparse
import json
import math
import re
import sys

from . import runinfo

ERROR_RE = re.compile(r'^ERROR|WARNING|BusError|Error:|vvvvvvvv|Exception|failed|Traceback', re.IGNORECASE)
VOLTS_RE = re.compile(r'^Bus voltage ([\d.]+) volts')
SCORE_RE = re.compile(r'finished in ([\d.]+) s, score ([\d.]+)')
ESCAPE_GOAL = 'Get unstuck'


def event_kind(src, msg):
    """The viewer's event classes (timeline.html, classify): only the ones the figures use."""
    if src == 'Mark':
        return 'mark'
    if src == 'Engine':
        return 'error' if msg.startswith('Failed') else 'engine'
    if ERROR_RE.search(msg) or src == 'Watchdog':
        return 'error'
    return 'other'


def load(path):
    """A run: its header, cycles, events, end record (or None) and notes."""
    header, cycles, events, end = None, [], [], None
    with open(path) as f:
        for line in f:
            try:
                rec = json.loads(line)
            except ValueError:
                continue                      # a line cut short (a crash): the rest still counts
            if not isinstance(rec, dict):
                continue
            k = rec.get('k')
            if k == 'run':
                header = rec
            elif k == 'c':
                cycles.append(rec)
            elif k == 'ev':
                events.append(rec)
            elif k == 'end':
                end = rec
    if header is None:
        raise ValueError('{}: not a cycle log (no run header)'.format(path))
    info = runinfo.read_run(path) or {}
    return {'path': path, 'id': info.get('id') or header.get('id'), 'header': header, 'cycles': cycles,
            'events': events, 'end': end, 'notes': info.get('notes') or {}}


def path_length(cycles, key):
    total, any_step = 0.0, False
    for a, b in zip(cycles, cycles[1:]):
        p, q = a.get(key), b.get(key)
        if p and q:
            any_step = True
            total += math.hypot(q[0] - p[0], q[1] - p[1])
    return total if any_step else None


def metrics(run):
    h, c, end, notes = run['header'], run['cycles'], run['end'], run['notes']
    budget = h.get('cycle_ms') or 50
    m = {'id': run['id'], 'robot': h.get('robot'), 'mission': h.get('mission'), 'cat': h.get('cat'),
         'start': h.get('start')}
    end_ms = end['ms'] if end and end.get('ms') is not None else (c[-1]['ms'] if c else h.get('ms'))
    m['seconds'] = (end_ms - h['ms']) / 1000.0 if h.get('ms') is not None and end_ms is not None else None
    m['cycles'] = len(c)
    m['skipped'] = sum(max(0, b['n'] - a['n'] - 1) for a, b in zip(c, c[1:])
                       if a.get('n') is not None and b.get('n') is not None)
    m['dropped'] = end.get('dropped') if end else None
    m['ended_cleanly'] = end is not None
    m['result'] = end.get('result') if end else None
    m['end_reason'] = end.get('reason') if end else None

    run_ms = paused_ms = sum_dt = 0
    max_dt = None
    reflexes = {}
    for a, b in zip(c, c[1:]):
        d = b['ms'] - a['ms']
        sum_dt += d
        max_dt = d if max_dt is None or d > max_dt else max_dt
        if b.get('run') is True:
            run_ms += d
        elif b.get('run') is False:
            paused_ms += d
        if b.get('dec'):
            reflexes[b['dec']] = reflexes.get(b['dec'], 0) + d
    has_run = any(x.get('run') is not None for x in c)
    m['cycle_ms_mean'] = sum_dt / (len(c) - 1) if len(c) > 1 else None
    m['cycle_ms_max'] = max_dt
    m['cycle_budget_ms'] = budget
    m['seconds_running'] = run_ms / 1000.0 if has_run else None
    m['seconds_paused'] = paused_ms / 1000.0 if has_run else None
    m['reflexes'] = [{'name': k, 'seconds': v / 1000.0}
                     for k, v in sorted(reflexes.items(), key=lambda kv: -kv[1])]

    engine = [e.get('msg') or '' for e in run['events'] if e.get('src') == 'Engine']
    m['error_events'] = sum(1 for e in run['events'] if event_kind(e.get('src'), e.get('msg') or '') == 'error')
    m['goals_started'] = sum(1 for x in engine if x.startswith('Start '))
    m['goals_failed'] = sum(1 for x in engine if x.startswith('Failed '))
    m['goals_abandoned'] = sum(1 for x in engine if x.startswith('Abandoned '))
    m['signals'] = sum(1 for x in engine if x.startswith('Signal'))
    m['marks'] = sum(1 for e in run['events'] if e.get('src') == 'Mark')

    # Escapes: each "Get unstuck" goal, from its start to its end.
    m['escapes'], escaping, since = 0, 0.0, None
    for e in run['events']:
        msg = e.get('msg') or ''
        if e.get('src') != 'Engine':
            continue
        if msg.startswith('Start ' + ESCAPE_GOAL):
            m['escapes'] += 1
            since = e['ms'] if since is None else since
        elif since is not None and re.match(r'(Succeeded|Failed|Abandoned) ' + ESCAPE_GOAL, msg):
            escaping += (e['ms'] - since) / 1000.0
            since = None
    m['seconds_escaping'] = escaping

    m['estimated_mm'] = path_length(c, 'pos')
    m['true_mm'] = path_length(c, 'true')
    m['speed_running'] = (m['estimated_mm'] / 1000.0 / m['seconds_running']
                          if m['estimated_mm'] is not None and m['seconds_running'] else None)
    first = next((x for x in c if x.get('pos') and x.get('true')), None)
    if first:
        off = (first['true'][0] - first['pos'][0], first['true'][1] - first['pos'][1])
        errors = [math.hypot(x['true'][0] - x['pos'][0] - off[0], x['true'][1] - x['pos'][1] - off[1])
                  for x in c if x.get('pos') and x.get('true')]
        m['pos_error_max'], m['pos_error_end'] = max(errors), errors[-1]
    else:
        m['pos_error_max'] = m['pos_error_end'] = None
    m['bumps'] = sum(1 for x in c if x.get('bump')) if any(x.get('true') for x in c) else None

    # The mission's objectives, as it ended (or as it began, if it has no end record).
    summary = (end or {}).get('summary') or h.get('summary') or {}
    objectives = summary.get('objectives') or []
    m['objectives'] = len(objectives)
    m['objectives_touched'] = sum(1 for o in objectives if o.get('touched'))
    m['objectives_failed'] = [o.get('name') for o in objectives if o.get('failed')]
    finals = [o for o in objectives if o.get('role') == 'final']
    m['final_touched'] = bool(finals[0].get('touched')) if finals else None
    m['objective_times'] = [{'objective': x.get('objective'), 't': x.get('t'), 'result': x.get('result')}
                            for x in summary.get('log') or []]
    score = SCORE_RE.search(m['result'] or '')
    m['finish_s'] = float(score.group(1)) if score else None
    m['score'] = float(score.group(2)) if score else None

    volts = [float(VOLTS_RE.match(e.get('msg') or '').group(1)) for e in run['events']
             if VOLTS_RE.match(e.get('msg') or '')]
    volts += [x['volts'] for x in c if isinstance(x.get('volts'), (int, float))]
    m['volts_first'] = volts[0] if volts else None
    m['volts_min'] = min(volts) if volts else None
    m['volts_last'] = volts[-1] if volts else None
    m['volts_start'] = h.get('volts_start')

    for key in ('interventions', 'completed', 'comment', 'expect', 'setup'):
        m[key] = notes.get(key)
    m['note_verdict'] = notes.get('verdict')
    experiment = h.get('experiment') or {}
    m['experiment'] = experiment.get('id')
    m['purpose'] = experiment.get('purpose')
    m['code'] = h.get('code')
    m['clock'] = h.get('clock')
    m['health'] = health(m)
    m['verdict'] = verdict(m['health'])
    return m


def health(m):
    """{row label: (level, why)}: the viewer's checks (genericHealth), plus the mission's."""
    h = {}

    def flag(label, level, why):
        if label not in h or (h[label][0] == 'warn' and level == 'bad'):
            h[label] = (level, why)

    budget, cyc = m['cycle_budget_ms'], 'cycles (skipped, dropped)'
    if m['dropped']:
        flag(cyc, 'bad', '{} records dropped'.format(m['dropped']))
    if m['skipped']:
        flag(cyc, 'warn', '{} cycles skipped'.format(m['skipped']))
    if not m['ended_cleanly']:
        flag(cyc, 'warn', 'no end record')
    if m['cycle_ms_max'] is not None and m['cycle_ms_max'] > 5 * budget:
        flag('cycle interval mean / max', 'bad', 'a {} ms gap'.format(m['cycle_ms_max']))
    elif m['cycle_ms_max'] is not None and m['cycle_ms_max'] > 2 * budget:
        flag('cycle interval mean / max', 'warn', 'a {} ms gap'.format(m['cycle_ms_max']))
    if m['error_events']:
        flag('error events', 'warn', '{} errors, warnings or failed goals'.format(m['error_events']))
    if m['goals_failed']:
        flag('goals started (failed, abandoned)', 'warn',
             '{} goal{} failed'.format(m['goals_failed'], 's' if m['goals_failed'] > 1 else ''))
    if m['result'] and not re.search('succeeded', m['result'], re.IGNORECASE):
        flag('result', 'warn', 'result: ' + m['result'])
    if m['objectives_failed']:
        flag('objectives touched', 'warn', 'missed ' + ', '.join(str(x) for x in m['objectives_failed']))
    if m['escapes']:
        flag('escapes', 'warn', '{} escape{}'.format(m['escapes'], 's' if m['escapes'] > 1 else ''))
    if m['bumps']:
        flag('bumps (sim)', 'warn', '{} bump{}'.format(m['bumps'], 's' if m['bumps'] > 1 else ''))
    if m['pos_error_max'] is not None and m['pos_error_max'] > 5000:
        flag('estimate off the truth, max / end (sim)', 'bad', 'estimate {:.1f} m off'.format(m['pos_error_max'] / 1000))
    elif m['pos_error_max'] is not None and m['pos_error_max'] > 2500:
        flag('estimate off the truth, max / end (sim)', 'warn', 'estimate {:.1f} m off'.format(m['pos_error_max'] / 1000))
    if m['interventions']:
        flag('interventions (notes)', 'warn', '{} interventions'.format(m['interventions']))
    if m['completed'] is False:
        flag('completed (notes)', 'bad', 'not completed')
    if m['note_verdict'] == 'bad':
        flag('verdict (notes)', 'bad', 'verdict: bad')
    elif m['note_verdict'] == 'meh':
        flag('verdict (notes)', 'warn', 'verdict: meh')
    return h


def verdict(h):
    bad = [why for level, why in h.values() if level == 'bad']
    warn = [why for level, why in h.values() if level == 'warn']
    if bad:
        return ('bad', '; '.join(bad + warn))
    if warn:
        return ('warn', '; '.join(warn))
    return ('ok', 'went well')


# -- the rows: the viewer's GENERIC_ROWS, in its order ------------------------------------------

def f1(v, unit=''):
    if v is None:
        return '—'
    if isinstance(v, float) and not v.is_integer():
        return '{:.1f}{}'.format(v, unit)
    return '{}{}'.format(int(v) if isinstance(v, float) else v, unit)


def metres(v):
    return '—' if v is None else '{:.1f} m'.format(v / 1000.0)


def _objectives(m):
    if not m['objectives']:
        return '—'
    text = '{} of {}'.format(m['objectives_touched'], m['objectives'])
    if m['final_touched'] is not None:
        text += ' (final: {})'.format('yes' if m['final_touched'] else 'no')
    return text


def _times(m):
    if not m['objective_times']:
        return '—'
    return ', '.join('{} {} s'.format(x['objective'], math.floor(x['t'] + 0.5)) + ('' if 'succeeded' in (x['result'] or '') else ' ✗')
                     for x in m['objective_times'] if x.get('t') is not None)


ROWS = [
    ('robot', lambda m: m['robot'] or '—'),
    ('mission', lambda m: (m['mission'] or '—') + (' ({})'.format(m['cat']) if m['cat'] else '')),
    ('experiment', lambda m: m['experiment'] + (': ' + m['purpose'] if m['purpose'] else '') if m['experiment'] else '—'),
    ('start', lambda m: (m['start'] or '—').replace('T', ' ')),
    ('code', lambda m: m['code']['commit'] + (' + uncommitted changes' if m['code'].get('dirty') else '')
     if m['code'] and m['code'].get('commit') else '—'),
    ('clock from', lambda m: m['clock'] or '—'),
    ('length', lambda m: f1(m['seconds'], ' s')),
    ('running / paused', lambda m: '—' if m['seconds_running'] is None else
     f1(m['seconds_running'], ' s') + ' / ' + f1(m['seconds_paused'], ' s')),
    ('result', lambda m: m['result'] or '—'),
    ('ended', lambda m: m['end_reason'] or '—'),
    ('objectives touched', _objectives),
    ('objectives at (mission time)', _times),
    ('score', lambda m: f1(m['score'])),
    ('cycles (skipped, dropped)', lambda m: '{} ({}, {})'.format(
        m['cycles'], m['skipped'], m['dropped'] if m['ended_cleanly'] else 'no end record')),
    ('cycle interval mean / max', lambda m: '—' if m['cycle_ms_mean'] is None else
     f1(m['cycle_ms_mean']) + ' / ' + f1(m['cycle_ms_max']) + ' ms'),
    ('error events', lambda m: str(m['error_events'])),
    ('goals started (failed, abandoned)', lambda m: '{} ({}, {})'.format(
        m['goals_started'], m['goals_failed'], m['goals_abandoned'])),
    ('signals (interrupts)', lambda m: str(m['signals'])),
    ('reflexes in control', lambda m: ', '.join('{} {:.1f} s'.format(x['name'], x['seconds'])
                                                for x in m['reflexes']) or 'none'),
    ('escapes', lambda m: '{} ({:.1f} s escaping)'.format(m['escapes'], m['seconds_escaping'])),
    ('estimated path', lambda m: metres(m['estimated_mm'])),
    ('speed while running', lambda m: '—' if m['speed_running'] is None else '{:.2f} m/s'.format(m['speed_running'])),
    ('true path (sim)', lambda m: metres(m['true_mm'])),
    ('estimate off the truth, max / end (sim)', lambda m: '—' if m['pos_error_max'] is None else
     metres(m['pos_error_max']) + ' / ' + metres(m['pos_error_end'])),
    ('bumps (sim)', lambda m: f1(m['bumps'])),
    ('volts at start', lambda m: '—' if m['volts_start'] is None else '{:.2f} V'.format(m['volts_start'])),
    ('volts first / min / last', lambda m: '—' if m['volts_min'] is None else
     '{:.1f} / {:.1f} / {:.1f}'.format(m['volts_first'], m['volts_min'], m['volts_last'])),
    ('marks', lambda m: str(m['marks'])),
    ('verdict (notes)', lambda m: m['note_verdict'] or '—'),
    ('interventions (notes)', lambda m: f1(m['interventions'])),
    ('completed (notes)', lambda m: '—' if m['completed'] is None else 'yes' if m['completed'] else 'no'),
    ('comment (notes)', lambda m: m['comment'] or '—'),
]

MARK = {'ok': '✓', 'warn': '⚠', 'bad': '✗'}


def cell(m, label, fmt):
    value = fmt(m)
    level = m['health'].get(label)
    return value + (' ' + MARK[level[0]] if level else '')


def report(m):
    lines = ['{}  {} {}'.format(m['id'], MARK[m['verdict'][0]], m['verdict'][1])]
    width = max(len(label) for label, _ in ROWS)
    for label, fmt in ROWS:
        lines.append('  {:<{}}  {}'.format(label, width, cell(m, label, fmt)))
    return '\n'.join(lines)


def markdown(ms):
    """One table, the runs as columns: for an experiment's file, or a baseline."""
    esc = lambda s: str(s).replace('|', '\\|')
    lines = ['| | ' + ' | '.join(esc(m['id']) for m in ms) + ' |',
             '|---|' + '---|' * len(ms),
             '| **verdict** | ' + ' | '.join(MARK[m['verdict'][0]] + ' ' + esc(m['verdict'][1]) for m in ms) + ' |']
    for label, fmt in ROWS:
        lines.append('| ' + label + ' | ' + ' | '.join(esc(cell(m, label, fmt)) for m in ms) + ' |')
    return '\n'.join(lines)


def main(argv=None):
    parser = argparse.ArgumentParser(prog='python3 -m autonomy.analyse', description=__doc__.split('\n\n')[0])
    parser.add_argument('paths', nargs='+', help='cycle logs, or folders of them')
    parser.add_argument('--experiment', help="only this experiment's runs")
    out = parser.add_mutually_exclusive_group()
    out.add_argument('--markdown', action='store_true', help='one table, the runs as columns')
    out.add_argument('--json', action='store_true', help='every figure, for scripts')
    args = parser.parse_args(argv)
    runs = runinfo.list_runs(args.paths, args.experiment)
    if not runs:
        print('No cycle logs found.', file=sys.stderr)
        return 1
    ms = []
    for r in runs:
        try:
            ms.append(metrics(load(r['path'])))
        except (OSError, ValueError) as ex:
            print('Skipped {}: {}'.format(r['path'], ex), file=sys.stderr)
    if args.json:
        print(json.dumps(ms, indent=1))
    elif args.markdown:
        print(markdown(ms))
    else:
        print('\n\n'.join(report(m) for m in ms))
    return 0


if __name__ == '__main__':
    sys.exit(main())
