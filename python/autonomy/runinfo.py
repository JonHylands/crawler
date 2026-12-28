"""What each run represents (the design is in Jon's knowledge graph, "Crawler Run Tracking And Video").

Three layers, each holding what it can best know:

1. The log header, stamped by the robot (Controller.start_mission): the run's id, the code version,
   where the clock came from, the current experiment, and the battery at the start.
2. Notes on one run, written straight after it (on the tablet, in the viewer the robot serves) or
   later at a desk: a `<run id>.notes.json` beside the run's `.jsonl`. All optional.
3. One experiment file per question, as Markdown in git (../../experiments/). It points to its runs
   by id; `python3 -m autonomy.runinfo list --experiment X --markdown` makes its table of runs.

The current experiment is set once before a session and carries over to every run until changed:

    python3 -m autonomy.runinfo experiment blocked-walk "Does the escape free a held robot?"
    python3 -m autonomy.runinfo experiment             # show it
    python3 -m autonomy.runinfo experiment --clear
    python3 -m autonomy.runinfo list logs/runs --experiment blocked-walk --markdown

It lives in <log dir>/experiment.json, which the controller reads at each mission start, so it can
be changed while the robot's program runs. (python3 -m crawler --experiment ID --purpose TEXT sets
it too.) Standard library only.
"""

import argparse
import glob
import json
import os
import re
import subprocess
import sys
import time

EXPERIMENT_FILE = 'experiment.json'
DEFAULT_LOG_DIR = 'logs'

# The notes a run can have. Roz's .notes.json keys (../Roz/python/roz/analyse.py) are among them,
# so its notes and the viewer's handling of them carry over.
NOTE_KEYS = {
    'verdict': ('good', 'meh', 'bad'),   # the quick verdict, three buttons
    'completed': bool,                   # did it do what it was meant to
    'interventions': int,                # rescues, nudges, pick-ups
    'expect': str,                       # what should have happened
    'setup': str,                        # ground, power, anything changed on the robot
    'comment': str,                      # what happened (dictated, typed later)
    'test': str, 'floor': str, 'measured_mm': (int, float), 'snags': int, 'stuck': int,
}
NOTE_TEXT_MAX = 4000

_RUN_ID = re.compile(r'^[A-Za-z0-9][A-Za-z0-9_.\-]*$')
_code = None
_clock_set_from = None       # 'phone' or 'gps', once the robot has set the clock itself


# -- stamped in the header ----------------------------------------------------------------

def code_version(path=None):
    """{'commit', 'dirty', 'branch'} for the git checkout holding `path` (default: this package),
    or None (not a checkout, no git). Cached: the code that's running is the code at start-up."""
    global _code
    if path is None and _code is not None:
        return _code or None
    where = os.path.dirname(os.path.abspath(path or __file__))

    def git(*args):
        return subprocess.run(['git', '-C', where] + list(args), capture_output=True, text=True,
                              timeout=5).stdout.strip()
    try:
        commit = git('rev-parse', '--short=10', 'HEAD')
        if not commit:
            result = None
        else:
            dirty = bool(git('status', '--porcelain', '--untracked-files=no'))
            result = {'commit': commit, 'dirty': dirty, 'branch': git('rev-parse', '--abbrev-ref', 'HEAD') or None}
    except (OSError, subprocess.SubprocessError):
        result = None
    if path is None:
        _code = result or {}
    return result


def clock_was_set(source):
    """The robot set the computer's clock itself, from `source` ('phone', 'gps')."""
    global _clock_set_from
    _clock_set_from = source


def clock_source():
    """Where the computer's clock came from: 'ntp' (synchronised over the network), 'unsynced'
    (a Pi with no network and no battery-backed clock can be minutes or days out), what the robot
    set it from ('phone': phoneclock.py; see clock_was_set), or None (can't tell)."""
    try:
        out = subprocess.run(['timedatectl', 'show', '-p', 'NTPSynchronized', '--value'],
                             capture_output=True, text=True, timeout=2).stdout.strip()
    except (OSError, subprocess.SubprocessError):
        return None
    return {'yes': 'ntp', 'no': _clock_set_from or 'unsynced'}.get(out)


# -- the current experiment ---------------------------------------------------------------

def experiment_path(log_dir):
    return os.path.join(log_dir, EXPERIMENT_FILE)


def current_experiment(log_dir):
    """{'id', 'purpose', 'set'} or None."""
    if not log_dir:
        return None
    try:
        with open(experiment_path(log_dir)) as f:
            exp = json.load(f)
    except (OSError, ValueError):
        return None
    if not isinstance(exp, dict) or not isinstance(exp.get('id'), str) or not exp['id']:
        return None
    return {k: exp[k] for k in ('id', 'purpose', 'set') if isinstance(exp.get(k), str)}


def set_experiment(log_dir, ident, purpose=''):
    ident = str(ident).strip()
    if not _RUN_ID.match(ident):
        raise ValueError('an experiment id is letters, digits, "-", "_" and ".": {!r}'.format(ident))
    os.makedirs(log_dir, exist_ok=True)
    exp = {'id': ident, 'purpose': str(purpose).strip(), 'set': time.strftime('%Y-%m-%dT%H:%M:%S')}
    _write_json(experiment_path(log_dir), exp)
    return exp


def clear_experiment(log_dir):
    try:
        os.remove(experiment_path(log_dir))
    except FileNotFoundError:
        pass


# -- notes on one run ---------------------------------------------------------------------

def valid_run_id(run_id):
    return isinstance(run_id, str) and bool(_RUN_ID.match(run_id)) and '..' not in run_id and len(run_id) <= 120


def notes_path(runs_dir, run_id):
    if not valid_run_id(run_id):
        raise ValueError('not a run id: {!r}'.format(run_id))
    return os.path.join(runs_dir, run_id + '.notes.json')


def read_notes(runs_dir, run_id):
    try:
        with open(notes_path(runs_dir, run_id)) as f:
            notes = json.load(f)
        return notes if isinstance(notes, dict) else {}
    except (OSError, ValueError):
        return {}


def clean_notes(updates):
    """Only the known keys, with the right types: (clean, problems). None removes a key."""
    clean, problems = {}, []
    if not isinstance(updates, dict):
        return clean, ['notes must be a JSON object']
    for key, value in updates.items():
        kind = NOTE_KEYS.get(key)
        if kind is None:
            problems.append('unknown key {!r}'.format(key))
        elif value is None or value == '':
            clean[key] = None
        elif isinstance(kind, tuple) and all(isinstance(k, str) for k in kind):
            if value in kind:
                clean[key] = value
            else:
                problems.append('{} must be one of {}'.format(key, ', '.join(kind)))
        elif kind is bool:
            if isinstance(value, bool):
                clean[key] = value
            else:
                problems.append('{} must be true or false'.format(key))
        elif kind is str:
            if isinstance(value, str):
                clean[key] = value[:NOTE_TEXT_MAX]
            else:
                problems.append('{} must be text'.format(key))
        else:
            numeric = kind if isinstance(kind, tuple) else (kind,)
            if isinstance(value, numeric) and not isinstance(value, bool) and value >= 0:
                clean[key] = value
            else:
                problems.append('{} must be a number, 0 or more'.format(key))
    return clean, problems


def write_notes(runs_dir, run_id, updates):
    """Merge `updates` into the run's notes and save them. Returns (notes, problems): nothing is
    saved if there are problems."""
    clean, problems = clean_notes(updates)
    if problems:
        return read_notes(runs_dir, run_id), problems
    notes = read_notes(runs_dir, run_id)
    for key, value in clean.items():
        if value is None:
            notes.pop(key, None)
        else:
            notes[key] = value
    notes['updated'] = time.strftime('%Y-%m-%dT%H:%M:%S')
    os.makedirs(runs_dir, exist_ok=True)
    _write_json(notes_path(runs_dir, run_id), notes)
    return notes, []


def _write_json(path, value):
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(value, f, indent=1)
        f.write('\n')
    os.replace(tmp, path)   # never a half-written file


# -- the runs in a folder -----------------------------------------------------------------

def read_run(path):
    """A run's header, its end record (None if it has none: crashed, or still running) and its
    notes, without reading the cycles in between. None if it isn't a cycle log."""
    try:
        with open(path, 'rb') as f:
            first = f.readline()
            header = json.loads(first)
            f.seek(0, os.SEEK_END)
            size = f.tell()
            f.seek(max(0, size - 65536))
            tail = f.read().splitlines()
    except (OSError, ValueError):
        return None
    if not isinstance(header, dict) or header.get('k', header.get('type')) not in ('run', 'header'):
        return None
    end = None
    for line in reversed(tail):
        try:
            rec = json.loads(line)
        except ValueError:
            continue
        if isinstance(rec, dict) and rec.get('k', rec.get('type')) in ('end', 'footer'):
            end = rec
        break
    run_id = header.get('id') or os.path.basename(path)[:-len('.jsonl')]
    return {'id': run_id, 'path': path, 'header': header, 'end': end,
            'notes': read_notes(os.path.dirname(path), run_id) if valid_run_id(run_id) else {}}


def list_runs(paths, experiment=None):
    """Every cycle log under `paths` (folders or files), oldest first."""
    files = []
    for p in paths:
        files.extend(sorted(glob.glob(os.path.join(p, '*.jsonl'))) if os.path.isdir(p) else [p])
    runs = [r for r in (read_run(f) for f in files) if r is not None]
    if experiment:
        runs = [r for r in runs if (r['header'].get('experiment') or {}).get('id') == experiment]
    return sorted(runs, key=lambda r: (r['header'].get('start') or '', r['id']))


def describe(run):
    """One row: the figures an experiment's table wants."""
    h, end, notes = run['header'], run['end'] or {}, run['notes']
    seconds = (end['ms'] - h['ms']) / 1000.0 if end.get('ms') is not None and h.get('ms') is not None else None
    code = h.get('code') or {}
    if not run['end']:
        result = 'no end record'
    else:
        result = end.get('result') or end.get('reason') or ''
    return {
        'run': run['id'],
        'mission': h.get('mission') or '',
        'where': 'sim' if h.get('sim') else 'robot',
        'length': '{:.0f} s'.format(seconds) if seconds is not None else '',
        'result': result,
        'verdict': notes.get('verdict') or '',
        'interventions': '' if notes.get('interventions') is None else str(notes['interventions']),
        'code': (code.get('commit') or '') + ('+' if code.get('dirty') else ''),
        'comment': (notes.get('comment') or '').replace('\n', ' '),
    }


COLUMNS = ('run', 'mission', 'where', 'length', 'result', 'verdict', 'interventions', 'code', 'comment')


def markdown_table(runs):
    rows = [describe(r) for r in runs]
    lines = ['| ' + ' | '.join(COLUMNS) + ' |', '|' + '---|' * len(COLUMNS)]
    for row in rows:
        lines.append('| ' + ' | '.join(row[c].replace('|', '/') for c in COLUMNS) + ' |')
    return '\n'.join(lines)


def text_table(runs):
    rows = [describe(r) for r in runs]
    widths = {c: max([len(c)] + [len(row[c]) for row in rows]) for c in COLUMNS if c != 'comment'}
    out = ['  '.join(c.ljust(widths[c]) for c in widths) + '  comment']
    for row in rows:
        out.append('  '.join(row[c].ljust(widths[c]) for c in widths) + '  ' + row['comment'][:60])
    return '\n'.join(out)


def main(argv=None):
    parser = argparse.ArgumentParser(prog='python3 -m autonomy.runinfo',
                                     description='The current experiment, and the runs in a log folder.')
    sub = parser.add_subparsers(dest='command', required=True)
    e = sub.add_parser('experiment', help='show or set the experiment new runs belong to')
    e.add_argument('id', nargs='?')
    e.add_argument('purpose', nargs='?', default='')
    e.add_argument('--clear', action='store_true')
    e.add_argument('--log-dir', default=DEFAULT_LOG_DIR)
    ls = sub.add_parser('list', help='the runs in log folders, with their notes')
    ls.add_argument('paths', nargs='*', default=[os.path.join(DEFAULT_LOG_DIR, 'runs')])
    ls.add_argument('--experiment', help='only this experiment\'s runs')
    ls.add_argument('--markdown', action='store_true', help='as a table for an experiment file')
    args = parser.parse_args(argv)
    if args.command == 'experiment':
        if args.clear:
            clear_experiment(args.log_dir)
            print('No current experiment.')
        elif args.id:
            try:
                exp = set_experiment(args.log_dir, args.id, args.purpose)
            except ValueError as ex:
                sys.exit(str(ex))
            print('New runs belong to {}{}'.format(exp['id'], ': ' + exp['purpose'] if exp['purpose'] else ''))
        else:
            exp = current_experiment(args.log_dir)
            print('{}{} (set {})'.format(exp['id'], ': ' + exp['purpose'] if exp.get('purpose') else '', exp.get('set', '?'))
                  if exp else 'No current experiment.')
        return
    runs = list_runs(args.paths, args.experiment)
    if not runs:
        print('No runs.')
        return
    print(markdown_table(runs) if args.markdown else text_table(runs))


if __name__ == '__main__':
    main()
