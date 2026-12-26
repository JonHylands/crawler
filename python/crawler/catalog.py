"""Crawler's missions, as the URC sees them (MISSION-CATEGORIES, MISSION-LIST).

Every file in missions/ (and in ~/crawler-missions, if it exists) is one mission: course files
(robomagellan, waypoints) under Courses, out-and-back under Normal, drive tests under Tests. A
mission with "sim_only": true (a test written for a sim world) is only offered in the sim, under
Sim tests: on the robot it isn't listed at all.
"""

import glob
import json
import os

from autonomy.controller import Catalog
from autonomy.missions import mission_from_dict

MISSION_DIRS = [os.path.join(os.path.dirname(os.path.abspath(__file__)), 'missions'),
                os.path.expanduser('~/crawler-missions')]

CATEGORIES = [
    ('Courses', '#FF9800', 'RoboMagellan courses and waypoint loops: start paused, tap to go.',
     ('robomagellan', 'waypoints')),
    ('Normal', '#FFB74D', 'Out and back: drive to a place and come home.', ('out-and-back',)),
    ('Tests', '#26A69A', 'Drive tests, and recording RC driving.', ('drive', 'touch-ahead', 'by-hand')),
]
SIM_CATEGORY = ('Sim tests', '#90A4AE', 'Tests written for a sim world: not offered on the robot.')

DESCRIPTIONS = {
    'robomagellan': '{n} cones ({bonus} bonus). Finishes first, takes bonuses while the time allows.',
    'waypoints': 'Drives to {n} waypoints in turn.',
    'out-and-back': 'Drives to {dest}, waits, and comes home.',
    'by-hand': 'You drive by RC, and it logs everything. Tap to go; pause stops the robot.',
    'touch-ahead': 'Drives to the cone it can see ahead, touches it, backs off and stops. One try.',
    'drive': 'Drives straight {dist} m, for calibrating the encoder and steering trim.',
}


def mission_files(dirs=MISSION_DIRS):
    files = []
    for d in dirs:
        files.extend(sorted(glob.glob(os.path.join(d, '*.json'))))
    return files


def load_definitions(dirs=MISSION_DIRS):
    defs = []
    for path in mission_files(dirs):
        with open(path) as f:
            d = json.load(f)
        d['_file'] = path
        defs.append(d)
    return defs


def describe(d):
    points = d.get('cones') or d.get('waypoints') or []
    return DESCRIPTIONS[d['type']].format(
        n=len(points), bonus=sum(1 for c in points if c.get('role', 'bonus') == 'bonus'),
        dest=(d.get('destination') or {}).get('name', 'the destination'), dist=d.get('distance', 5))


def make_catalog(dirs=MISSION_DIRS, sim=False):
    """The missions on offer. `sim`: the simulator, which also offers the sim-only ones."""
    defs = load_definitions(dirs)
    entry = lambda d: {'name': d['name'], 'desc': describe(d), 'screen': 'telemetry',
                       'make': (lambda d=d: mission_from_dict(d)), 'definition': d}
    groups = [(name, accent, desc, [d for d in defs if d['type'] in types and not d.get('sim_only')])
              for name, accent, desc, types in CATEGORIES]
    if sim:
        groups.append(SIM_CATEGORY + ([d for d in defs if d.get('sim_only')],))
    return Catalog([{'name': name, 'accent': accent.lstrip('#'), 'desc': desc, 'missions': [entry(d) for d in ds]}
                    for name, accent, desc, ds in groups if ds])
