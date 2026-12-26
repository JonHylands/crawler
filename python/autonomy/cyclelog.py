"""The cycle log: one record per control tick of a mission run, for the run timeline viewer
(../viewer/timeline.html) and for exact replay (replay.py).

The format is shared by every robot (Roz writes version 1 of it): ../viewer/cycle-log-format.md.
JSON Lines, one file per run: a `run` header, a `c` record per tick, an `ev` record per text log
line, and an `end` record if the run finished cleanly. Distances in the records are millimetres.

The brain is given the sensors as they are logged (rounded: sensors_record, then
sensors_from_record), so replaying a log feeds it exactly what it saw.
"""

import json
import os

from .world import Detection, GPSFix, RangeReading, Sensors

VERSION = 2


class CycleLog:
    """Written in chunks, so the control loop never waits on the disk for long. The header can
    still be filled in (header.update) until complete_header().

    path None: no file. live: a LiveHub (live.py), given every line as it's written (the header
    once it's complete, then the lines that waited for it)."""

    CHUNK = 100

    def __init__(self, path, header, live=None):
        self.path = path
        self.file = None
        if path is not None:
            os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
            self.file = open(path, 'w')
        self.header = dict({'k': 'run', 'version': VERSION}, **header)
        self.header_written = False
        self.live = live
        self.live_started = False
        self.live_waiting = []
        self.pending = []
        self.cycles = 0

    def complete_header(self):
        """The header is final: the live viewers get it now (the file, at the first flush)."""
        if self.live is not None and not self.live_started:
            self.live_started = True
            self.live.publish(json.dumps(self.header, separators=(',', ':')), 'run')
            for line, kind in self.live_waiting:
                self.live.publish(line, kind)
            self.live_waiting = []

    def write(self, record):
        kind = record.get('k')
        if kind == 'c':
            self.cycles += 1
        line = json.dumps(record, separators=(',', ':'))
        if self.live is not None:
            if self.live_started:
                self.live.publish(line, kind)
            else:
                self.live_waiting.append((line, kind))
        if self.file is not None:
            self.pending.append(line)
            if len(self.pending) >= self.CHUNK:
                self.flush()

    def flush(self):
        if self.file is None:
            return
        lines = self.pending
        if not self.header_written:
            lines = [json.dumps(self.header, separators=(',', ':'))] + lines
            self.header_written = True
        if lines:
            self.file.write('\n'.join(lines) + '\n')
            self.file.flush()
        self.pending = []

    def close(self, footer=None):
        self.complete_header()
        if footer is not None:
            self.write(dict({'k': 'end', 'cycles': self.cycles, 'dropped': 0}, **footer))
        self.flush()
        if self.file is not None:
            self.file.close()


# -- the sensors, as logged ------------------------------------------------------------------

RANGE_FIELDS = ('name', 'bearing', 'max_range', 'fov', 'kind', 'ahead')


def range_info(sensors):
    """Each range sensor's fixed details (the header's `range_info`), in metres and degrees."""
    return [{k: getattr(r, k) for k in RANGE_FIELDS} for r in sensors.ranges]


def _mm(metres):
    return None if metres is None else int(round(metres * 1000))


def _r(value, places):
    return None if value is None else round(value, places)


def sensors_record(sensors, info):
    """The tick's readings as the `c` record's sensor fields. `rng` is in the header's range
    order (mm; null: nothing within range); a tick whose ranges don't match the header's
    also carries them all in `rng_x`."""
    names = [i['name'] for i in info]
    rec = {'t': _r(sensors.t, 3), 'mode': sensors.mode, 'yaw': _r(sensors.yaw, 2),
           'pitch': _r(sensors.pitch, 2), 'roll': _r(sensors.roll, 2), 'odo': _r(sensors.odometer, 4),
           'speed': _r(sensors.speed, 3), 'steer': _r(sensors.steering, 3)}
    if range_info(sensors) == info:
        rec['rng'] = [_mm(r.range) for r in sensors.ranges]
    else:
        by_name = {r.name: r for r in sensors.ranges}
        rec['rng'] = [_mm(by_name[n].range) if n in by_name else None for n in names]
        rec['rng_x'] = [dict({k: getattr(r, k) for k in RANGE_FIELDS}, range=_mm(r.range)) for r in sensors.ranges]
    if sensors.detections:
        rec['det'] = [[d.kind, round(d.bearing, 1), _mm(d.range), round(d.confidence, 2)] +
                      ([[round(v, 3) for v in d.box]] if d.box else []) for d in sensors.detections]
    if sensors.gps is not None:
        g = sensors.gps
        rec['gps'] = {'t': _r(g.t, 3), 'lat': round(g.lat, 8), 'lon': round(g.lon, 8), 'sats': g.sats,
                      'quality': g.quality, 'hdop': _r(g.hdop, 2), 'speed': _r(g.speed, 3), 'course': _r(g.course, 1)}
    if sensors.voltage is not None:
        rec['volts'] = round(sensors.voltage, 2)
    return rec


def sensors_from_record(rec, info):
    if 'rng_x' in rec:
        ranges = [RangeReading(**{k: x[k] for k in RANGE_FIELDS},
                               range=None if x['range'] is None else x['range'] / 1000) for x in rec['rng_x']]
    else:
        ranges = [RangeReading(range=None if v is None else v / 1000, **i) for i, v in zip(info, rec.get('rng', []))]
    detections = [Detection(kind, bearing, rng / 1000, *rest) for kind, bearing, rng, *rest in rec.get('det', [])]
    gps = GPSFix(**rec['gps']) if rec.get('gps') else None
    return Sensors(t=rec['t'], mode=rec['mode'], yaw=rec['yaw'], pitch=rec['pitch'], roll=rec['roll'],
                   odometer=rec['odo'], speed=rec['speed'], ranges=ranges, detections=detections, gps=gps,
                   voltage=rec.get('volts'), steering=rec['steer'])


# -- what the viewer shows, when the robot doesn't say ----------------------------------------

def default_range_lanes(info, profile):
    """The timeline's range lanes: each the nearest of a group of range sensors (mm), with the
    profile's thresholds marked. Depth sectors go in three lanes (left, ahead, right)."""
    lanes = []
    by_kind = {}
    for i in info:
        by_kind.setdefault(i['kind'], []).append(i)
    for kind, items in by_kind.items():
        if kind == 'depth':
            groups = [('depth L', [i for i in items if i['bearing'] < -8]),
                      ('depth ahead', [i for i in items if -8 <= i['bearing'] <= 8]),
                      ('depth R', [i for i in items if i['bearing'] > 8])]
            marks = [int(profile.slow_range * 1000)]
        elif kind == 'bumper':
            groups = [(i['name'], [i]) for i in items]
            marks = [int(profile.stop_range * 1000)]
        else:
            front = [i for i in items if abs(i['bearing']) <= 90]
            back = [i for i in items if abs(i['bearing']) > 90]
            groups = [(i['name'], [i]) for i in front] + ([('rear', back)] if back else [])
            marks = [int(profile.rear_stop_range * 1000)]
        for title, group in groups:
            if group:
                lanes.append({'title': title, 'of': [g['name'] for g in group],
                              'hi': int(max(g['max_range'] for g in group) * 1000), 'marks': marks})
    return lanes


def default_lanes(profile, by_hand=False):
    """The timeline's other signal lanes: a key of the `c` record, its scale and title."""
    top = by_hand and profile.top_speed or round(profile.cruise_speed * 1.3, 1)
    lanes = [
        {'key': 'speed', 'title': 'speed m/s', 'lo': -top if by_hand else -0.5, 'hi': top, 'zero': True},
        {'key': 'spd', 'title': 'cmd m/s', 'lo': -0.5, 'hi': top, 'zero': True},
        {'key': 'steer', 'title': 'steer', 'lo': -1, 'hi': 1, 'zero': True, 'places': 2},
        {'key': 'heading', 'title': 'heading °', 'lo': 0, 'hi': 360, 'circ': True},
        {'key': 'pitch', 'title': 'pitch °', 'lo': -35, 'hi': 35, 'zero': True},
        {'key': 'roll', 'title': 'roll °', 'lo': -35, 'hi': 35, 'zero': True},
        {'key': 'sigma', 'title': 'σ mm', 'lo': 0, 'hi': 3000},
    ]
    return [lane for lane in lanes if not (by_hand and lane['key'] == 'spd')]     # nothing's commanded


def default_body(profile):
    """The robot from above, for the map: a box `length` long and `width` wide, its front
    `front` ahead of the pose's point (mm)."""
    return {'kind': 'box', 'length': int(profile.length * 1000), 'width': int(profile.width * 1000),
            'front': int(profile.front_offset * 1000)}


def engine_event_text(event):
    """A goal engine event as a line of text (the text log's and the cycle log's)."""
    kind, goal, reason = event['event'], event.get('goal', ''), event.get('reason', '')
    if kind == 'push':
        text = 'Start {}'.format(goal)
    elif kind == 'pop':
        text = '{} {}'.format(str(event.get('status', 'done')).capitalize(), goal)
    elif kind == 'signal':
        text = 'Signal {}'.format(event.get('condition', ''))
    elif kind == 'mission_start':
        return 'Mission start: {}'.format(reason)
    elif kind == 'mission_end':
        text = 'Mission {}'.format(event.get('status', 'ended'))
    else:
        text = '{} {}'.format(kind, goal)
    return (text.strip() + (': ' + reason if reason else '')).strip()
