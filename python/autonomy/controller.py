"""The controller: runs a robot's Platform, its missions and the URC, on a fixed tick.

Each tick:
  1. read the platform's Sensors;
  2. handle the URC's packets (only the controlling URC's: control.py);
  3. if a mission is running: Brain.tick (estimator, world model, goal engine, reflexes);
  4. send the Intent to the platform, which turns it into actuator commands;
  5. log the tick (cycle log), and send telemetry to the URC every TELEMETRY_S.

Mission time only advances while the mission isn't paused ("safety stops cost nothing":
RoboMagellan subtracts paused time), so budgets and the mission clock freeze in a pause.
"""

import json
import os
import time

from .brain import Brain
from .control import URCControl
from .engine import Intent
from .log import log
from . import urc_protocol


class Catalog:
    """The missions a robot offers the URC, by category.

    categories: [{"name", "accent", "desc", "missions": [{"name", "desc", "make": () -> Mission,
                                                          optional "screen"}]}]"""

    def __init__(self, categories):
        self.categories = categories

    def find(self, name, cat=None):
        for c in self.categories:
            if cat is not None and c['name'] != cat:
                continue
            for m in c['missions']:
                if m['name'] == name:
                    return m
        return None

    def categories_packet(self):
        return {'type': 'categories', 'list': [
            {'name': c['name'], 'accent': c['accent'], 'count': len(c['missions']), 'desc': c['desc']}
            for c in self.categories]}

    def missions_packet(self, cat):
        for c in self.categories:
            if c['name'] == cat:
                return {'type': 'missions', 'cat': cat, 'list': [
                    {k: m[k] for k in ('name', 'desc', 'screen', 'steps') if k in m} for m in c['missions']]}
        return {'type': 'missions', 'cat': cat or '', 'list': []}


class CycleLog:
    """One JSON object per line: a header, then a record per tick and per event.
    Written in chunks so the control loop never waits on the disk for long."""

    def __init__(self, path, header):
        self.path = path
        os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
        self.file = open(path, 'w')
        self.pending = []
        self.write(dict({'type': 'header'}, **header))

    def write(self, record):
        self.pending.append(json.dumps(record, separators=(',', ':')))
        if len(self.pending) >= 100:
            self.flush()

    def flush(self):
        if self.pending:
            self.file.write('\n'.join(self.pending) + '\n')
            self.pending = []
            self.file.flush()

    def close(self, footer=None):
        if footer:
            self.write(dict({'type': 'footer'}, **footer))
        self.flush()
        self.file.close()


class Controller:

    TICK_S = 0.05                 # 20 Hz: the platform's STM32 runs its own 50 Hz loop below this
    TELEMETRY_S = 0.2

    def __init__(self, platform, catalog, clock=time.monotonic, log_dir=None, layers=None,
                 monitors=None, check_packets=False, sleep=time.sleep):
        self.platform = platform
        self.profile = platform.profile
        self.catalog = catalog
        self.clock = clock
        self.sleep = sleep
        self.log_dir = log_dir
        self.layers_factory = layers
        self.monitors_factory = monitors
        self.check_packets = check_packets
        self.control = URCControl(self.send, on_handover=self.handover)
        self.brain = None
        self.mission_name = None
        self.paused = True
        self.mission_time = 0.0
        self.last_tick = None
        self.next_telemetry = 0.0
        self.cycle_log = None
        self.last_record = None
        self.finished_result = None
        self.shutdown_requested = False
        self.packet_problems = []
        self.ticks = 0

    # -- the URC --

    def send(self, packet):
        if 'to' not in packet and self.control.controller is not None:
            packet = dict({'to': self.control.controller}, **packet)
        if self.check_packets:
            problems = urc_protocol.check(packet, 'to_urc')
            if problems:
                self.packet_problems.append((packet, problems))
                log('Packet off-protocol: {} {}'.format(packet, problems), 'URC')
        self.platform.send_urc(packet)

    def handover(self, old, new):
        if old is not None and self.brain is not None:
            log('Control handed over during a mission: ending it', 'URC')
            self.end_mission('control handed over')

    def handle_packet(self, packet):
        if not self.control.admit(packet):
            return
        kind = packet.get('type')
        if kind in ('MISSION-STARTED', 'MISSION-STATUS', 'MISSION-ENDED', 'SHUTDOWN') and hasattr(self.platform, 'mission_event'):
            self.platform.mission_event(packet)
        if kind == 'MISSION-CATEGORIES':
            self.send(self.catalog.categories_packet())
        elif kind == 'MISSION-LIST':
            self.send(self.catalog.missions_packet(packet.get('cat')))
        elif kind == 'MISSION-STARTED':
            self.start_mission(packet.get('mission_name'), packet.get('cat'))
        elif kind == 'MISSION-STATUS':
            paused = bool(packet.get('paused', True))
            if paused != self.paused:      # a URC repeats "paused" while paused: log changes only
                log('Mission {}'.format('paused' if paused else 'running'), 'URC')
            self.paused = paused
        elif kind == 'MISSION-ENDED':
            self.end_mission('ended from the URC')
        elif kind == 'SENSORS-START' and self.brain is not None:
            self.send({'type': 'busy', 'mission': self.mission_name or ''})
        elif kind == 'SHUTDOWN':
            self.end_mission('shutdown')
            self.shutdown_requested = True
            self.send({'type': 'shutdown', 's': 20})

    # -- missions --

    def start_mission(self, name, cat=None):
        entry = self.catalog.find(name, cat) or self.catalog.find(name)
        if entry is None:
            log('No mission {!r}'.format(name), 'Mission')
            return False
        if self.brain is not None:
            self.end_mission('another mission started')
        mission = entry['make']()
        layers = self.layers_factory(mission) if self.layers_factory else None
        monitors = self.monitors_factory() if self.monitors_factory else None
        self.brain = Brain(mission, self.profile, layers=layers, monitors=monitors)
        self.mission_name = name
        self.paused = True
        self.mission_time = 0.0
        self.finished_result = None
        log('Mission {} started (paused)'.format(name), 'Mission')
        if self.log_dir:
            stamp = time.strftime('%Y-%m-%d_%H-%M-%S')
            path = os.path.join(self.log_dir, 'runs', '{}_{}.jsonl'.format(stamp, name.replace(' ', '-')))
            self.cycle_log = CycleLog(path, {'robot': self.profile.name, 'mission': mission.summary(),
                                             'definition': entry.get('definition'),
                                             'profile': vars(self.profile), 'tick_s': self.TICK_S})
        return True

    def end_mission(self, reason):
        if self.brain is None:
            return
        log('Mission {} ended: {}'.format(self.mission_name, reason), 'Mission')
        if self.cycle_log is not None:
            self.cycle_log.close({'reason': reason, 'result': str(self.brain.engine.result),
                                  'mission': self.brain.mission.summary(), 'world': self.brain.world.summary()})
            self.cycle_log = None
        self.brain = None
        self.paused = True
        self.platform.stop()

    # -- the tick --

    def tick(self):
        now = self.clock()
        dt = 0.0 if self.last_tick is None else now - self.last_tick
        self.last_tick = now
        sensors = self.platform.read()
        for packet in self.platform.urc_packets():
            if isinstance(packet, dict):
                self.handle_packet(packet)
        if self.brain is None:
            self.platform.command(Intent.stop('no mission'), sensors)
            return None
        running = not self.paused and not self.brain.finished
        if running:
            self.mission_time += dt
        intent, record = self.brain.tick(sensors, self.mission_time, run=running)
        self.platform.command(intent, sensors, self.brain.snapshot.pose.heading)
        self.last_record = record
        self.ticks += 1
        if self.cycle_log is not None:
            self.cycle_log.write({'type': 'tick', 't': round(sensors.t, 3), 'mt': round(self.mission_time, 3),
                                  'run': running, 'sensors': sensors.to_dict(),
                                  'pose': self.brain.pose_record(), 'out': record})
        for event in record.get('events', []):
            log('{} {} {}'.format(event['event'], event.get('goal', ''), event.get('reason', '')).strip(), 'Engine')
        if record.get('finished') and self.finished_result is None:
            self.finished_result = self.brain.engine.result
            log('Mission finished: {}'.format(self.finished_result), 'Mission')
        if now >= self.next_telemetry:
            self.next_telemetry = now + self.TELEMETRY_S
            self.send(self.telemetry(sensors, record))
        return record

    def telemetry(self, sensors, record):
        """The generic run screen's keys (urc_protocol.schema.json: telemetry)."""
        s = self.brain.snapshot
        u = self.profile.telemetry_units
        t = {'heading': round(s.pose.heading, 1), 'pos': [round(s.pose.x * u, 2), round(s.pose.y * u, 2)]}
        stack = record.get('stack') or []
        mission = self.brain.mission
        if mission.current is not None:
            cx, cy = s.world.corrected(mission.current.x, mission.current.y)
            t['t_pos'] = [round(cx * u, 2), round(cy * u, 2)]
            t['t_name'] = mission.current.name
        else:
            t['t_name'] = ''
        top = stack[-1] if stack else None
        t['nav'] = (top.get('nav') or top.get('phase') or '')[:20] if top else ''
        layer = record.get('layer')
        t['state'] = ('PAUSED' if record.get('paused') else
                      'DONE' if record.get('finished') else
                      layer.upper() if layer and layer != 'navigator' else
                      (top['name'] if top else 'IDLE'))[:24]
        t['obstacle'] = 1 if layer in ('bumper', 'close avoid', 'far avoid') else 0
        fix = self.brain.estimator.last_fix
        if fix is not None:
            t['gps_sc'] = int(fix.sats)
            t['gps_sf'] = int(fix.quality)
        if sensors.voltage:
            t['rv'] = round(sensors.voltage, 1)
        return t

    def run(self, until=None):
        """The real-time loop (until() -> True stops it)."""
        next_tick = self.clock()
        try:
            while not self.shutdown_requested and not (until and until()):
                self.tick()
                next_tick += self.TICK_S
                delay = next_tick - self.clock()
                if delay > 0:
                    self.sleep(delay)
                else:
                    next_tick = self.clock()   # fell behind: don't try to catch up
        finally:
            self.end_mission('controller stopped')
            self.platform.stop()
