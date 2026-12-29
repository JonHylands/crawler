"""The controller: runs a robot's Platform, its missions and the URC, on a fixed tick.

Each tick:
  1. read the platform's Sensors;
  2. handle the URC's packets (only the controlling URC's: control.py);
  3. if a mission is running: Brain.tick (estimator, world model, goal engine, reflexes);
  4. send the Intent to the platform, which turns it into actuator commands;
  5. log the tick (cycle log: cyclelog.py), and send telemetry to the URC every TELEMETRY_S.

Mission time only advances while the mission isn't paused ("safety stops cost nothing":
RoboMagellan subtracts paused time), so budgets and the mission clock freeze in a pause.
"""

import os
import time

from . import cyclelog
from . import log as text_log
from . import runinfo
from .battery import CRITICAL, LOW, BatteryWatch, IdleWatch
from .brain import Brain
from .control import URCControl
from .engine import Intent
from .log import log
from .notify import Notifier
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


class Controller:

    TICK_S = 0.05                 # 20 Hz: the platform's STM32 runs its own 50 Hz loop below this
    TELEMETRY_S = 0.2
    # A running mission pauses when the controlling URC goes this long unheard, if it says HELLO
    # (every 2 s). Crawler's STM32 does the same for the handheld, but a web URC's packets never
    # reach the board: this is the only link check a phone gets. The pause holds until the URC
    # says go again.
    LINK_S = 6.0
    IDLE_VOLTS_S = 2.0            # with no mission, tell the URC the battery's volts this often...
    VOLTS_LOG_S = 600.0           # ...and the text log this often, so a pack running down leaves a record

    def __init__(self, platform, catalog, clock=time.monotonic, log_dir=None, layers=None,
                 monitors=None, check_packets=False, sleep=time.sleep, live=None, notifier=None):
        self.platform = platform
        self.profile = platform.profile
        self.catalog = catalog
        self.clock = clock
        self.sleep = sleep
        self.log_dir = log_dir
        self.layers_factory = layers
        self.monitors_factory = monitors
        self.check_packets = check_packets
        self.control = URCControl(self.send, on_handover=self.handover, clock=clock)
        self.hello_from = set()            # the URCs that say HELLO: only they get the link check
        self.brain = None
        self.mission_name = None
        self.paused = True
        self.mission_time = 0.0
        self.last_tick = None
        self.next_telemetry = 0.0
        self.cycle_log = None
        self.live = live                   # a live.LiveHub: viewers follow the run as it's logged
        self.listening = False             # to the text log (its lines become the log's events)
        if live is not None:
            text_log.add_listener(self.log_event)
            self.listening = True
        self.range_info = None             # this mission's range sensors (the cycle log's header)
        self.mission_ticks = 0
        self.remote_heard = True           # a by-hand mission: is the person's remote control heard?
        self.last_record = None
        self.finished_result = None
        self.shutdown_requested = False
        self.packet_problems = []
        self.ticks = 0
        self.battery = BatteryWatch(self.profile.battery_low, self.profile.battery_critical)
        self.idle = IdleWatch(self.profile.idle_reminder)
        self.notifier = notifier or Notifier()     # the owner's phone (none: says nothing)
        self.next_idle_volts = 0.0
        self.next_volts_log = 0.0
        self.was_running = False          # on the last tick: whether this one is setting off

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

    def check_link(self, now):
        """Pause a running mission whose URC has gone quiet (LINK_S). Not a by-hand one: the person
        driving has the remote, and a phone in a pocket goes to sleep."""
        urc = self.control.controller
        if self.brain is None or self.paused or urc not in self.hello_from or self.brain.mission.by_hand:
            return
        quiet = now - self.control.heard.get(urc, now)
        if quiet <= self.LINK_S:
            return
        log('URC {} not heard for {:.1f} s: paused until it says go'.format(self.control.name(urc), quiet), 'URC')
        self.paused = True
        if hasattr(self.platform, 'mission_event'):     # Crawler: a web URC's state goes to the board
            self.platform.mission_event({'type': 'MISSION-STATUS', 'paused': True, 'urc': urc})

    def check_platform(self):
        """Pause a running mission the platform can't carry out, and don't set off (or carry on after a
        pause) if it isn't ready. Not a by-hand one: it only watches."""
        if self.brain is None or self.paused or self.brain.mission.by_hand:
            self.was_running = False
            return
        why = self.platform.trouble() or (None if self.was_running else self.platform.not_ready())
        if why:
            log('{}: paused until the URC says go'.format(why), 'Mission')
            self.paused = True
            self.platform.hold()
        self.was_running = not self.paused

    def handover(self, old, new):
        if old is not None and self.brain is not None:
            log('Control handed over during a mission: ending it', 'URC')
            self.end_mission('control handed over')

    def handle_packet(self, packet):
        if packet.get('type') == 'HELLO' and isinstance(packet.get('urc'), str):
            self.hello_from.add(packet['urc'])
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
            self.shut_down('shutdown')

    def shut_down(self, reason):
        """End the mission and stop the loop; the robot's program then halts its computer."""
        self.end_mission(reason)
        self.shutdown_requested = True
        self.send({'type': 'shutdown', 's': 20})

    # -- the battery --

    def check_idle(self, now, sensors):
        """Every tick: has it been forgotten? A mission that has finished, or is paused, may stay open
        long after everyone has gone in, and so may a by-hand one, so those don't count as busy. A
        URC in use does, and so does anything that turns the wheels."""
        running = (self.brain is not None and not self.paused and not self.brain.finished
                   and not self.brain.mission.by_hand)
        idle = self.idle.update(now, running or self.control.controller_present(), sensors.odometer)
        if idle is None:
            return
        text = 'Still on, and idle for {:.0f} minutes'.format(idle / 60.0)
        if sensors.voltage:
            text += ': {:.1f} V'.format(sensors.voltage)
        log(text, 'Battery')
        self.notifier.send(self.profile.name.capitalize(), text)

    def check_battery(self, now, volts):
        """Every tick, mission or not (battery.py)."""
        if not volts:
            return
        state = self.battery.update(now, volts)
        name = self.profile.name.capitalize()
        if state == LOW:
            text = 'Battery low: {:.1f} V'.format(volts)
            log(text, 'Battery')
            self.notifier.send(name, text + '. Switch it off, or charge it.')
        elif state == CRITICAL:
            text = 'Battery nearly flat: {:.1f} V'.format(volts)
            log(text + ', shutting down', 'Battery')
            self.notifier.send(name, text + '. Shutting down. Turn off its main switch: it still draws a little.', urgent=True)
            if self.brain is not None and not self.brain.mission.by_hand:
                self.platform.hold()          # (driven by hand, the person keeps their remote)
            self.shut_down('battery nearly flat')
            return
        if self.brain is not None:
            return                        # (a mission's telemetry and log have the volts)
        if now >= self.next_volts_log:
            self.next_volts_log = now + self.VOLTS_LOG_S
            log('{:.1f} V'.format(volts), 'Battery')
        if now >= self.next_idle_volts and self.control.controller_present():
            # Not telemetry: to a URC that means a mission is running.
            self.next_idle_volts = now + self.IDLE_VOLTS_S
            self.send({'type': 'sensors', 'rv': round(volts, 1)})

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
        self.range_info = None
        self.mission_ticks = 0
        if self.log_dir or self.live is not None:
            stamp = time.strftime('%Y-%m-%d_%H-%M-%S')
            run_id = '{}_{}'.format(stamp, ''.join(ch if ch.isalnum() or ch in '-_.' else '-' for ch in name))
            path = None
            if self.log_dir:
                base, n = run_id, 1
                while os.path.exists(os.path.join(self.log_dir, 'runs', run_id + '.jsonl')):
                    n += 1                          # two runs in one second: never overwrite one
                    run_id = '{}-{}'.format(base, n)
                path = os.path.join(self.log_dir, 'runs', run_id + '.jsonl')
            header = {'robot': self.profile.name, 'id': run_id, 'start': time.strftime('%Y-%m-%dT%H:%M:%S'), 'ms': self.ms(),
                      'wall_ms': int(time.time() * 1000), 'mission': name, 'cat': entry.get('cat') or cat, 'summary': mission.summary(),
                      'definition': entry.get('definition'), 'profile': vars(self.profile),
                      'cycle_ms': int(round(self.TICK_S * 1000)), 'frame': 'enu',
                      'body': cyclelog.default_body(self.profile), 'lanes': cyclelog.default_lanes(self.profile, mission.by_hand) + self.platform.log_lanes()}
            header.update(self.platform.log_header())
            header.update(self.run_info(header))
            self.cycle_log = cyclelog.CycleLog(path, header, live=self.live)
            if not self.listening:
                text_log.add_listener(self.log_event)
        log('Mission {} started (paused)'.format(name), 'Mission')
        if self.log_dir and mission.record:
            self.platform.start_recording(os.path.join(self.log_dir, 'videos', run_id), run_id)
        return True

    def run_info(self, header):
        """What this run represents, stamped in its header (runinfo.py): the code version, where
        the clock came from, and the current experiment. The platform may have said already."""
        info = {}
        code = runinfo.code_version()
        if code:
            info['code'] = code
        if 'clock' not in header:
            info['clock'] = 'sim' if header.get('sim') else runinfo.clock_source()
        experiment = runinfo.current_experiment(self.log_dir)
        if experiment:
            info['experiment'] = experiment
        return info

    def ms(self):
        """The cycle log's clock: milliseconds of the controller's clock (on the robot, the
        monotonic clock the text log's millis field uses, so the two line up)."""
        return int(round(self.clock() * 1000))

    def log_event(self, owner, message):
        record = {'k': 'ev', 'ms': self.ms(), 'src': owner, 'msg': message}
        if self.cycle_log is not None:
            self.cycle_log.write(record)
        elif self.live is not None:
            self.live.outside(record)

    def end_mission(self, reason):
        if self.brain is None:
            return
        log('Mission {} ended: {}'.format(self.mission_name, reason), 'Mission')
        self.platform.stop_recording()
        if self.cycle_log is not None:
            if not self.listening:
                text_log.remove_listener(self.log_event)
            self.cycle_log.close({'ms': self.ms(), 'reason': reason,
                                  'result': None if self.brain.engine.result is None else str(self.brain.engine.result),
                                  'summary': self.brain.mission.summary(), 'world': self.brain.world.summary()})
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
        if self.live is not None:
            for text in self.live.take_marks():   # marks from the viewer: logged on this thread
                log(text or 'look here', 'Mark')
        for packet in self.platform.urc_packets():
            if isinstance(packet, dict):
                self.handle_packet(packet)
        self.check_link(now)
        self.check_platform()
        self.check_battery(now, sensors.voltage)
        self.check_idle(now, sensors)
        if self.brain is None:
            self.platform.command(Intent.stop('no mission'), sensors)
            return None
        running = not self.paused and not self.brain.finished
        if running:
            self.mission_time += dt
        # The brain sees the sensors as they're logged, so a replay gives it exactly the same.
        if self.range_info is None:
            self.range_info = cyclelog.range_info(sensors)
            if self.cycle_log is not None:
                self.cycle_log.header.update(self.range_header())
                if sensors.voltage is not None:
                    self.cycle_log.header['volts_start'] = round(sensors.voltage, 2)
                self.cycle_log.complete_header()
        readings = cyclelog.sensors_record(sensors, self.range_info)
        sensors = cyclelog.sensors_from_record(readings, self.range_info)
        intent, record = self.brain.tick(sensors, self.mission_time, run=running)
        if running and self.brain.mission.by_hand:
            self.remote_heard = self.platform.drive_by_hand()
        self.platform.command(intent, sensors, self.brain.snapshot.pose.heading)
        self.last_record = record
        self.ticks += 1
        if self.cycle_log is not None:
            self.cycle_log.write(self.cycle_record(readings, running, record))
        self.mission_ticks += 1
        for event in record.get('events', []):
            log(cyclelog.engine_event_text(event), 'Engine')
        if record.get('finished') and self.finished_result is None:
            self.finished_result = self.brain.engine.result
            log('Mission finished: {}'.format(self.finished_result), 'Mission')
        if now >= self.next_telemetry:
            self.next_telemetry = now + self.TELEMETRY_S
            self.send(self.telemetry(sensors, record))
        return record

    def range_header(self):
        info = self.range_info
        lanes = self.platform.log_range_lanes(info)
        return {'ranges': [i['name'] for i in info], 'range_info': info,
                'range_lanes': lanes if lanes is not None else cyclelog.default_range_lanes(info, self.profile)}

    def target(self):
        """The mission's current target: (name, [x, y] in the estimate's frame) or (None, None)."""
        mission = self.brain.mission
        if mission.current is None:
            return None, None
        return mission.current.name, list(self.brain.snapshot.world.corrected(mission.current.x, mission.current.y))

    def cycle_record(self, readings, running, record):
        s = self.brain.snapshot
        stack = record.get('stack') or []
        top = stack[-1] if stack else None
        nav = ('Paused' if record.get('paused') else 'By hand' if record.get('by_hand') else 'Finished' if record.get('finished') else
               top['name'] + (' (' + top['phase'] + ')' if top.get('phase') else '') if top else 'Idle')
        layer = record.get('layer')
        final = record.get('final') or {}
        c = {'k': 'c', 'ms': self.ms(), 'n': self.mission_ticks, 'mt': round(self.mission_time, 3), 'run': running,
             'nav': nav, 'dec': layer if layer not in (None, 'navigator') else None,
             'spd': final.get('speed', 0.0), 'hdg': final.get('heading'), 'why': final.get('reason'),
             'heading': round(s.pose.heading, 1), 'pos': [int(round(s.pose.x * 1000)), int(round(s.pose.y * 1000))],
             'local': [int(round(s.local.x * 1000)), int(round(s.local.y * 1000))],
             'sigma': int(round(s.position_sigma * 1000))}
        name, pos = self.target()
        if name is not None:
            c['tgt'] = name
            c['tgt_pos'] = [int(round(pos[0] * 1000)), int(round(pos[1] * 1000))]
        c.update(readings)
        c.update(self.platform.log_cycle())
        c['out'] = record
        return c

    def telemetry(self, sensors, record):
        """The generic run screen's keys (urc_protocol.schema.json: telemetry)."""
        s = self.brain.snapshot
        u = self.profile.telemetry_units
        t = {'heading': round(s.pose.heading, 1), 'pos': [round(s.pose.x * u, 2), round(s.pose.y * u, 2)]}
        stack = record.get('stack') or []
        name, pos = self.target()
        if name is not None:
            t['t_pos'] = [round(pos[0] * u, 2), round(pos[1] * u, 2)]
            t['t_name'] = name
        else:
            t['t_name'] = ''
        top = stack[-1] if stack else None
        t['nav'] = (top.get('nav') or top.get('phase') or '')[:20] if top else ''
        layer = record.get('layer')
        t['state'] = ('PAUSED' if record.get('paused') else
                      ('BY HAND' if self.remote_heard else 'NO RC SIGNAL') if record.get('by_hand') else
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
