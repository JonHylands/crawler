"""The deterministic core: estimator, world model, goal engine and reflexes.

`Brain.tick(sensors, mission_time)` is a pure function of what it's given (plus the state it
built from earlier ticks): no clock, no I/O. So a run recorded in the field replays at the
desk with the same decisions (replay.py), and the simulator drives exactly this code.
"""

from .engine import GoalEngine, Context, Intent
from .estimator import PoseEstimator
from .monitors import default_monitors, StuckMonitor
from .subsumption import Arbiter, default_layers
from .world import WorldModel, Snapshot


class Brain:

    def __init__(self, mission, profile, layers=None, monitors=None, start=None):
        self.mission = mission
        self.profile = profile
        self.estimator = PoseEstimator(frame=mission.frame, start=start, start_heading=mission.start_heading)
        self.world = WorldModel()
        self.monitors = list(monitors) if monitors is not None else default_monitors(profile.battery_low)
        self.engine = GoalEngine(mission, profile, self.monitors)
        self.arbiter = Arbiter(layers if layers is not None else default_layers(mission.geofence))
        self.last_t = None
        self.snapshot = None
        self.last_correction = None

    def perceive(self, sensors):
        pose = self.estimator.update(sensors)
        correction = tuple(self.estimator.correction)
        if self.last_correction is not None:
            self.world.shift(correction[0] - self.last_correction[0], correction[1] - self.last_correction[1])
        self.last_correction = correction
        dt = 0.0 if self.last_t is None else sensors.t - self.last_t
        self.last_t = sensors.t
        self.world.update(sensors.t, pose, sensors.detections, self.profile.camera_fov,
                          self.profile.camera_range, dt, self.profile.camera_ahead, self.profile.camera_min_range)
        self.snapshot = Snapshot(sensors.t, pose, self.estimator.local, self.estimator.position_sigma(),
                                 self.estimator.heading_sigma, sensors, list(self.world.objects), self.world)
        return self.snapshot

    def tick(self, sensors, mission_time, run=True):
        """One tick. run False (paused): perceive only, and stop."""
        snapshot = self.perceive(sensors)
        if not run:
            return Intent.stop('paused'), {'paused': True, 'layer': None}
        if self.mission.by_hand:
            return Intent.stop('driven by hand'), {'by_hand': True, 'layer': None}
        out = self.engine.tick(snapshot, mission_time)
        ctx = Context(snapshot, mission_time, self.engine)
        exclusions = self.engine.exclusions() if not out.finished else []
        intent, layer, guard = self.arbiter.decide(ctx, out.intent, exclusions)
        for monitor in self.monitors:
            if isinstance(monitor, StuckMonitor):
                monitor.note_command(intent.speed)
                slip = monitor.take_slip()
                if slip is not None:
                    self.estimator.undo(*slip)
        record = dict(out.record)
        record['layer'] = layer
        if guard:
            record['guard'] = guard
        record['navigator_intent'] = out.intent.to_dict()
        record['final'] = intent.to_dict()
        record['events'] = out.events
        record['finished'] = out.finished
        return intent, record

    @property
    def finished(self):
        return self.engine.finished

    def pose_record(self):
        s = self.snapshot
        return {'pose': s.pose.to_list(), 'local': s.local.to_list(), 'sigma': round(s.position_sigma, 2)}
