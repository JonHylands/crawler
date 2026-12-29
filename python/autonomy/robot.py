"""What the shared layers need from a robot: its profile, and a platform to read and drive.

The shared layers (engine, goals, navigators, subsumption, missions) know nothing about a
particular robot. A robot package (crawler/, later roz/) supplies:

- a `RobotProfile`: sizes and speeds the goals plan with;
- a `Platform`: reads `Sensors` each tick, takes an `Intent` (heading and speed), and turns it
  into actuator commands through its own motion model (Ackermann and ESC, or a gait);
- its missions (`catalog`), for the URC.
"""

from dataclasses import dataclass
from typing import Optional


@dataclass
class RobotProfile:
    name: str = 'ROBOT'
    length: float = 0.5               # m, bumper to bumper
    width: float = 0.3
    front_offset: float = 0.25        # m from the pose's point (the estimator's) to the bumper
    turn_radius: float = 0.0          # m, smallest turning circle radius; 0: turns in place
    cruise_speed: float = 0.8         # m/s
    search_speed: float = 0.5
    approach_speed: float = 0.35
    touch_speed: float = 0.12
    reverse_speed: float = 0.3
    arrive_radius: float = 1.0        # m: close enough to a waypoint
    camera_ahead: float = 0.0         # m from the pose's point to the camera (detections are from it)
    camera_min_range: float = 0.4     # m: closer than this the detector can't see an object
    object_radius: float = 0.2        # m: a cone at bumper height, for excluding it from avoidance
    camera_fov: float = 70.0          # degrees
    camera_range: float = 8.0         # m, how far the object detector is useful
    touch_range: Optional[float] = 0.04     # m: the bumper sensor reads this or less on contact. None: it can't tell
    touch_from: Optional[float] = None      # m: instead, measure the gap this far off and drive it by odometer
    touch_press: float = 0.01               # m: ...and this much further, to be sure of touching
    touch_close_speed: Optional[float] = None   # m/s for that last part (None: touch_speed)
    motor_stalls: bool = True               # against something solid the wheels stop (False: they spin)
    bumper_min_range: float = 0.0           # m: the bumper sensor can't measure gaps smaller than this
    slow_range: float = 1.5           # m: avoid obstacles closer than this ahead
    stop_range: float = 0.15          # m: closer than this ahead, stop and back up
    rear_stop_range: float = 0.25     # m: reversing, stop closer than this behind
    stall_seconds: float = 2.5        # commanded to move, no movement for this long: stuck
    max_climb: Optional[float] = None       # degrees nose up or down it may drive (None: nothing watches the tilt)
    max_lean: Optional[float] = None        # degrees it may lean sideways
    top_speed: Optional[float] = None       # m/s flat out: the speed lane's scale when a person drives
    battery_low: Optional[float] = None     # V: warn, and missions finish up (None: nothing watches it)
    battery_critical: Optional[float] = None    # V: shut the computer down, before the pack is harmed
    idle_reminder: Optional[float] = None   # s left on with nothing happening: remind its owner (None: never)
    telemetry_units: float = 1.0      # pos in telemetry: metres times this


class Platform:
    """A robot's hardware (or its simulation), seen from the controller."""

    profile = RobotProfile()

    def read(self):
        """This tick's Sensors."""
        raise NotImplementedError

    def command(self, intent, sensors, heading=None):
        """Drive: an Intent from the arbiter, the Sensors it was decided on, and the estimated
        heading (the frame the Intent's heading is in; None: no estimate, use the IMU's)."""
        raise NotImplementedError

    def stop(self):
        raise NotImplementedError

    def urc_packets(self):
        """Packets from the URC that arrived since the last call (a list of dicts)."""
        return []

    def send_urc(self, packet):
        pass

    def close(self):
        pass

    def trouble(self):
        """Why a mission can't go on now (a lost link to the motors, say), or None. The controller
        pauses it, and it stays paused until the URC says go again: whoever put the plug back may
        still have their hands there."""
        return None

    def not_ready(self):
        """Why a mission can't start, or carry on after a pause, or None: asked only then, on top of
        trouble(). A sensor it can finish without but shouldn't set off without, say."""
        return None

    def hold(self):
        """The controller paused the mission itself: tell any board that keeps its own state."""

    def drive_by_hand(self):
        """Called every tick a by-hand mission runs (not while it's paused): let the person's
        remote control drive. Returns False if the remote isn't heard."""
        return False

    def start_recording(self, base, run_id):
        """Record the robot's cameras to files called `base` + an extension (recording.py), if it can."""

    def stop_recording(self):
        pass

    # -- the cycle log (cyclelog.py) --

    def log_header(self):
        """Extra header fields for a run's cycle log: a 'body' to draw on the map, signal
        'lanes', a simulator's 'sim' (its world), ... Robot-specific; {} for none."""
        return {}

    def log_lanes(self):
        """Signal lanes to show after the default ones (cyclelog.default_lanes)."""
        return []

    def log_range_lanes(self, range_info):
        """The timeline's range lanes (see cyclelog.default_range_lanes), or None for the default."""
        return None

    def log_cycle(self):
        """Extra fields for this tick's record (a simulator's 'true' pose and 'bump'); {} for none."""
        return {}
