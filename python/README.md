# Crawler's controller, and a reusable one for robots like it

Two packages:

- **`autonomy/`**: the robot-independent controller. A goal engine (a stack of goals with
  budgets, success checked all the way down, and unwinding on conditions). Navigators (small
  state machines that turn a goal into a heading and speed). Subsumption reflexes under every
  goal. Monitors (stuck, mission clock, battery). Missions (RoboMagellan, waypoints, out and back,
  drive test). Also the pose estimator, the world model, the URC protocol and control handover,
  cycle logs and replay. It knows nothing about Crawler.
- **`crawler/`**: Crawler itself: the STM32 over the Bioloid bus, GPS, the OAK-D, the Ackermann
  motion model, the robot's profile, its missions, and a simulator that runs the real STM32
  firmware.

Another robot (Roz, the next one) needs a `RobotProfile` (sizes, speeds, sensor offsets, turning
radius; 0 for one that turns in place), a `Platform` (`read()` returns `Sensors`,
`command(intent)` drives), and a catalog of missions. See `autonomy/robot.py`.

## Running

From this folder:

    python3 -m crawler --list                                # the missions
    python3 -m crawler --sim --mission "Park course"         # a sim run, as fast as it goes (~7 s)
    python3 -m crawler --sim --mission "Park course" --seed 3 --svg run.svg
    python3 -m crawler --sim --web                           # drive the sim from the web URC, in
                                                             # real time: http://localhost:8080/
    python3 -m crawler                                       # on the robot: missions from the URC
    python3 -m crawler --mission "Drive 5 m"                 # on the robot, no URC: starts at once

On the Pi, Crawler starts at boot as the systemd user service in `crawler.service` (how to install it is
at its top; it needs no `sudo`). It waits for the URC and never starts a mission by itself. After copying new code,
`systemctl --user restart crawler`; to run it by hand, `systemctl --user stop crawler` first (both can't
hold the STM32's port). `journalctl --user -u crawler` has what it printed. If the camera wasn't there when it
started, it runs without it: restart it.

Logs go to `logs/`: a text log per day, and in `logs/runs/` a cycle log for each mission: a JSON
line per tick, with everything the brain saw and decided (`autonomy/cyclelog.py`, in the shared
format `../viewer/cycle-log-format.md`). Open them in the run timeline viewer,
`../viewer/timeline.html` (Roz's logs too: `../viewer/README.md`). The robot also serves the viewer
live, at `http://<robot>:8765/` (`--live-port 0` turns it off; in the sim, `--sim --live`), so a
phone or tablet on its network can watch a run as it happens, mark moments ("look here"), and add
notes to it (a verdict, interventions, what happened) that the robot keeps beside the log.

Each run's log says what it was for. Before a session, set the experiment the runs belong to; it
carries over to every run until changed, and can be changed while the robot's program runs:

    python3 -m autonomy.runinfo experiment blocked-walk "Does the escape free a held robot?"
    python3 -m crawler --experiment blocked-walk --purpose "..."     # the same, when starting
    python3 -m autonomy.runinfo list logs/runs --experiment blocked-walk --markdown

The last prints the experiment's runs as a table for its file in `../experiments/`. The header
also records the code version, the clock's source and the battery at the start
(`autonomy/runinfo.py`). For a run's figures (the same ones the viewer shows: objectives touched
and when, the score, escapes, reflexes, speed, the log's health, the notes, and a verdict):

    python3 -m autonomy.analyse logs/runs/<run>.jsonl
    python3 -m autonomy.analyse logs/runs --experiment blocked-walk --markdown   # runs as columns

To replay one through today's code:

    python3 -m autonomy.replay logs/runs/<run>.jsonl               # 0 differences = same decisions
    python3 -m autonomy.replay logs/runs/<run>.jsonl --events
    python3 -m autonomy.replay logs/runs/<run>.jsonl --at 120 --window 2

The brain reads nothing but what's logged, so a replay is exact. After changing the code,
replaying a log shows which decisions changed.

Away from any network the Pi's clock is wrong after a power-off. The web URC page sends the phone's
time when it links, and the robot sets its clock from it (`autonomy/phoneclock.py`), unless the
clock is already synced or a mission is running. The Pi has to allow that one command without a
password, in `/etc/sudoers.d/crawler-clock` (edit it with `sudo visudo -f`):

    jon ALL=(root) NOPASSWD: /usr/bin/date -u -s @*

Tests (about 7 s; they include whole sim missions and the firmware's safety rules):

    python3 -m pytest tests

Missions are JSON files in `crawler/missions/` and `~/crawler-missions/`. Positions are given as
`x`/`y` metres from the start, or as `lat`/`lon`. `sim_world` names the world in
`crawler/worlds/` the sim uses for that mission. `"sim_only": true` marks a test written for a sim
world (the Wall run): the sim lists it under Sim tests, and the robot doesn't offer it. A world's `hills`
are `[x, y, radius, height]`; `park-hills` is the park course on rolling ground.

## What decides what

    URC ──► ESP32 ──UART4──► STM32 ◄──UART1 (Bioloid, device 140)──► Pi: crawler.platform
                              │                                       │
                       servos, ESC, RC in                  autonomy.controller → brain
                       encoder, IMU, ranges                  estimator → world model
                                                             goal engine → navigator
                                                             reflexes (arbiter) → intent

The STM32 has the last word, whatever the Pi does. It reads the URC's packets itself:

- no mission: RC (the transmitter drives);
- mission started or paused: stopped;
- GO, with Pi commands under 250 ms old, and the URC heard from within 6 s: autonomous.

A web URC's packets never pass through the STM32, so the Pi writes its mission state to the
`URC_EVENT` register instead. The rules are in `stm32f405/safety.py`, and
`tests/test_firmware.py` checks them against the real firmware.

## The battery

The controller watches the electronics battery all the time, mission or not (`autonomy/battery.py`);
the levels are `battery_low` and `battery_critical` in the robot's profile (`crawler/config.py`).

- Low (7.0 V for 10 s): it logs it and tells the phone, again every 10 minutes. RoboMagellan skips the
  bonuses, Out and back comes home, and other missions end. Record RC carries on.
- Critical (6.6 V for 30 s): it ends the mission, tells the phone and shuts the Pi down. The board, the
  USB hub and the halted Pi still draw a little: **turn off the main switch**.

- Idle for 20 minutes (`idle_reminder`): it tells the phone it's still on, and again every 20. Idle
  means no mission running (finished, paused and Record RC ones don't count), no URC in use, and the
  wheels not turning.

The volts need R1 and R2 on the main board, not fitted yet: until `battery_sensed` in
`crawler/config.py` is set, only the idle reminder works.

With no mission, a linked URC shows the volts, and the text log gets them every 10 minutes.

For notifications, put an ntfy topic's address (`https://<server>/<topic>`) in
`~/.config/robot-notify-url` on the Pi, subscribe to it in the phone's ntfy app, and try it with
`python3 -m autonomy.notify "Hello"`. Without the file there are none. Anyone who knows the address
can read them, so keep it out of git (`autonomy/notify.py`).

## Recording RC driving

**Record RC** (under Tests) logs a person driving with the RC transmitter: the throttle and steering
as sent, pitch and roll, the encoder, the ranges, the camera's depth sectors and the GPS, 20 times a
second. It opens paused, with RC cut off. Tap to go, then drive; a pause stops the robot, as in any
mission. A phone that goes to sleep stops neither the driving nor the log. Use the run viewer's Mark
button to say what's what ("10 cm ledge"), and read the run there afterwards.

On a short drive the map can come out turned: the robot only learns which way north is from the GPS,
after some metres. The distance, throttle and tilt don't depend on it.

**Video and depth.** Record RC also records the OAK-D: 1080p video and ten full depth pictures a second,
into `logs/videos` (about 60 MB a minute of video, and probably 60 to 120 of depth). A mission file
with `"record": true` does the same. The phone can film too: on the run screen, tick AUTO in the
camera pane (once: in the phone's Chrome, `chrome://flags`, "Insecure origins treated as secure", add
`http://<the robot>:8080`). Its video goes to the robot after the mission is closed. The run viewer
plays them all beside the timeline; point at the depth picture for a distance.

To keep the recordings, copy `logs/runs` and `logs/videos` off the robot together. To look at the copy:

    python3 -m autonomy.live LOG_DIR            # then http://localhost:8765/, Robot's runs
    python3 -m autonomy.recording LOG_DIR       # list the videos, and finish any the power cut short

## Before the first run on the robot

`crawler/config.py` marks every guessed value **GUESS**. To measure them:

1. **Encoder.** Run "Drive 5 m", then measure how far it really went. Fix
   `counts_per_metre`, and flip `encoder_sign` if the odometer counts down going forward.
2. **IMU yaw sign.** Measured on the bench with the IMU chip side up (+1). Check it once mounted:
   turn the robot clockwise by hand, and the telemetry heading must go up. If it doesn't, flip
   `imu_yaw_sign`. Then level ground must read about 0 pitch and roll, lifting the nose must read
   + pitch, and lifting the left side + roll (`imu_pitch_sign`, `imu_roll_sign`). Do this before any
   slope: with a wrong sign it steers the dangerous way.
3. **Steering sign and trim.** A positive steer must turn right. If it doesn't, flip
   `steering_sign`.
4. **Throttle.** Set `throttle_deadband` to the percentage at which the wheels just start
   to turn, and `full_throttle_speed` to the speed at 100 %.
5. **Sensor positions.** Measure `front_ahead`, `rear_behind` and `camera_ahead` from the
   rear axle, and point the `rear_bearings` sensors where they really aim.
6. **Touching a cone.** The front VL6180X can't feel contact, so the robot measures the gap from
   about 50 mm and drives it by the encoder (`touch_from`, `touch_press`,
   `touch_close_speed`). Calibrate the encoder
   first. Then hold a real cone at known gaps from the bumper (20 to 150 mm), and put the readings
   in `FRONT_READINGS`.
7. **Camera.** Set `camera_height` and `camera_tilt`, then run the bring-up check below.

## The OAK-D Lite

Cones come from [ConeSlayer](https://github.com/mkrupczak3/Coneslayer), a YOLOv7-tiny cone
detector (GPL-3.0) that runs on the camera. The depth grid is the obstacle layer. For driving, only
metadata crosses the USB, so the Pi's CPU stays free. To get the model, then check the
camera:

    python3 -m crawler.oak --fetch       # once: ~12 MB to ~/crawler-models/coneslayer/
    python3 -m crawler.oak               # prints the depth sectors and the cones it sees

1. Put the robot on flat, open ground. Every sector must show `.` (nothing).
2. If every sector shows a range instead, the ground is being seen as an obstacle. The likely
   cause is the y sign (DepthAI v2 reports y up): try `--y-down`, and if that fixes it, set
   `camera_y_down`. Otherwise check `--tilt` and `--height`.
3. Stand a cone 1 m, 3 m and 6 m ahead and check the ranges. Past about 6 m, range comes from
   the box's height, which assumes 18-inch cones (`cone_height`).

`camera_view` is `crop` (the detector sees about 40 degrees, at the shape it was trained on) or
`full` (about 69 degrees, with cones squashed thinner). The sim's `--camera-fov 40` or `69`
tries each; the course works with both in the sim, so try both on real cones. The world model
uses the detector's real field of view, taken from the camera's calibration.
