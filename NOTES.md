# Notes: benched work and open questions

Decisions and ideas that aren't in the code yet. Newest first within each section.

## In progress

### Hardware bring-up (bench, 2026-12-21)

On Crawler's own board (KiCad: `kicad/mainBoard`, moved from `../Roz/Cabra` 2026-12-23), with the robot still in pieces.

**Working:** the Pi 5 (SSD boot, Tailscale, tests pass, the web URC driving the sim from the phone);
the new STM32 firmware; its link through a CP2102 adapter, tested from the laptop; the RC receiver;
the IMU; the front VL6180X.

- **RC, with the new GT5 (2026-12-26):** at rest it reads 1500 within 2 us for 100 s, and comes back to 1500 each
  time: the old one's drift is gone. Forward is 2000, reverse 1000. Switched off with full throttle and full left
  held, the throttle goes to 1500 and the steering stays where it was, so the STM32 still sees a signal.
  **Steering:** as the GT5 came, left is 1000, and that turns the tyres right. So 2000 us turns them left:
  `steering_sign` is -1, in the config and the simulator. Jon has since set channel 1 to REV in the GT5 (it was NOR), as
  on the old one, so left should now be 2000: to check.
- **First run under power, on a stand (2026-12-26, slightly off-centre encoder mount):** no restart, read error or IMU
  gap. Forward counts up and reverse down, with no wrong-way counts at speed. By the encoder, forward at 45% was only
  0.35 m/s and at 64% 1.0, but reverse at 76% was 2.9. The config expects about 1.6, 2.4 and 3. Either the ESC is gentle
  forwards, or the encoder misses counts that way: repeat with the new mount. (The battery was at 11.4 V, and the config
  assumes 11.1, so that isn't it.)
  **It's the encoder** (the ESC's forward and reverse limits were both 100%). At full throttle on the stand it counted 2100 a second forwards and 5000 in reverse, and the two
  sounded the same to Jon. The motor's limit (2300 KV at 11.4 V, 12 counts a turn) is about 5200. So reverse is about
  right, 3.9 m/s with no load, and forwards it misses more than half at speed, though pushed slowly by hand it
  was within a few percent most times. The speed control goes by the encoder, so a mission would have driven over
  twice as fast as asked.
  **Fixed by the new, centred mount (2026-12-26, a charged 3S):** two runs each way at full throttle on the stand gave
  5440 and 5480 counts a second forward, 5450 and 5440 in reverse, with no wrong-way counts at speed, read errors,
  restarts or IMU gaps. That's 4.0 m/s with no load. Below about 35% throttle it's far
  gentler than a straight line up to that: see the throttle curve, below.
  Easing the trigger on, the motor began near 10% forwards and 10 to 16% in reverse (7 to 8% both ways on the new mount).
- **The old GT5's steering drift: it was the transmitter (tested 2026-12-23; replaced 2026-12-26).** After the GT5 is switched on, the
  steering jumps to about 1797 and slides back to 1308 in about a minute. It should be steady at 1500.
  Restarting only the GT5 brings the whole slide back; restarting only the receiver doesn't (it carries
  on from where it was). Swinging the robot doesn't move it, so it isn't the gyro. The throttle
  is steady. Full left (2000) and full right (1000) come at once, but each time the wheel is let go it
  lands near 1550 and slides again. Changing the GT5's settings
  didn't help. Working the wheel end to end for 28 s did, for a while: it then sat at exactly 1500 for
  32 s, but slid again after the next turn. Held half way left it stays put. So it's most likely a dirty or
  worn contact at the centre of the wheel's sensor.
- **IMU:** yaw grows clockwise with the chip side up. A disturbed plug froze it until a power cycle
  (the STM32 can't reset it): use plugs that lock.
  On the robot (2026-12-23, top of the pole, chip side up, X left, Y back): nose up reads - pitch and
  left side up reads - roll, so both signs are -1; clockwise is still + yaw. It held within 0.1 degree at
  rest, and came back within 0.3 after a quarter turn.
  **Level:** it first read 1.2 nose up and 2.5 left side down, the same after turning the robot 180, so
  not the floor. After the robot was moved it read 0.6 nose up and 0.1 sideways, when Jon's
  phone level had the pole upright within 0.2 both ways. So the IMU is right and the robot itself had
  been leaning; nothing is taken off (`imu_pitch_level`, `imu_roll_level` are 0). How it stands changes
  by a few degrees: probably the springs. To do: once all the weight is on, check it settles level, and
  check the camera's own tilt against a flat floor.
- **A loose USB plug (2026-12-23).** It used to end the controller. Now the STM32 stops the motors by
  itself, as before, and the Pi reconnects when the plug is back. After 2 s without the STM32, for any
  reason, the mission pauses until the URC says go: somebody's hands may be there. RC driving goes on.
  Tried on the robot with no mission running: out for 6.6 s and 1.5 s, and it reconnected by
  itself both times. The GPS reader finds its plug again too (tested with a stand-in only).
- **The STM32 restarting in mid-mission (2026-12-23, simulator only).** Its encoder count and the IMU's yaw
  start again from 0. The Pi notices (the STM32's clock went back) and carries the position and heading on
  from where they were, and the mission pauses until the URC says go. Anything the robot did while the
  power was off is missed, until GPS puts it right: if it was turned by hand, end the mission and start
  again. To do on the robot, motor switch off: the electronics switch off and on during a mission.
- **To look into:** on 2026-12-23 the Pi took over two minutes to shut down (8 s before). See its log
  (`journalctl -b -1 -e`).
- **Front VL6180X,** recessed 5 mm in the bumper, white card, by hand with a ruler. (Its driver set
  the early convergence limit 256 times too high, so it saw nothing past about 6 cm: fixed.)

  | Gap from the bumper (mm) | 0 | 5 | 10 | 20 | 50 | 100 | 150 |
  |---|---|---|---|---|---|---|---|
  | Reading (mm) | 21-23 | 22 | 27 | 31 | 62 | 113 | 159 |

  Each is steady to about 4 mm. From a 20 mm gap out, it reads the gap plus about 9 to 13 mm. Closer
  than about 10 mm it hardly changes, so it can't tell touching from 5 mm away.
- **Touching a cone (decided with Jon, built 2026-12-21, sim only so far):** the sensor isn't used
  for the contact itself. The robot measures the gap on the way in, and from 50 mm drives it by the
  encoder plus 10 mm (`Touch` in `python/autonomy/goals.py`; the readings above are
  `FRONT_READINGS` in `python/crawler/config.py`). The simulated sensor reads the same way. In the
  park course each claimed touch was within 1 mm, where the old way claimed them 6 to 20 mm short.
  A cone that slides is pushed 5 to 17 mm, with the encoder up to 5% out.

- **USB power (Jon, 2026-12-23):** the OAK-D and the adapters plug into a USB hub powered by its own
  cable from the main board, so from the 5 V 8 A regulator. That way the Pi 5's 600 mA limit on its
  USB ports doesn't matter.
- **The OAK-D on the Pi (2026-12-23, 30 s):** 1080p video (619 frames), ten depth pictures a second and
  the cone detector together over USB 3 through the hub, none dropped. CPU 3%, 5 V never under 4.90, no
  throttling; the STM32 read at the same time (549 reads, no errors). 60 MB a minute of video, 20 of
  depth. The battery and rails aren't in view. Its Python is `~/crawler-venv` (DepthAI 2.34). To look
  into: once, the depth grid was 1.1 s old. Still to do: open ground and real cones.

**To do:**
- Move the adapter to the Pi, push the code there (`git push robot main`) and repeat the link test.
- GPS (Adafruit Ultimate) on the Pi, through its own USB adapter (decided with Jon: nothing wired to
  the Pi's 40-pin header). Not another CP2102: both of ours have serial number 0001, and Crawler
  finds the STM32's by that name.
- **The adapter (chosen with Jon, 2026-12-23): FTDI TTL-232RG-VSW3V3-PCB**, two of them, from DigiKey
  (fake FTDI chips are common elsewhere): one for the GPS, one spare for the STM32. A bare board with
  a USB-A plug, an FT232R, 3.3 V signals, and its own serial number. Its VCC is 3.3 V, 50 mA at most.
  - Jon solders the wires straight to its pads and covers it in heat-shrink, with a Molex SPOX plug on
    the other end. The four pads are in one corner: GND (edge) and TxD on top, VCC (edge) and RxD
    underneath. Glue the joints for strain relief, check VCC and GND aren't shorted, and join TxD to
    RxD for a loopback test before the heat-shrink goes on.
  - GPS cable: VCC to VIN, GND to GND, RxD to the GPS's TX, TxD to its RX (needed: `crawler/gps.py`
    sets it to 10 Hz at 57600 baud; without it, 1 Hz).
  - STM32 cable: GND, TxD to B7, RxD to B6, and no VCC (the board has its own power). Label both.
    If it's used, change `bus_port`, set FTDI's latency timer to 1 ms (it's 16 by default, which would
    slow every read), and repeat the link test at 921600.
  - Connect the GPS before plugging in the USB: doing it live locked the old adapter up. Then set
    `gps_port` to its `/dev/serial/by-id` name (a guess now).
- GPS at 10 Hz (tried on the bench 2026-12-21, firmware AXN_2.31): the estimator counts fixes by
  time, so 10 Hz isn't trusted more than 5 Hz. In the sim over 20 seeds it's as accurate as 5 Hz,
  not better. Outside at a slow walk, 99% of fixes had a new speed or course: it does work out ten a
  second. Speed and course are finer than position, which comes in steps of 13 to 19 cm.
- **Open: is 10 Hz too smoothed at low speed?** (2026-12-21, 6 or 7 satellites). Jon walked 7.5 m out
  in about 25 s (0.3 m/s) and 4 m back (distances from Google Earth). The GPS had the speed out about
  right (0.36 m/s) but went 11 m, slowed to a stop and never showed the way back: about 8 m out at the
  end. Its setting for ignoring slow movement is off (PMTK447: 0.00). Too short a walk to blame the
  rate: compare 1, 5 and 10 Hz over the same measured 30 m out and back at Crawler's speed (0.9 m/s).
- GPS drift: outside with 6 or 7 satellites, just after its first good fix, the position slid 12 m in
  a minute while (we think) it lay still; a few minutes later it moved 0.2 m in 20 s. The simulated
  GPS typically wanders under a metre a minute. Next: 15 minutes untouched under open sky. If it's only the
  start, wait for it to settle before a run; if not, make the sim match and retune the estimator.
- Calibrating the encoder: in Jon's back yard, with a tape measure and taped lines (decided). The
  encoder is Pololu's 4761: a 6-pole magnet, 12 counts a motor turn. At about 40:1 with the pinion
  (Jon) that's 1270 counts a metre, 0.8 mm each. Measured 2026-12-26 by hand: 1365. (In the
  sim even 475 a metre, 15:1, did the park course as well as 2000.)
- Calibrating at a park (Jon's idea: the phone as a marker): the phone's own GPS is only good to a few
  metres, so it suits checking Crawler's GPS over long distances. Painted field lines, measured on
  Google Earth, would do as well. For the camera: the phone showing an AprilTag. Not designed yet.
- One of our two CP2102 adapters has a dead TX (it still receives): marked bad. No good for the GPS, which needs commands.
- Touch real cones: calibrate the encoder, then measure the sensor on a cone (orange, curved, and
  leaning away from the bumper), and see how far a touch pushes it.
- With the encoder 5% out, the park course's robot sometimes tries a decoy six times and misses the
  cone near it (1 run in 4 or so; the old touch did it too). It never claims to have touched it.
- Encoder: magnet back on the motor shaft (it counted both ways in an earlier build), then its sign
  and `counts_per_metre`.
- Servo, then the motor, wheels off the ground.

### Run tracking, video and the URC trigger (designed 2026-12-18)

Agreed in discussion with Jon. It's for many on-robot runs and baselines. Build it in the crawler
code only, in the shared tools (`python/autonomy`, `viewer/`) where it isn't Crawler-specific. Roz
stays on its own controller for now and gets all of this when it moves to the shared controller
(see "Later: moving Roz to the shared controller" below), so don't add any of it to Roz's code.

**Built (2026-12-18):**
- The header stamp: run `id`, `code` (git commit, dirty), `clock`, `experiment`, `volts_start`,
  and Crawler's whole `config` (`autonomy/runinfo.py`, `Controller.run_info`).
- The current experiment, kept in `<log dir>/experiment.json`: `python3 -m autonomy.runinfo
  experiment ID "purpose"`, or `python3 -m crawler --experiment ID --purpose ...`.
- Notes: `<id>.notes.json`, checked by `runinfo.write_notes`. The viewer's notes panel (verdict
  buttons, completed, interventions, expect, setup, comment) saves them on the robot, or
  downloads them for a run opened from a file.
- The robot's live server: `/runs`, `/runs/<id>.jsonl`, `/notes?run=`, `/mark`. The viewer's
  **Robot's runs** lists them; **Mark** (while live) drops a mark, logged on the controller's thread.
- `python3 -m autonomy.runinfo list ... --markdown` for an experiment file's table, and
  `experiments/` with a README and a template.
- The metrics script, `python3 -m autonomy.analyse` (any robot on the shared controller): the
  viewer's figures exactly (checked row by row against the viewer), plus the mission's
  objectives and score, escapes, speed and marks, which the viewer now shows too.

- **Camera recordings (2026-12-22, `autonomy/recording.py`).** Record RC records the OAK-D's own video
  (1080p H.264, encoded on the camera) and its depth pictures, on the log's clock. The phone's
  camera pane films too (`logs/videos`), matched by the robot's clock. The viewer plays them beside
  the run. Tried on the real OAK-D Lite on Jon's desktop (2026-12-22, USB 2 cable, DepthAI 2.34):
  all together at full rate, nothing dropped: depth grid 29/s, cones 19.6/s, video 20 fps at
  1.0 MB/s (a playable MP4 matching the log's clock), depth pictures 10/s at about 0.2 MB/s
  indoors, the camera process 25% of one desktop core. `XLinkOut.setFpsLimit` passed one depth
  picture in 8 s, so they're thinned on the computer instead (all 29/s cross the USB, ~13 MB/s,
  fine on USB 2; Crawler itself will use a USB 3 cable). Still to check: the Pi's load, and
  whether the depth sectors are as good now depth is 640 x 360 (outdoors, with cones at 1, 3 and
  6 m). Needs depthai 2.x and numpy; a machine new to the camera needs the udev rule (`03e7`,
  MODE 0666).

**Still to build:** the trigger on the small URC (below), with the mode logged in the header and
trigger releases as events; the Mark button on the phone URC page; setting Crawler's clock from GPS (`clock: gps`); GoPro video
(matching its clips to runs, the clapperboard QR code, playing a clip beside the run in the viewer).

**What each run represents: three layers, each holding what it can best know.** Nothing is
required: a run with no notes still says what it was for.

1. **The log header, stamped automatically by the robot.** Facts nobody should have to remember:
   - the code version (git commit, and whether there were uncommitted changes);
   - config values that differ from the defaults;
   - sim or real (world and seed in the sim);
   - battery voltage at the start;
   - where the clock came from (network, GPS, or neither; see Video);
   - the URC's mode for the run (touch or hold-to-run);
   - the **current experiment** and a one-line purpose. These are set once before a session and
     carry over to each run until changed: a command-line flag first, a URC choice later perhaps.
2. **Per-run notes, straight after the run, all optional.** A `<run>.notes.json` beside the log,
   starting from the format Roz already uses (`../Roz/python/roz/analyse.py`, read by the viewer
   already), extended:
   - `expect`: what should happen;
   - `setup`: floor or ground, wall or battery power, anything rewired;
   - a quick verdict: good, meh or bad, three buttons;
   - a dictated voice note (the phone transcribes it).

   Entered on the tablet in the live viewer, which the robot serves; the robot saves the notes
   beside the log, so they travel together. Typing on the floor won't happen, so taps and voice only.
3. **One experiment file per question, as Markdown in git** (in the robot's own repo, e.g.
   `experiments/2026-12-20-blocked-walk.md`). Written at a desk:
   - the question, the hypothesis, and what changed since the last baseline;
   - the planned runs;
   - a table of the runs made: log file name, what it did, outcome;
   - the conclusion.

   A baseline is an experiment marked as one, with its metrics table pasted in
   (`python3 -m autonomy.analyse ... --markdown`). Later experiments name the baseline they compare against. Experiment
   files point to logs by name: logs stay out of git, and travel by Dropbox or the receiver.

**During a run: marks.** A mark button on the phone URC page drops a timestamped "look here"
event into the log; the viewer lists the marks and jumps to them. In hold-to-run, a trigger release
is logged as its own event, so the viewer shows which pauses were the operator letting go.

**Video.**
- **Storage:** a dedicated videos folder in Dropbox (about 1.7 TB free), set to online-only on
  machines with small disks. Not in git. GoPro clips come with low-resolution copies (`.LRV`):
  those could stay synced everywhere for the viewer, and the full files online-only.
- **Cameras:** a GoPro (Jon has a Hero 10) on Crawler's rollbar, above the OAK-D Lite, for the robot's view; sometimes a
  phone from outside, for what the GoPro can't see (bumper contact, wheels).
- **The GoPro waits (Jon, 2026-12-22)** until the robot is together and driving itself. First step then: a
  30 s clip straight off the card, turning left and right, to build the matching tool against. Do the
  tipping test with the GoPro fitted.
- **Matching clips to runs, done by a tool after the session,** which writes the links (clip and
  offset) into the run notes. A clip can cover several runs, and a run can have several clips.
  - GoPro: its files carry its gyro and accelerometer, and GPS time on models with GPS. Matching
    the GoPro's rotation against Crawler's logged IMU heading gives the offset to a frame, however
    wrong either clock is.
  - Phone: clip creation time and duration against the run's start, to about a second.
  - Exact sync without sensor data: a "clapperboard". At mission start the URC shows a QR code with
    the run ID and the robot's clock; hold it to the camera. The tool finds it in the clip's first
    seconds. GoPro Labs firmware can also set the camera's clock from a QR code.
- **Clocks:** the Pi has no battery-backed clock, and outdoors (with the Pi as the access point)
  no network time. Crawler should set its clock from GPS before a run, and log where its time came
  from. Without GPS fix, from the phone (see "Away from home" below).
- **In the viewer:** drop a clip in beside its run and they play together. Clicking a cycle seeks
  the video; playing the video moves the timeline.
- **Later:** draw ConeSlayer's detections over the GoPro frames (the views nearly match, after
  measuring the GoPro's position once; its Linear mode removes most of the fisheye). That's the
  first experiment for the benched cone servoing below. Crawler could also start and stop the GoPro
  over Bluetooth at mission start and end.

**Which URC (decided 2026-12-18).** URC-LARGE is parked: the phone URC works well enough to replace
it. Roz is dropping its ESP32 altogether (worked on in Roz's own session). Crawler keeps its
ESP32-S3 bridge, for the trigger only:
- **Everyday, casual testing: the phone** (the web URC, served by the Pi). Missions, config and
  everything else live there. Touch mode: pause on touch-down anywhere on the run screen's large
  area, at once, however long the press; Mark in a corner. The board doesn't hear the phone itself:
  the Pi passes the mission state on (`urc_event`), and the board's 250 ms watchdog on the Pi's
  commands stops the robot if the Pi hangs. When the phone goes quiet (out of range, the page
  closed), the controller pauses the run after `Controller.LINK_S` (6 s) without a HELLO, and it
  stays paused until the URC says go again (built 2026-12-18; the web URC now says HELLO to
  Crawler, `urc-large/web/js/screens/robots.js`). **Still open:** Chrome keeps a page's timers
  running (slowed) for a while when it's in the background or the screen locks, so the HELLOs may
  carry on; the page could pause the run itself when it's hidden. And after a link pause the page
  still shows RUNNING: it doesn't hear that the robot paused.
- **With a failsafe trigger (competitions): the small original URC** (MicroPython, `../urc/code`,
  the 1.28" one with the trigger), over ESP-NOW to Crawler's ESP32-S3. It already drives Crawler
  end to end in the sim (`tests/test_old_urc.py`). It becomes much simpler in software: Crawler
  only, no other robots, no config or mission screens (the phone does those). Its screen shows
  the trigger state, the link, and the URC's own battery: its voltage and whether it's charging
  (it charges over USB). The old code already reads the battery (ADC pin 1, a 200K/100K divider,
  calibrated in `util.get_battery_level`) and calls it charging above 4.3 V (`admin_window.py`).
  That guess can't tell "charging" from "full, still on USB"; if the charger chip's status pin
  reaches a GPIO, read that instead. The robot's battery (`rv`, as `rover_window.py` shows it)
  could go beside it, once the STM32 reads it (`BATTERY_DIVIDER`).

**The trigger, on the small URC.** A single hold button on a cable, with a second line that tells
the URC it's plugged in. Both are active low with pull-ups (`../urc/code/rover_window.py`). The old
URC already does hold-to-run (`MissionRun` in `robot_session.py`): keep its logic. Rules:
- the trigger must be released once after the mission opens before it can start the robot;
- paused is repeated every second, running never, so after a lost link the robot stays stopped
  until the trigger is pressed again;
- **any fault reads as "not held":** a cut button wire reads released and a cut detect wire reads
  unplugged; both pause, and unplugging mid-run counts as a release;
- the mission starts paused, and holding the trigger sets it going; the URC never sends go without
  the button held;
- in hold-to-run, the URC sends HELLO more often, and the robot's link timeout drops from 6 s to
  about 1 s for the run.
- **Still to check:** whether Crawler's STM32 acts on a pause straight from the bridge
  (`URC_STATE`), rather than waiting for the Pi to pass it on. It should, so a stuck Pi can't delay
  a stop.
- **Open:** with the phone choosing the mission and the small URC holding the trigger, two URCs
  are in play. Which one controls, how the handover goes (`autonomy/control.py` only listens to the
  controlling URC), and whether the phone may still pause during a trigger run ("any known URC may
  pause; only the controller may start" would be a good rule).

## Benched

### Rebuilding the STM32's MicroPython (benched 2026-12-23, Jon: not now)

The board's MicroPython is `stm32f405/firmware/WeActStudio_F405RG-1.22.0.dfu`, found in the backup
of Jon's web page. The board definition it was built from was lost, but is remade in
`stm32f405/firmware/WeActStudio_F405RG` (2026-12-23): WeAct's published one with a single change, UART4
on C10 and C11 instead of A0 and A1 (the encoder's pins). That matches the .dfu's pin names and every
interface's pins. Not built yet. When it is, add C14 and C15 to `pins.csv` so `crystal_pin.py` can go.
Its first build: against
current MicroPython or 1.22 (`crawler.flash` expects 1.22's mpy-cross); no ST7789 module, which
the old build instructions used but this firmware doesn't have. A match: the same banner and pins,
and the `*_test.py` scripts passing on the robot.

### A UKF for the pose estimate (benched 2026-12-23, until logs from real drives)

`python/autonomy/estimator.py` is dead reckoning (encoder and IMU) with a Kalman gain per axis for GPS,
and a heading offset learned from the GPS course. The original design called for a UKF: x, y, heading,
speed, gyro bias and encoder scale, estimated together, so it could learn an encoder that reads 5%
long. It can be swapped in without changing anything above it: same inputs, same outputs. It must stay
deterministic, so runs still replay.

Benched because its tuning depends on how the real sensors misbehave, and the simulated GPS is tamer
than the real one (see the GPS drift under Hardware bring-up). First test: run both over the same logged
drives, with some measured points on the ground to compare against.

### Visual servoing on cones (benched 2026-12-18, until real cones)

Today `Approach` and `Touch` (`python/autonomy/goals.py`) steer on the cone's tracked position on
the map, not on where ConeSlayer sees it in the image. Benched until Crawler is running and can be
tried against real cones, because the sim's cone detector is idealised: it doesn't lose partial
cones up close or get confused by light.

The plan, when it comes back:
- Up to about 0.6 m: steer on ConeSlayer's latest bearing whenever the sighting is under about
  0.2 s old, falling back to the tracked position when it isn't seen. The bearing is relative to
  the nose, so heading drift, wheel slip and GPS error don't affect it.
- The last 0.6 m: keep creeping on the last bearing until the bumper reads contact.
- Add an orange colour blob, or the depth sectors, for that last stretch only if real runs show
  ConeSlayer losing the cone there.

First experiment: drive Crawler slowly at a cone by hand with logging on and the live viewer open
(`http://<robot>:8765/`). The cycle log's `det` field records each detection's bearing, range and
confidence. That shows where ConeSlayer drops out and how steady its bearing is close up.

### Field operations: the phone as URC, camera and a voice line to Claude (discussed 2026-12-18)

Not to build until both robots are much further along. Ignores the competition trigger. For both
robots, in the shared tools; Jon uses Android.

**Why the phone:** it's always in Jon's pocket, and it is now the everyday URC (see "Which URC"
above). The round URC leaves most of the screen free for more. Spoken announcements, Mark and
voice notes on the URC page are near-term work, not benched; the rest of this waits.

**The phone page:** the web URC plus:
- Spoken announcements from the run's events ("cone 3 touched", "stuck, escaping", "battery low"),
  using the phone's own speech, which works offline. The cheapest and maybe most useful piece.
- Mark, verdict and voice notes into the run log (Chrome's speech-to-text).
- A camera viewfinder, record and still buttons. Each clip's start and stop goes in the run log, so
  clips match runs with no clapperboard. Browser video is lower quality; the GoPro stays the good
  camera. Video goes from the phone to Dropbox, never through the robot (Roz's Pi Zero).
  (Update 2026-12-20: for Roz at home Jon chose the other way: the web URC's camera pane, in
  `../urc-large/web/js/camera.js`, sends 720p recordings to the Pi after each run, timed by the
  robot's clock. See `../urc-large/web/README.md`.)
- A talk button for a conversation with Claude (below), with its replies spoken and shown, and
  buttons for anything that needs Jon's OK.
- Pause stays the biggest target on the screen, however much else is on it.

**Claude in the field:**
- Not the API's MCP connector: Anthropic's servers make those calls, so the MCP server would have to
  be public on the internet (Tailscale Funnel), and an API key can't live in a phone page.
- Instead: the robot runs an MCP server (in `python/autonomy`). Its tools read the state, the
  current run, past runs and notes. They write notes and marks, set the experiment, check and save
  missions, start a mission and pause. The desktop runs the agent (Claude Agent SDK in the robot's
  repo, the robot's MCP server connected over Tailscale). It can read code and logs, write
  missions, run them in the sim with several seeds, try changes and report back. The phone page
  sends speech as text to that service on the desktop over Tailscale.
- Cheap first try: only the robot's MCP server, with the URC page and the Claude app side by side
  in Android split screen, Remote Control driving a Claude Code session on the desktop. Check that
  the URC page keeps sending HELLOs in split screen, and whether voice works in Remote Control.
- Cost: the Agent SDK version is billed per token through a Console account, apart from the
  claude.ai plan; Remote Control uses the subscription.

**Safety (decided with Jon):**
- Voice or Claude may start a mission, but it always starts paused. Only a physical touch on the
  URC screen resumes (or starts motion). Nothing by voice or by Claude ever makes the robot move.
- Free: notes, write-ups, reading logs, sim runs, drafting missions. With a tap on the phone:
  saving a mission to the robot, sending changed code or config to it.

**Network and HTTPS:**
- Outdoors, the phone is the hotspot and the robot joins it. Both are on Tailscale, so the desktop
  at home reaches both from anywhere with cell signal. The robot gets internet for its clock. Costs:
  the phone's battery, and WiFi range is much shorter than ESP-NOW's. Losing the robot stops it,
  which is safe but ends the run. Indoors (Roz), the home WiFi.
- Chrome allows the microphone and camera only on HTTPS pages: use Tailscale's certificates for
  the `.ts.net` names.
- Replies take a few seconds: fine for talk, not for control, which stays phone to robot.

**Order:** the robot's MCP server; the split-screen try; Tailscale HTTPS and the phone page
(announcements, voice notes, talk, approvals); camera and stills.

### Away from home: WiFi and the clock (decided with Jon 2026-12-19 and 12-20)

For both robots, in the shared controller; built here first, and Roz gets it when it moves over.
The goal is running a robot with only the phone and the robot.

- **WiFi:** at home (or on another network the Pi knows), join it. Away from those, two
  possibilities, which may suit the two robots differently:
  - **The robot's own access point.** The phone joins it and opens the web URC at a fixed address
    (planned `http://192.168.4.1:8080`). Simple and needs nothing else, but no internet: no
    network time and no desktop. Probably the one for Roz away from home.
  - **The phone's hotspot,** the robot joining it as one more known network. It gives the robot
    internet and Tailscale, so the desktop (and Claude) can reach it: the field operations plan
    above relies on this, so probably the one for Crawler. Its weak spot is finding the robot's
    address: Tailscale's name, the hotspot's device list, or `<host>.local`, which is unreliable
    on Android.
- **The clock, either way:** the Pi has no battery-backed clock. On its own access point it has
  no network time, and on the hotspot only while the phone has signal. Without it, log and run
  names get the time the Pi last shut down. So with either network the web URC page sends the
  phone's time when it connects, and the robot sets its clock from it (`sudo -n date`), only when
  it isn't already synced from the network (or GPS, on Crawler: see Clocks above), and never
  during a mission. Log where the time came from (`clock: phone`). Timing inside the robot uses
  the monotonic clock, so a jump only moves timestamps.
  Built 2026-12-21 (`autonomy/phoneclock.py`, from Roz's); setting it from GPS is still to do.
- **Start at boot:** a systemd service. Roz has one already (`../Roz/python/roz.service`):
  restarts if it stops, stopped with Ctrl-C so it shuts the bus cleanly.

### Stuck detection and escapes from Roz, as shared monitors (discussed with Jon 2026-12-20)

Roz's stuck handling (`../Roz/python/roz/stuck.py`, `scan.py`, about 1000 lines; its work-list
task 8) has had floor runs and fixes; Crawler's is `StuckMonitor` (no encoder progress for
`stall_seconds`) and `GetUnstuck` (three escalating levels, recent stuck spot starts higher). Most
of Roz's code makes up for having no encoders (is the gait stepping, from the IMU's pitch swing;
range and flow votes over three gait cycles; the flow's learned scale and SQUAL; scanning with the
head) and doesn't carry over. What does, built once in `autonomy` so Roz uses it when it moves over:
- **`LoopWatch` and `VeerWatch`:** circling, and veering on and off for a long time without
  getting anywhere (Roz pinned at a chair leg flipped between veering and straight every half
  second; a break of up to 1 s no longer restarts the watch). They need only the heading and the
  commands: shared monitors almost as they are. The cheapest piece.
- **Stuck from evidence, not from the drive** (first version built 2026-12-22, `autonomy/progress.py`; the
  camera's own motion isn't used yet)**:** Roz's `StuckDetector` votes moving / stuck /
  nothing from independent sources, and stuck needs a stuck vote and no moving vote. For
  Crawler the gap is wheel slip: a wheel spinning on a rock or in loose ground shows encoder
  progress while the robot goes nowhere, likely the commonest stuck for a rock crawler. So: a
  monitor fed whatever the platform has (encoders, IMU, OAK visual odometry or depth change, ToF
  closing), Crawler's encoders being one vote among them. The sim needs slip to test it.
- **Checking each escape move:** Roz's escape notes "blocked after N mm" per move and changes plan;
  `GetUnstuck` plays its moves blind.
- **Choosing the way out:** Roz scans with its head and picks the open direction from the ranges.
  Crawler would pick from the OAK's depth (simpler and better); the choosing logic carries over.
Lessons from Roz's floor runs worth keeping: a learned scale can be wrong and must not veto
(Roz's flow scale came out a tenth of the real one); a sensor with bad data (Roz's flow on a black
rug, SQUAL 11-19) must vote nothing, not "not moving"; thresholds from the sim missed real cases
(Roz's front in-range limit at a chair leg). Rough size: the two watches and per-move checks, one
session in the sim; the evidence monitor with slip, one or two; escapes from depth, one. Tuning
needs real driving (Crawler isn't drivable yet).

## Open questions

- **The robot isn't drivable yet (2026-12-18).** Crawler is in RC rock crawler form. The robot's
  parts are all printed, but the chassis rails were changed this year and no longer fit how they
  mounted. Jon is modelling adapters in OnShape (where all the parts' CAD lives). Until then,
  everything is tested in the sim; nothing has run on the real STM32 board.

- **A timed-out goal isn't counted as failed** (the viewer and `autonomy.analyse` count only
  "Failed"). The Wall run's leg to A runs out of its 58 s budget just short, and a retry gets
  there 2 s later: the budget may be a little tight. It shows as ✗ in "objectives at".
- **Config values marked GUESS** in `python/crawler/config.py` need measuring on the robot: the
  dimensions and turning radius, the camera's position, the encoder's counts per metre (the "Drive
  5 m" mission is for this), the encoder, IMU yaw and steering signs, and the GPS port. The rear
  range sensors' mount is settled (CAD, 2026-12-22): -135, 180 and +135 degrees, the side ones 29 mm
  ahead of the centre one and 12.5 mm either side of the middle.
  The centre one's face will be about 90 mm behind the rear axle (check it once fitted).
- **The OAK-D's stored calibration is out (found 2026-12-23).** Its depth lenses have moved, by about
  0.3 degrees, so it read too far, and more so further away. `camera_stereo_yaw` (0.304, set at the
  first distance only) corrects it as the camera starts; nothing is written to the camera.
  | Tape (from the camera's face) | Uncorrected | Corrected |
  |---|---|---|
  | 2.76 m (108.5 in, kitchen drawers) | 3.47 m | 2.76 m |
  | 6.16 m (242.5 in, fireplace brick) | 11.3 m | 6.0 to 6.2 m |

  Not perfect: on the floor 1.2 to 1.9 m away it read 4 to 8% nearer than the tiles (329 mm) say, it put
  the lens at 210 to 220 mm where a ruler says 197, and it matches fewer points than without. (The tiles
  in its picture say 217 to 222 too: not explained.) To do: recalibrate it with Luxonis's printed board. That
  overwrites what's stored on the camera, and it has no factory copy: save it first, and ask Jon. Then
  set `camera_stereo_yaw` to 0, and tape 1, 3 and 6 m. Smooth plain floors give it almost no depth.
  **On hold (2026-12-24), set up but not run:** Luxonis's script is on the laptop, in `~/oak-calibration`, with
  the camera plugged into the laptop and the pattern (`patterns/monitor-32in-4k.png`, 17 x 9 squares) full
  screen on the desktop's 32 in monitor. Left to do: install `80-movidius.rules` there (needs sudo), run
  `env/bin/python save_calibration.py`, then `./calibrate.sh SQUARE_CM` with the square as measured on the
  screen (about 3.94 to 4.0), and take about 23 pictures. Pressing S writes to the camera if it passes.
  Far depth comes in steps (5.63, 6.76, 8.45 m): subpixel mode would make them finer, not tried in the
  pipeline (it did work on its own).
- **Camera: 197 mm to the lens (2026-12-23), 1.2 degrees up on the robot,** by a phone level and by the grout
  lines in its picture (1.6 up, the IMU at 0.4), on a printed mount fixed to the chassis. Check both
  again with everything aboard. Level, an 18-inch cone is wholly in the detector's
  view from 0.7 m, and the ground from 0.5 m; closer, the cone's top is cut off and the detector may
  lose it. Its face is 180 mm
  behind the front of the front tyres (measured 2026-12-24), so `camera_ahead` is 0.218. From
  there the front tyres, shocks or bumper may be in its view: the depth grid would see an obstacle.
- **Front bumper: fitted, with its sensor plugged in (2026-12-24).** Jon measured 398 mm from the rear axle
  to the front of the tyres (against a wall), which stick out 12 mm past the bumper: so its face is at 386.
  The sensor is still 5 mm back in the bumper, so `FRONT_READINGS` stands (check it again with a card).
  495 mm overall, from the tyres to the back of the GPS box, 97 mm behind the rear axle. The bumper is
  78 mm wide, the tyres about 160 mm apart inside: a cone met straight on should reach the bumper first,
  but one off to a side may meet a tyre. Watch for it with a real cone.
  **Photos of it against one of Jon's cones (2026-12-24, put there by hand):** met straight on, the bumper
  touches the orange body and the tyres just clear it (by about 10 mm, judged from the pictures). Before that,
  though, the front tyres reach the cone's square black rubber base: it is wider than the body by several
  cm on every side, so the tyres meet its edge, or are on it, while the bumper is still short of the cone.
  The sim's cone is a 0.15 m circle and has no base. What isn't known yet: whether a tyre at 3 cm/s pushes
  the base along a smooth floor or climbs onto it (climbing tips the nose up a little); and whether a robot
  standing on the base pins the cone, so it can't slide as the sim's does.
  **Jon measured it (2026-12-24):** the base is 275 mm square and 25 mm thick; the body is 190 mm wide where
  it meets the base and 430 mm high above it (455 in all, as `cone_height`'s 0.46). So the base sticks out
  42 mm past the body square on, 100 at a corner. The top is 40 mm wide, so the body narrows 17.4 mm in
  radius for every 100 mm up. The bumper's bottom is 110 mm off the ground, where the body is 80 mm in
  radius: the cone leans away, so the bumper meets it at its bottom edge. Worked out: a tyre of radius 57
  meets a 25 mm step when its front is about 10 mm over the edge. Square on, that is with the bumper still
  about 60 mm short of the body; corner first, about 35. So the tyres always meet the base first: square on,
  just before `Touch` stops using the sensor (50 mm) and drives on the encoder; corner first, during it.
  Climbing it tips the nose up about 4 degrees (25 mm over the 339 mm wheelbase) and lifts the bumper about
  28 mm, where the body is 5 mm narrower: 5 mm more to drive. Slipping on the step would make the encoder
  count more than it moved, so the touch stops short. The sensor's centre is 120 mm up (Jon): there the
  body is 2 mm narrower than at the bumper's lower edge, so the sensor reads about 2 mm more than the gap.
  **Jon (2026-12-24):** the base won't slide much (big lugs underneath, and a cone always stands on grass or
  dirt), and slowly the soft, grippy tyres go right up it.
  **In the sim now (2026-12-24):** the cone is Jon's: the body narrowing as measured, on its square base,
  turned at random (or `cone_yaw` in a world). The bumper meets the body at its lower edge, the front tyres
  meet it at their own height, and they climb the base's edge where they roll, tipping the robot (4 degrees
  nose up with both on it, 7 over with one). On the base they hold the cone down: pressing on, the tyres
  spin. The bumper sensor reads the body at its own height (120 mm, raised with the bumper). In a straight line it meets the base 57 mm
  short square on, 34 corner first, up to 95 at about 20 degrees; a cone 60 mm or more off the line meets a
  tyre first. Climbing, the wheels turn up to 10% more than they go (`CLIMB_SLIP`, a guess). The park
  course, 8 seeds: every touch claimed within 0.3 mm, none pushed. With 10 to 40% slip instead, each touch
  is claimed 1 to 10 mm short and the mission still thinks it touched: the thing to watch for on real grass.
- **A microswitch on the bumper (Jon, 2026-12-24): benched until real cones.** If touches still come up
  short (slip on the base, or the encoder), replace or add to the VL6180X with a microswitch, which feels
  the contact itself (`touch_range` in the profile, not `touch_from`).
- **Rough grass (Jon, 2026-12-26):** it throws the robot about, and it doesn't track straight. Missions steer to a heading
  20 times a second by the IMU, with GPS course putting north right, so it shouldn't matter. Sim, flat park course, thrown
  by 3, 6 or 10 degrees (sd) every 0.1 to 0.4 m, 12 seeds each: every cone touched, no knocks, but 40% slower at 10. GPS
  corrects north less often then (41% of the time down to 6%), as it only counts driving straight: watch the heading
  error on real grass. "Drive 5 m" curved off by up to 3 m, even on smooth ground: it held its first heading while GPS
  was still finding north. Now, given no heading, it holds the IMU's (`GoDistance`).
- **The hilly park, over 180 seeds (2026-12-26):** 3 runs fell short before the steering trim and 6 with it, which is
  within chance; one run in each tipped over. To look into: the tip-overs, and a decoy tried again and again: on seed 1,
  "no contact after 1.6 m" six times at the same false cone, until it gave up on the real cone 4. After a touch finds
  nothing there, that object should count for less. The steep-hill test also runs out of time on about 1 seed in 50.
- The hilly park is fragile for cone 1: with the sim's chances drawn in a slightly different order (while
  building the cone's base), seeds 1 and 4, or 2 and 5, got stuck on the hill on the way to it and gave up
  on it. Not the cone: worth a look when the hills are next worked on.
- **The wheelbase is 339 mm (Jon measured it, 2026-12-24),** not 324. With the 398 mm above it fits the 4.75 in
  tyres: Jon measured 120 mm front to back and 110 top to bottom, so the weight squashes them 10 mm
  (everything aboard but the rear sensors and the encoder). A squashed tyre rolls
  as if its radius were between the full 60 and the axle's height, 50; the usual rule (a third of the squash
  off) gives 57, or about 1350 counts a metre at 40:1, not 1270. (Measured 2026-12-26: 1365.)
- The GPS box will stick out about 7 mm behind the centre rear sensor's face (estimated): check that it
  isn't in the sensor's view (27 degrees) once it's fitted.
- **Left to build (2026-12-24):** the encoder's magnet on the motor shaft, with a new mount holding its board
  1 mm away; long leads and plugs on the three rear
  VL53L1X, then fit them. Try the centre one first: it's the first test of C14.
  The encoder's mount (Jon, 2026-12-24): not from the chassis rail after all. A new battery tray gets two M3
  bosses on the motor's side, and the mount screws to them: a small piece, quick to reprint until the
  board sits right over the magnet. In the first CAD: the board is 2.2 mm thick and the mount's face is 3.2
  mm from the magnet, so 1 mm between them. The tray's big boss holds the tray to the chassis rails.
  Decided (Jon): no slots, so it can never move; the model is fixed and reprinted until the mount is exactly
  right. It's light and printed back face down, so it's strong. Crawler's printed parts are all ABS.
  First print tried (2026-12-26): the board sits 1 to 2 mm off the magnet's centre, so it's being redone. With a 1 mm
  spacer behind the board, a straight push of about 1 m counted at least 437 up and 463 down (net -26), where about
  1300 one way is expected: it sees the magnet, but not the direction. Before the next print is called right, nearly
  every count in a steady push must go one way.
  Later the same day, after the electronics were switched back on, it did count one way: 1 m pushes by hand gave
  +1199, then +1244, -1230, +1108, -1231 (forward, back, forward, back; Jon stopped on or close to the marks). So
  forward counts up (`encoder_sign` +1), and the +1108 probably lost about 120 counts: still marginal.
  **The new, centred mount works (2026-12-26).** Pushed by hand along a 72" (1.829 m) ruler: 2470 and 2495 forward,
  2502 and 2509 back, every count the right way. So 1365 a metre, within about 1%.
- **The first drives on its own (2026-12-26), "Drive 3 m" at 0.35 m/s, camera off.** On the stand: up to speed in half a
  second and held within 0.02 m/s at 31 to 32% throttle, as the curve said; pause stopped the wheels in about 0.1 s, 3 cm;
  twisted by hand, it steered back both ways. Ending a mission with the wheels turning hasn't been tried. On the basement
  floor, three runs, slack taken up: it held its heading within a degree. By tape 2.98 m, then about 0.5 cm less and 1 cm
  more (than 3 m, or than the first: not sure which), when it thought 3.05, 3.05 and 3.06. So it reads 2% far under
  power, and `counts_per_metre` is now 1390. How far it drifts sideways hasn't been measured.
  At the end the tyres locked and slid a bit on the smooth floor (Jon): the encoder doesn't see that, so it reads a
  little further over 2% while rolling. "Drive" missions could slow down before the end, as driving to a point does.
- **First drive with the camera on (2026-12-26), same mission.** 1 cm past 3 m by tape (it thought 2). It swerved 25
  degrees round a box it would have passed 0.6 m to the side of, and ended 10 to 15 cm right of its line (it thought 28).
  `FarAvoid` took anything nearer than 1.6 m within 24 degrees as in the way; now it must also come within 25 cm of the
  robot's side (`PATH_MARGIN`). That showed up another fault: dodging one tree, it could turn into another beside its nose,
  out of the camera's view (4 random woods in 900). It now looks at what it remembers there first: 1 in 1800, and that
  one only because the sim's body is a circle 44 cm across, when the robot is 25 wide. The robot is 250 mm wide over the front tyres, 245
  over the back, now in the profile (it was a guess of 280).
- **ConeSlayer on a real cone (2026-12-26, basement, standing still).** 20 frames a second, found in every frame at
  about 2, 2.9 and 3.9 m from the camera dead ahead, and 3.9 m off 15 degrees left, 91 to 95% sure. Distance by stereo 2.11, 2.82 and 4.23 m, by
  the cone's size 2.05, 2.79 and 3.87, when it was about 2, 2.88 and 3.88 (taped from
  the back tyre to the cone's base, less 25 cm to the camera, plus a guessed 13 to its middle): size may be better past 3 m. A strip of red
  tape on the floor scored up to 53% (the cut-off is 54), and once 85% in the drive. Yet in that drive it reported the
  cone, 2.5 to 4 m off and 14 to 20 degrees left, only once before the last half second, and not at all in the 6 s
  it stood waiting to go, 5 m off. Not explained (there's no film of that one; other orange things have been moved since).
  **Filmed, the same drive again was fine:** the cone in view and reported from 4.85 m, standing or moving, never lost
  for more than 0.11 s, 64 to 97% sure, always within 65 cm of one spot, and nothing else reported, tape included. No
  swerve for the box; heading within a degree; 7 cm past 3 m and 8 cm right by tape (it thought 5.5 and 3: a degree out
  in aiming it would do that). (With `camera_record` off the detector manages only 1 or 2 frames a second: leave it on.)
- **Films with an overlay (2026-12-26):** `python3 -m autonomy.overlay` (on the desk; needs ffmpeg and Pillow) draws the
  detections, the depth grid, what it steers by and live text on a filmed run. The detector's box is now logged with each
  detection; today's films have none, so they show a line at the bearing instead. That line is right
  of the cone, measured against its red through both films, for two reasons. Always, by 1.2 degrees: the bearing from
  stereo (`cone_detections`) doesn't allow for the lens's centre being 1.1 degrees right of the picture's. And by 3.6 in
  all when the cone is half out of the detector's 40 degrees: it takes the middle of the part it sees. Benched (Jon: it's
  fine): use the calibration's centre; work from the edge it can see; draw the detector's view on the overlay.
- **First real cone touched on its own (2026-12-26), "Touch cone":** the cone about 3.4 m ahead of the camera, basement,
  no GPS, first try (`goals.TouchAhead`: sees it well before it moves, one attempt, no searching). Seen from 3.4 m to
  0.46, 65 to 97% sure. The front sensor picked it up at 183 mm and read steadily down: 145, 102, 66, 47, 30, 18, 7 as it
  was judged touching, by odometer. It dented the cone's side about 25 mm at most: a good solid touch (Jon). The nose rose 5 degrees, from the front tyres climbing the base, probably. It backed
  off 0.5 m; 20 s in all. In the sim, 480 of 480. (Film and logs: `python/logs`, not in git.)
- **Slop in the drivetrain (Jon, 2026-12-26):** the tyres can move about 25 mm without turning the motor, about 34
  counts the encoder never sees. Each change of direction loses up to that, so for `counts_per_metre` take up the
  slack before the start mark and push one way.
  The simulator has it now (`SLOP`, `ROLLING` in `python/crawler/sim.py`; how freely it rolls is a guess). It doesn't
  hurt the touches: over 20 seeds of the park course, flat and on hills, every claimed touch was within 0.4 mm, as it
  was without slop, with the rolling friction from a third to three times the guess on the flat, or 40 mm of slop.
  By then the robot has crept forward long enough to take up the slack. Real cones are still to do.
- **The sensors all dead after a cold start (2026-12-26, three times): found and fixed.** The 3.3 V regulator (J21) feeds
  the IMU, front sensor and encoder, and its SHDN pin (pin 1, low is off) wasn't connected to anything. With 5 V in, it
  gave about 0.7 V out and SHDN read 0 V. Jon could make it fail by plugging the regulator in afresh, and a thumb across
  its pins started it. A 10k resistor from pin 1 to pin 2 (its 5 V input) cured it: the IMU now powers up every time.
  Jon's notes say it's a Pololu D36V6F3, whose page says SHDN can be left open, but it behaves like the older D24V6F3,
  whose page says it mustn't; they share a circuit board and look alike. **Next version of the board: 10k from J21 pin 1
  to the switched 5 V.** The front sensor is only set up when the STM32 starts, so it needs its power by then.
  **The check for it:** a mission won't set off, or carry on after a pause, without the IMU and front sensor
  (`not_ready` in `python/crawler/platform.py`), and one that loses the IMU for half a second pauses until the URC says
  go. If only the front sensor dies on the way, it carries on. The reason is in the log; the URC only shows PAUSED.
  Driving by hand isn't affected.
- **Crawler is fast: about 4 m/s flat out** (worked out from 2300 KV, 3S and about 40:1; Jon says it
  outruns them). The code had 1.6, which would have sent it off at 2.3 m/s when asked for 0.9 (sim).
  Then 4.0, with the throttle held to 40%. Measured 2026-12-26: 4.0 on the stand.
- **The throttle curve (measured 2026-12-26, on the stand, squeezing the trigger slowly):** the motor starts at 7 to 8%;
  20% gives 0.19 m/s, 30% 0.33, 35% 0.40, 40% 0.69, 50% 1.30, 60% 1.95, 70% 2.53, 100% 4.0. Reverse is the same. The code's
  straight line expected 0.48 at 20%, and the old 40% limit wouldn't have reached the 0.9 m/s cruise. Now the controller
  starts from the curve (`throttle_curve` in `python/crawler/config.py`), the limit is 50%, and the sim has the same curve
  (`THROTTLE_CURVE`). The motor is FOC and holds its speed on hills (Jon), so it should hold on the ground too: check.
  The integral had wound up as the robot got going, and overshot 0.9 m/s to 1.28: it's now judged against a speed that
  catches up in 0.4 s (`LAG`, a guess). Sim, park course flat and hilly, 10 seeds each with the motor as measured, 20%
  weaker, 30% stronger, and starting 1.5% later or earlier (with all of the day's changes): 599 of 600 cones, one knocked
  over, touches within 0.6 mm. (Earlier sweeps that day mixed the motors up: the script didn't reset them.)
- **The motor never stalls (Jon, 2026-12-22).** It's a Spektrum Firma 2-in-1: a sensored brushless
  motor with FOC. The tyres spin long before it stops, and it can crawl under 10 mm/s at full torque.
  Built the same day, sim only so far:
  - The sim's tyres spin when it's blocked, with the encoder counting; a cone is pushed along. Worlds
    can have `snags`, rocks and roots no sensor sees.
  - The last 50 mm to a cone is at 3 cm/s (`touch_close_speed`), and stopped wheels don't count as
    contact (`motor_stalls`). Sim: every touch real, cones pushed about 13 mm, 20 to 26 the last one.
  - Stuck is judged from the ranges, the turning and the GPS against the encoder
    (`autonomy/progress.py`), and the distance the tyres spun is taken back out of the position. Sim:
    noticed in about 4 s, no false alarms; before, it spun for 90 m. It can't tell in the open with no
    GPS until it steers. To check at the park: the real GPS's speed was poor at 0.3 m/s, which might
    give false alarms when driving slowly.
  - Fixed on the way: slowing down could throttle backwards across the ESC's deadband, and lurch.
- **Motor/ESC settings (Firma manual; Jon has the programmer box).** Factory: RPM/Throttle Matching on
  (it holds its speed under load: leave it on), forward force 100%, reverse 50%, drag brake 80% at
  rate 4, punch 5, cutoff medium, BEC 6 V. Jon checked them with the box
  (2026-12-26): forward and reverse are both 100%, and were before the full-throttle runs. They stay there: he likes
  that for RC crawling, the code needs them to match, and it limits its own throttle (`max_throttle`, 50%). Drag brake
  level 4 (the box shows levels, the manual percentages): it holds the robot at neutral. Punch 1 or 2 suggested. Measure
  `throttle_curve` after changing any of these. Reverse works at once, with no brake first (Jon): keep it so, the code
  relies on it to back away from cones. It wants a neutral signal at power-up, and
  calibrating to its throttle source: the radio's measured 1000 to 2000 us is what the STM32 sends.
  Below the cutoff it halves the power and stops 10 s later.
- **Steering servo: a Reefs 777, powered straight from the battery (Jon).** The motor's BEC isn't used
  at all, and the board's servo and motor plugs carry only signal and ground (pin 2 of J17 and J18 is
  unconnected), which suits both.
- **Terrain (Jon, 2026-12-22).** The chassis is a Capra built from high-quality aftermarket parts. It
  drives over almost anything the camera can't see, climbs 60 degrees with traction, and sidehills at
  45, though the robot's higher centre of gravity will lower that. Built the same day,
  sim only so far:
  - Obstacles are steps and steepness, not height above level (`depth_sectors`: over 10 cm and 33
    degrees). Before, any slope of 5 degrees or more was an obstacle.
  - `Tilt` (subsumption.py): slows as it leans, never steers across a slope that would lean it past
    `max_lean` (20), and backs straight off what's steeper than `max_climb` (30), then goes round.
    Never turn round on ground too steep to turn on: that's what tipped it over in the sim.
  - The encoder's distance is turned into distance on the map by the pitch.
  - Sim: `hills` in worlds, and the course `park-hills`. It crosses hills to 28 degrees and goes round
    steeper ones, with nothing tipped; the worst lean was 25, beside a 45 degree hill. Just over the limit
    (33) it takes 2 to 3 minutes to get round a 10 m hill. Its tipping angle (35) and grip (40) are guesses.
  - To do on the robot: tilt it sideways by hand to the tipping point and read the IMU, then set
    `max_lean` well under that and raise `max_climb`.
  - **Ledges (Jon, 2026-12-22, to be tried on the robot).** A kerb drop doesn't bother it. It can
    probably climb a vertical 100 mm ledge, but only with a blip of throttle when the rear tyres are
    2 to 3 inches from it, to get them up and over. More than about 10 degrees off vertical, it should
    just climb it. So `obstacle_step` stays at 10 cm for now. Once it's together: drive ledges of known
    heights by RC with the log running, see what the pitch, encoder and throttle do, then set the limits
    (**Record RC**, under Tests, logs RC driving with the throttle; built 2026-12-22, sim only so far)
    and build the blip as a climbing move (the rear tyres' distance from the ledge comes from the encoder).
  - Benched: spotting **drops**. Kerbs don't matter; only a big one (a bank, a wall's edge) would, and
    those aren't seen at all, so keep it away from them. Ledges under about 20 cm
    are only seen from 0.8 m. The sim's cone detector ignores hills, which can hide a real cone.
- **What counts as touching a cone (2026-12-22, check the event's own rules).** Any part of the robot
  counts (Jon), but Jon thinks the cone's base doesn't: aim to touch its body. RoboGames' page (as a
  web search quoted it; the page itself wouldn't open) says a bonus cone that is moved or knocked over
  doesn't count, though tipping one is fine if it stays put. It says nothing about the base. So:
  the push (`touch_press`, 10 mm, plus errors) may cost a bonus if the cone slides. The base also
  sticks out past the body, so the tyres may reach it first. The bumper's bottom is about 105 mm up,
  well above the base. Cones stand on dirt or grass and don't slide easily (Jon), so 10 mm may be fine.
  Measure on a real cone: how far the base's edge is from the body, level, at the sensor's height.
  Jon expects the big soft tyres to roll up onto the base. To try: does it, at touch speed, without
  stalling or shifting the cone, and does the gap still come out right with the nose raised?
- **The turning radius can be measured now (2026-12-20)**, in RC form: the axles, links and
  steering are the ones the robot will use. Wheelbase 339 mm (Meus Racing links), about 50
  degrees of lock (the servo reaches it), 4.75" tyres; that predicts 0.28 m at the rear axle, and
  `turn_radius` is 0.31 until measured. To measure: on a grippy floor, mark the middle of the rear
  axle (chalk or a marker under the diff), drive at least one full circle slowly at full lock,
  halve the diameter. Do both directions; use the larger if they differ by more than a few cm,
  else the average. Caster and tyre scrub may add a little. Also worth writing down: the outside
  front tyre's circle, the widest it sweeps.
  **Measured (2026-12-26), about three circles each way at full lock by RC, on a hard floor.** The servo's horn was loose
  the first time: Jon's tape, middle of the rear axle, gave 34" across turning left and 37" right. Tightened: 34" and
  35", so 0.43 and 0.44 m, and `turn_radius` is 0.44. Jon's pictures show the tyres at about 50 degrees both ways, which
  with no slip would be 0.28 m: it turns like 37 to 38 degrees (`MAX_STEER_DEG`, 37), as the locked wheels make the
  front slide outwards.
  **Straight ahead (2026-12-26):** at 1500 us it pulled 2 to 2.7 degrees left. Jon moved the horn one notch and adjusted the
  link (the horn is Loctited). Now four 2 m runs, hands off, gave 1.1 to 1.4 degrees right, the same both ways along the
  floor and whichever way the wheel was last turned, so there's no steering slack to speak of. The rest is trimmed in
  software: `steering_trim` is 3 (1515 us), and the sim's steering is off by as much. RC has its own trim in the
  GT5: L15, which takes effect once the wheel is moved. Four more runs by RC at 1515: 0.2 to 0.3 degrees right, under 2
  degrees of turn in 2 m or so. Circles since, by the encoder: 0.53 m left, 0.55 right, as before, so `turn_radius` stays.
  **The motor turns further than the robot goes in a turn:** every wheel is locked to every other (both differentials
  and the transfer case, Jon), so they scrub. At full lock the encoder gave 20 to 27% too far (0.52 and 0.55 m with the horn tight). The
  odometer now takes that off (the cosine of the steering angle fits within 4%), and the sim does the same as the robot.
  Other ground will scrub differently. In the sim it made no clear difference to the cones: GPS and the
  camera make up for it.
- **Roz's viewer** could be replaced by the shared one in `viewer/` (ask before touching Roz).

## Later: moving Roz to the shared controller

Discussed 2026-12-18. Roz stays on its own controller for now, and work on Roz carries on in its
own repo: it needs much more on-floor testing and baselines first. The new features designed here
(run tracking, logging, video, the URC trigger) go into the crawler code only, made generic where
that makes sense, so Roz gets them essentially for free when it moves over. The plan, when it's
time:
- Sim first: measure the engine's tick cost on Roz's Pi Zero 2 W; build a Roz platform around its
  gait, IK and servos; run Quick Trip on the engine in Roz's sim and compare with Roz's walking
  metrics (`roz.analyse`, its task 2 baselines).
- Then Wander (a new goal), then Roz's stuck detection as a monitor and its escape as a goal,
  keeping their logic and checking against the sim results in Roz's work list.
- Keep Roz's old navigators selectable until the new path matches them on the floor.
- Generic changes it needs: a sideways component in the motion command; range sensors that move
  (on Roz's head); an indoor position estimate behind the platform. Keep Roz's separate logger
  process and desktop receiver: right for a Pi Zero.
- Decide where the shared code lives (its own repo, or copies checked by a test) before Roz uses it.
- Roz gets the away-from-home WiFi and the phone clock (above) with the move.
- It's Roz's work-list task 16a ("Behaviour architecture") done with the shared engine.
- **Character (personalities), discussed 2026-12-25.** Roz's character layer (the Claude Doc
  "Roz character") is built on the shared engine after the move, as pluggable personalities
  chosen per run (a flag, or the URC between missions). Crawler runs with none. The generic
  pieces in `autonomy`, without Roz's names:
  - **Expression:** a second output beside the `Intent`: body offset, head look, tail, light
    colour and pulse, gait speed and stride scales. Plus `Platform.express(expression)`, a no-op
    by default, so Crawler is unchanged.
  - **A character hook in the Brain:** mood state updated from the `Snapshot`; a monitor that
    pushes mannerism goals (stop-and-go, approach, sleep); and a reaction layer just above the
    Navigator, so every safety layer outranks it.
  - **Determinism:** a personality's randomness comes from a seeded generator, with the seed in
    the log header, so replay still matches. Mood and the active mannerism go in the cycle log.
  - **A "none" personality** that must log the same as no character layer at all.

  The personalities and Roz's `express()` (body IK within its body limits, neck, tail, a planned
  NeoPixel strip on the head) come with the Roz platform.

  Roz's camera will be an Arduino Nicla Vision (OpenMV) on the Pi Zero's USB, doing person and
  motion detection on the camera. Its reader follows `crawler/perception.py` and `oak.py`: its
  own process, giving `Detection`s.
