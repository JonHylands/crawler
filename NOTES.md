# Notes: benched work and open questions

Decisions and ideas that aren't in the code yet. Newest first within each section.

## In progress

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

**Still to build:** the URC trigger and the URC's mark button (urc-large), with the mode logged in
the header and trigger releases as events; setting Crawler's clock from GPS (`clock: gps`); video
(matching clips to runs, the clapperboard QR code, playing a clip beside the run in the viewer);
a metrics script for Crawler's baselines, like Roz's `roz.analyse`.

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

   A baseline is an experiment marked as one, with its metrics table pasted in (a metrics script
   for Crawler, like Roz's `roz.analyse --markdown`). Later experiments name the baseline they compare against. Experiment
   files point to logs by name: logs stay out of git, and travel by Dropbox or the receiver.

**During a run: marks.** A mark button on the URC's run screen drops a timestamped "look here"
event into the log; the viewer lists the marks and jumps to them. In hold-to-run, a trigger release
is logged as its own event, so the viewer shows which pauses were the operator letting go.

**Video.**
- **Storage:** a dedicated videos folder in Dropbox (about 1.7 TB free), set to online-only on
  machines with small disks. Not in git. GoPro clips come with low-resolution copies (`.LRV`):
  those could stay synced everywhere for the viewer, and the full files online-only.
- **Cameras:** a GoPro on Crawler's rollbar, above the OAK-D Lite, for the robot's view; sometimes a
  phone from outside, for what the GoPro can't see (bumper contact, wheels).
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
  from.
- **In the viewer:** drop a clip in beside its run and they play together. Clicking a cycle seeks
  the video; playing the video moves the timeline.
- **Later:** draw ConeSlayer's detections over the GoPro frames (the views nearly match, after
  measuring the GoPro's position once; its Linear mode removes most of the fisheye). That's the
  first experiment for the benched cone servoing below. Crawler could also start and stop the GoPro
  over Bluetooth at mission start and end.

**The URC trigger (urc-large work; see its `docs/next-steps.md`).** A single hold button on a cable
plugged into the URC that's in control, with a second line that tells the URC it's plugged in. Both
are active low with pull-ups, as on the old MicroPython URC (`../urc/code/rover_window.py`), which
already does hold-to-run (`MissionRun` in `robot_session.py`): port its logic. Two of its rules to
keep:
- the trigger must be released once after the mission opens before it can start the robot;
- paused is repeated every second, running never, so after a lost link the robot stays stopped
  until the trigger is pressed again.
- **The plug sets the mode:** trigger plugged in means hold-to-run, for competitions; no trigger
  means touch mode, tap to pause, as today, for casual testing. Press-to-stop is not planned.
- **The mode is fixed when a run starts.** Unplugging mid-run counts as a release: the robot
  pauses, and the URC does not drop into touch mode. Plug it back in and hold, or end the run.
- **Any fault reads as "not held":** with both lines active low, a cut button wire reads released
  and a cut detect wire reads unplugged; both pause.
- **Starting in hold-to-run:** the mission starts paused, as now, and holding the trigger sets it
  going. The URC never sends go without the button held.
- **Losing the URC:** in hold-to-run, the URC sends HELLO more often, and the robot's link timeout
  drops from 6 s to about 1 s for the run.
- **Touch mode:** pause on touch-down anywhere on the run screen's large area, at once, however
  long the press (a panicked press is often held). The mark button is separate, in a corner, so a
  long press never has to mean anything but pause.
- **Still to check:** whether Crawler's STM32 acts on a pause straight from the bridge
  (`URC_STATE`), rather than waiting for the Pi to pass it on. It should, so a stuck Pi can't delay
  a stop.
- A second URC can't stop the robot today: only the controlling URC's packets reach the robot
  (`autonomy/control.py`). The trigger is on the controlling URC, so that's fine. "Any known URC
  may pause; only the controller may start" would still be a good rule to add one day.

## Benched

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

**Why the phone:** it's always in Jon's pocket, so for casual testing it beats URC-LARGE. The web
URC already runs in a phone browser; the round URC leaves most of the screen free for more.

**The phone page:** the web URC plus:
- Spoken announcements from the run's events ("cone 3 touched", "stuck, escaping", "battery low"),
  using the phone's own speech, which works offline. The cheapest and maybe most useful piece.
- Mark, verdict and voice notes into the run log (Chrome's speech-to-text).
- A camera viewfinder, record and still buttons. Each clip's start and stop goes in the run log, so
  clips match runs with no clapperboard. Browser video is lower quality; the GoPro stays the good
  camera. Video goes from the phone to Dropbox, never through the robot (Roz's Pi Zero).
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

## Open questions

- **Park course seeds 3 and 4 bump about 90 ticks** (pressed against something), in the sim.
  Older than the far-avoid memory change; not looked into yet.
- **"Wall run" is listed under Courses on the URC.** It's a sim test (`worlds/wall.json`); on the
  robot it would drive 4.5 m east and 12 m north, then home. Could move somewhere sim-only.
- **Config values marked GUESS** in `python/crawler/config.py` need measuring on the robot: the
  dimensions and turning radius, the camera's position, the encoder's counts per metre (the "Drive
  5 m" mission is for this), the encoder, IMU yaw and steering signs, and the GPS port. The rear
  range sensors are settled: -135, 180 and +135 degrees.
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
- It's Roz's work-list task 16a ("Behaviour architecture") done with the shared engine.
