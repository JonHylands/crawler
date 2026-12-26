# The cycle log format (version 2)

The cycle log records every control cycle of a mission run, for the run timeline viewer
(`timeline.html`) and for exact replay (`python/autonomy/replay.py`). Any robot can write it.
The shared controller (`python/autonomy/cyclelog.py`) writes version 2 for every robot it runs
(Crawler today). Roz writes version 1 (`Roz/docs/cycle-log-format.md`), which the viewer still
reads. Version 2 is version 1 plus a header that describes the robot, so the viewer needs no
robot-specific code to show a new one.

Change the writer and the viewer together, and bump `version` when a field changes meaning.
Readers treat a missing field (or `null`) as unknown, not zero, and skip record kinds and fields
they don't know.

## File

- JSON Lines: UTF-8, one JSON object per line.
- One file per mission run: `logs/runs/YYYY-MM-DD_HH-MM-SS_<mission>.jsonl` (local start time).
- Every record has `k`, its kind: `run` (the first line), `c` (a cycle), `ev` (an event), or
  `end` (the last line, if the run finished cleanly; a crash leaves it out).
- Every record has `ms`: milliseconds on the controller's clock. On a robot that's the monotonic
  clock the text log's third field uses, so the two logs line up. In a simulator it's sim time,
  and the text log uses it too.
- **Distances are millimetres**, angles degrees, speeds m/s.

## `run`: the header

What the viewer reads, beyond version 1's `ms`, `start` and `mission`:

| Field | Meaning |
|---|---|
| `version` | 2 |
| `robot` | The robot's name (`CRAWLER`). Version 1 logs have none: they are Roz's. Roz's own analysis (phantom obstacles, gait, its figures and verdict) runs only on Roz's runs. |
| `cat` | The mission's URC category. |
| `cycle_ms` | The control cycle, ms. |
| `frame` | `enu`: `x` east, `y` north and compass headings (0 north, 90 east). Without it, Roz's frame: yaw 0 along +x, 90 along +y. |
| `ranges` | The range sensors' names, in the order of every cycle's `rng`. |
| `range_info` | Each sensor's fixed details, in the same order: `name`, `bearing` (degrees from the nose, + right), `max_range` (m), `fov`, `kind` (`tof`, `depth`, `bumper`), `ahead` (m ahead of the pose's point). The map draws the rays from these. |
| `range_lanes` | The timeline's range lanes: `{title, of: [sensor names], hi, lo, marks}`. A lane shows the nearest of its sensors. `marks` are thresholds in mm; the first is the trigger (orange or red under it). Without it, one lane per sensor, with Roz's thresholds. |
| `lanes` | The other signal lanes: `{key, title, lo, hi, circ, zero, places}`. `key` names a field of the `c` record. `circ` means it wraps at 360 (headings); `zero` draws a line at 0. Without it, Roz's lanes (pitch, heading, fwd, rot, zone). |
| `body` | The robot from above, for the map: `{kind, length, width, front}` in mm, with `front` the distance its front is ahead of the pose's point. Kind `car` adds `wheelbase` (front axle ahead of the pose's point, which is the rear axle) and `max_steer` (degrees); the front wheels turn with the cycle's `steer`. Without it, Roz, drawn from its servo goals. |
| `volts` | The volts lane's scale `{lo, hi, low}`. Without it, Roz's 3S pack (low under 9.6 V), else the data's range. |
| `sim` | Simulated runs only: `{world}`. The world, in mm: `walls` `[x1, y1, x2, y2]`, `posts` `[x, y, r]` (round things that block: trees, posts), `areas` `[x, y, r]` (patches that don't block: rough ground), `marks` `{x, y, name, kind}` (cones, decoys), `start`. |
| `definition`, `profile`, `summary` | For replay: the mission's definition, the robot profile it ran with, and the mission's summary at the start. |
| `id` | The run's id: its file name without `.jsonl` (`2026-12-18_09-35-19_Park-course`). Its notes are `<id>.notes.json` beside it. |
| `code` | The code that ran: `{commit, dirty, branch}` from git (`dirty`: there were uncommitted changes). Missing if the code isn't a git checkout. |
| `clock` | Where the computer's clock came from: `ntp`, `gps`, `phone` (set from the web URC's phone), `unsynced` (a Pi with no network can be far out), `sim`, or null (can't tell). |
| `experiment` | The experiment the run belongs to, set before the session and kept for later runs: `{id, purpose, set}` (`python/autonomy/runinfo.py`). |
| `wall_ms` | The computer's clock at the header's `ms` (Unix ms): what matches a phone's video to the run. |
| `volts_start` | The battery at the first cycle, when the platform reads it. |
| `config` | The robot's own settings (Crawler: `crawler/config.py`'s `CrawlerConfig`, every field). |

## `c`: one control cycle

The fields the shared controller writes. Version 1's fields (`fwd`, `rot`, `rng_avg`, `goal` and
so on) are Roz's.

| Field | Meaning |
|---|---|
| `n` | Cycle number in this run, from 0. |
| `mt`, `run` | Mission time (s; it doesn't advance while paused) and whether the mission was running (not paused) this cycle. |
| `nav` | What the robot is doing: the goal on top of the goal engine's stack, with its phase (`Touch (creeping)`), or `By hand` (a person is driving by RC), `Paused`, `Finished`, `Idle`. The timeline's navigator lane shows it. |
| `dec` | The reflex in control this cycle (`far avoid`, `bumper`, ...), or null when the navigator is in control. |
| `spd`, `hdg`, `why` | The final command: speed (m/s), heading to hold (compass), and its reason. |
| `heading`, `pos`, `sigma` | The pose estimate: heading, `[x, y]` (mm, in the header's `frame`), and its 1-sigma position error (mm). |
| `local` | Dead reckoning alone, `[x, y]` mm. |
| `tgt`, `tgt_pos` | The mission's current target and where the estimate puts it (mm). |
| `t`, `mode`, `yaw`, `pitch`, `roll`, `odo`, `speed`, `steer` | The platform's readings: its time (s), safety mode, the IMU (degrees, the IMU's own yaw), odometer (m), measured speed (m/s), steering (-1..1, + right). |
| `rng` | The ranges in mm, in the header's `ranges` order. Null: nothing within the sensor's range (or the sensor missing this cycle). A cycle whose sensors don't match the header's also carries them all in `rng_x`. |
| `det` | Detections: `[kind, bearing, mm, confidence]`, and perhaps a fifth: `[left, top, right, bottom]`, its box in the camera's picture, 0 to 1. |
| `gps` | A new GPS fix this cycle: `{t, lat, lon, sats, quality, hdop, speed, course}`. |
| `volts` | Battery volts, when read. |
| `thr`, `str`, `rc_thr`, `rc_str` | Crawler: what the speed controller and the steering servo were sent, and the RC transmitter's sticks, in percent (-100..100; null: no pulse, or the transmitter isn't heard). |
| `true`, `bump` | Simulated runs only: the true pose `[x, y, heading]` (mm, degrees), and `true` if the body hit something since the last cycle (pressing gently on a cone, which is how a cone is touched, isn't a hit; knocking one over is). |
| `out` | The brain's record (the goal stack, intents, events): what replay compares. |

The brain is given the sensors exactly as they are logged (rounded), so a replay gives it the same
input and must make the same decisions, cycle for cycle (`python3 -m autonomy.replay RUN.jsonl`).

## `ev`: an event

`{"k": "ev", "ms": 2150, "src": "Engine", "msg": "Succeeded Go toward A: within 1.5 m"}`

Every text log line written while the run is open, with the same `src` (the text log's owner
field). The goal engine's lines are `Start <goal>`, `Succeeded|Failed|Abandoned <goal>: <reason>`,
`Signal <condition>: <reason>` and `Mission start: <name>`. The viewer colours them as goal
changes, errors (failed) and interrupts (signals). An event belongs to the first cycle stamped at
or after it.

`src` `Mark` is a mark: someone said "look here" (the viewer's Mark button, later the URC's). Its
`msg` is the text given, or `look here`.

## Notes on a run: `<id>.notes.json`

Beside the log, all optional, written after the run (the viewer's notes panel, or by hand):
`verdict` (`good`, `meh`, `bad`), `completed` (true or false), `interventions` (a count), `expect`,
`setup` and `comment` (text), plus Roz's `test`, `floor`, `measured_mm`, `snags` and `stuck`. The
robot adds `updated`. `python/autonomy/runinfo.py` checks them.

## Videos: `../videos/`

Camera recordings of runs, each with a `.json` that says when it was filmed, on this log's clock or
the computer's. See `python/autonomy/recording.py`.

## `end`: the run finished

`{"k": "end", "ms": 62700, "cycles": 1243, "dropped": 0, "reason": "sim ended", "result": "succeeded: all objectives done"}`

`cycles` is how many `c` records were written, `dropped` how many were lost (0), `reason` why the
run ended, and `result` the mission's result (null if it didn't finish). `summary` and `world`
hold the mission's and the world model's state at the end.
