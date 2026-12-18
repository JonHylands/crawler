# Run timeline viewer

One page, `timeline.html`, for finding out why a robot did something on a run. It works for any
robot that writes the cycle log format (`cycle-log-format.md`): Crawler, and anything else the
shared controller (`python/autonomy`) runs, writes version 2; Roz writes version 1. The viewer
started as Roz's (`Roz/viewer/`). This copy shows Roz's runs as that one does, and everything
else from what each log's header describes.

## Using it

Open `timeline.html` in a browser (`file://` is fine), and pick or drop files: cycle logs
(`logs/runs/*.jsonl`), text logs (`logs/*-<robot>.log`), or both. With both, the text log's lines
are lined up with the run by the shared millisecond clock, and lines from 15 s either side are added
for context. The run menu lists every run found: cycle-log runs first, then each run in the text
logs.

Served over HTTP, it can open files itself: `timeline.html?file=samples/a.jsonl&file=samples/b.log`.
For example, from the repository's root:

    python3 -m http.server 8000      # then open http://localhost:8000/viewer/timeline.html?file=samples/2026-12-17_16-42-38_Yard-loop.jsonl&file=samples/2026-12-17-crawler.log

- **One row per second.** Bands show each signal's min to max in that second. Click a second (or
  press → / Enter) to expand it into its cycles; click a cycle for every logged value. ↑ ↓ move
  the selection; ← collapses.
- **Lanes.** The mission; the navigator state (for the shared controller, the goal on top of its
  stack, with its phase); the reflex in control (`dec`, coloured by name); the range lanes; the
  signal lanes; volts; and the events. The header's `range_lanes` and `lanes` say which and how. A
  range lane shows the nearest of its sensors, orange under its trigger (the dashed red line).
  Lanes without data in a run are hidden. **compact** (toolbar) keeps only the time, mission,
  navigator, reflex and events, for a narrow screen such as a tablet.
- **Find** (top bar) jumps to the next event containing the text; Shift+Enter goes back. For
  example, `Failed` or `Signal`.
- **Run summary** (Summary button, Esc, or nothing selected): the run's figures. For any robot:
  running and paused time, the result, the mission's objectives touched and when, the score, the
  cycle timing, errors, goals started, failed and abandoned, signals (interrupts), time each reflex
  was in control, escapes, the estimated path and speed, marks, and for a simulated run the true
  path, how far the estimate was from the truth (worst and at the end) and bumps. Blue values jump
  to the first instance. Each figure is checked (✓ ⚠ ✗), and the worst is the run's verdict, in
  the summary bar and the run menu. `python3 -m autonomy.analyse` gives the same figures from the
  command line (change both together). Roz's runs get Roz's own figures and
  verdict instead (they match `Roz/python/roz/analyse.py`).
- **Notes** (in the run summary): the quick verdict (good, meh, bad), completed, a count of
  interventions, and what should have happened, the setup and what did happen (on a phone, the
  keyboard's microphone dictates). Viewing a run from the robot (live, its run list, or
  `?file=runs/...`), **Save notes** saves them on the robot beside the log, as `<run>.notes.json`.
  Otherwise **Download notes** saves the file, to put beside the `.jsonl`. Notes dropped in with a
  log are read too. The verdict and the rest show in the figures, and a bad verdict or a run not
  completed marks the run.
- **What the run was**: its experiment (in the summary bar), the code version (and whether it had
  uncommitted changes), where the clock came from, and the battery at the start, from the header.
- **Marks**: "look here" events (teal), from the **Mark** button while live (later, the URC).
- **Robot's runs** (shown when the robot served the page): the runs it has kept, newest first,
  with their experiment and verdict. Click one to open it and add notes.
- **Compare runs** puts every loaded run's figures side by side and copies them as a Markdown table.
  Roz's and Crawler's runs can be compared together; each fills in its own rows.
- **Map** (top right). The estimated path (dashed purple) and the robot at the focus cycle (the
  selected cycle, else the hovered row, else the newest in view), drawn from the header's `body`
  (a car with its front wheels turned by the steering; Roz from its servo goals). It also shows
  its range rays (orange for something in range, red under the lane's trigger), and what the
  detector saw that cycle (rings). For simulated runs it draws the world (walls, trees and posts,
  rough ground, cones and decoys), the true path (solid blue) and bumps (red). The estimate is
  shifted to start where the truth does, so the gap between them is the error (the legend gives
  it). Logs in the `enu` frame are drawn north up. Scroll to zoom, drag to pan, double-click to
  fit, click the path to go to that cycle. **follow robot** keeps the robot in the middle.
- **Replay** plays a run back in real time (or 2× to 10×) from the selected cycle, moving the
  timeline and the map as if it were live. Space starts and stops it.
- **Live** follows a run as it happens, from a stream of the same records (server-sent events at
  `/stream`). The shared controller serves the viewer and the stream from the robot itself
  (`python/autonomy/live.py`): on Crawler, open `http://<robot>:8765/` on a phone, tablet or
  laptop on the robot's network (the shared WiFi, or the Pi's access point outdoors). It goes live
  at once, and a viewer that joins mid-run gets the run so far first. In the simulator,
  `python3 -m crawler --sim --live --mission "Park course"` runs in real time and serves it at
  `http://localhost:8765/` (`--live-host 0.0.0.0` for a tablet on the LAN). Roz's runs come
  through its receiver on a desktop (`python3 -m roz.receiver --live`). Scrolling up stops
  following the newest second; scrolling to the bottom starts again.
- **Roz only**: the suspected phantom obstacles (◀ suspect ▶, and their magenta events), the
  nose-down pitch setting, the gait and servo tables, and `.notes.json` files with hand-entered
  figures (see `Roz/python/roz/analyse.py`). The toolbar hides them for other robots' runs.

## Adding a robot

Have it write the format: with the shared controller, that's done (`python/autonomy/cyclelog.py`),
and the robot's `Platform` can add to the header (`log_header`: its `body`, a simulator's `sim`),
choose its range lanes (`log_range_lanes`) and add fields to each cycle (`log_cycle`: a
simulator's `true` and `bump`). Then check it here. Only a robot that needs analysis of its own,
as Roz has, needs code in the viewer.

## Samples

`samples/`:
- `2026-12-17_16-42-38_Yard-loop.jsonl` and `2026-12-17-crawler.log`: Crawler in the simulator,
  driving the Yard loop (five waypoints round a yard).
- `2026-12-15_09-30-10_wander.jsonl` and `2026-12-15-roz.log`: Roz's sample (a Random Walk run
  with a phantom-obstacle turn at 09:30:40), copied from `Roz/viewer/samples/`.

Make more with the simulator: `cd python && python3 -m crawler --sim --mission "Park course" --log-dir logs`.

## Checking a change

There's no build step and no test runner for the page. Load the samples (both robots) and look,
or in headless Chrome:

    google-chrome --headless=new --window-size=1600,1000 --virtual-time-budget=8000 \
        --screenshot=/tmp/shot.png "http://localhost:8000/viewer/timeline.html?file=samples/2026-12-17_16-42-38_Yard-loop.jsonl"

A Roz run should look exactly as it does in `Roz/viewer/timeline.html`: compare the two
screenshots. On 2026-12-17 the only difference was the map's "follow robot" label.
