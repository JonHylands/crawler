# Working on Crawler

Crawler is one of a family of robots (Crawler, Roz, and future ones). They share one set of tools:
the autonomy engine, the URC, the simulator and the run viewer. Generalise; don't hard-wire one robot.

- `python/autonomy/`: the shared controller (goal engine, reflexes, cycle log, live viewer
  server, web URC). Keep robot-specific names out of it.
- `python/crawler/`: Crawler's own code, behind a `RobotProfile` and a `Platform`: the platform,
  the sim (which runs the real STM32 firmware), config, missions, sim worlds.
- `viewer/`: the run timeline viewer for any robot, grown from Roz's `viewer/timeline.html`. The
  shared cycle-log format is in `viewer/cycle-log-format.md`. Behaviour particular to one robot is
  switched on by what the log's header describes.
- Reference implementations live in sibling folders: `../urc-large` (URC protocol, ESP32 peer,
  web URC) and `../Roz` (its STM32 head, control handover, original viewer and receiver). Before
  writing robot code, check whether one of them already solved it. Files copied from them should
  stay identical to the original (a test checks `control_table.py`).

## How to work here

- Work on `main`. Ask before making a branch.
- Commit and push only when asked.
- No audio (mp3, wav) in git.
- Don't change the Roz repo without asking. Roz work carries on in its own repo as usual, but the
  new run-tracking, logging, video and URC-trigger features are Crawler only (generic where that
  makes sense): Roz gets them when it moves to the shared controller (see "Crawler Shared
  Controller Plans" in the knowledge graph).
- Don't print secrets: `../urc/code/secret.py` may hold WiFi credentials.
- Test in the sim: `cd python && python3 -m pytest -q tests`. Check behaviour with several seeds
  (`python3 -m crawler --sim --mission "Park course" --seed N`). Watch a run live with `--live`.
- Work is planned in Jon's knowledge graph (personal-knowledge), not in files here: start at the
  "Crawler Project" node. Status, tasks, decisions, benched ideas and lessons go there; don't start
  new notes files in this repo. Look there before suggesting new work.
- Files that describe the code (the READMEs, `viewer/cycle-log-format.md`) stay here and change with it.
