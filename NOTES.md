# Notes: benched work and open questions

Decisions and ideas that aren't in the code yet. Newest first within each section.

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
