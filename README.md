# Crawler

Crawler is a robot for exploring outdoors on its own, built on an RC rock crawler that can handle rough
ground.

![Crawler, a four-wheeled robot with big soft tyres and a stereo camera, on wood chips beside a rock](docs/images/crawler-outside.jpg)

It's given places to go, and finds its own way there and back: working out where it is, steering
around what's in the way, staying off slopes that would tip it over, and getting itself free when it's
stuck.

One thing it's built to do is compete in RoboMagellan and RoboColumbus, contests where a robot crosses
open ground to orange traffic cones and touches them. GPS only gets it to within a few metres of a
cone, so it has to spot the cone with its camera, drive up to it and touch it gently.

This repository has all of it: the robot's controller, the firmware, the circuit board, a simulator
that runs the real firmware, and a viewer for finding out afterwards why the robot did what it did.

## Where it's at (December 2026)

The robot has been rebuilt, with a new controller. **On 26 December 2026 it drove on its own for the first
time,** and touched its first real cone: it saw the cone from about 3.4 m away, drove up to it, touched it
and backed off.

That was indoors, on a smooth floor and without GPS. Still to come:

- **Outdoors:** fitting the GPS, then real cones on grass.
- **Whole courses, hills and getting unstuck:** these work in the simulator, but haven't been tried on the
  robot.
- **The three range sensors at the back:** not fitted yet.

The photo is from July 2024, before the rebuild.

## The robot

| | |
|---|---|
| Chassis | An RC rock crawler based on an Axial Capra, built from high-quality aftermarket parts. The robot has four-wheel drive, 339 mm wheelbase, 4.75" soft tyres, brushless drive motor. As an RC truck it climbs 60° where there's grip |
| Motor | Spektrum Firma 2-in-1 brushless crawler motor and ESC, geared about 40:1, on a 3S LiPo. Full torque at a crawl |
| Steering | Reefs RC Triple7 servo |
| Main computer | Raspberry Pi 5: the controller, in Python |
| Real-time board | STM32F405 (WeAct), in MicroPython: servos, sensors and the safety rules |
| Camera | OAK-D Lite: finds cones and measures depth, on its own processor |
| Position | Adafruit Ultimate GPS, BNO085 IMU, and a quadrature encoder on the motor |
| Close range | A VL6180X in the front bumper, and three VL53L1X at the back |
| Radio | An RC receiver, and an ESP32-S3 for the URC |

The **URC** (Universal Robot Controller) is a handheld remote for picking a mission, starting and
pausing it, and watching how it goes. A phone's browser can do the same job.

## How it fits together

```mermaid
flowchart LR
    URC[URC remote] -- ESP-NOW --> ESP[ESP32-S3]
    ESP --> STM
    RC[RC transmitter] --> STM
    IO[IMU, encoder,<br>range sensors] --> STM
    STM[STM32<br>safety rules, 50 Hz] --> OUT[Steering and motor]
    STM <--> PI[Raspberry Pi 5<br>controller, 20 Hz]
    OAK[OAK-D Lite<br>cones and depth] --> PI
    GPS --> PI
    PHONE[Phone or tablet] <-- WiFi --> PI
```

The Pi decides where to go, but **the STM32 has the last word on whether the robot moves**:

- **No mission chosen:** the RC transmitter drives.
- **Mission chosen, but waiting for GO, or paused:** the robot stays still, and the RC transmitter is
  ignored.
- **After GO:** the Pi drives, as long as its commands keep coming. If they stop for a quarter of a
  second, or the remote goes quiet for 6 seconds, so does the robot.

## How the controller works

Twenty times a second, the controller goes through the same steps:

```mermaid
flowchart LR
    S[Sensors] --> E[Where am I?<br>estimator]
    E --> W[What's around?<br>world model]
    W --> G[What am I doing?<br>goal stack]
    G --> N[Which way, how fast?<br>navigator]
    N --> R[Is that safe?<br>reflexes]
    R --> M[Steering<br>and throttle]
```

**Where am I?** Between GPS fixes, the encoder and IMU track each movement smoothly. GPS slowly
corrects the drift, and driving straight teaches the robot which way north is. A fix that jumps too
far from where the robot should be is ignored.

**What's around?** The camera's cone sightings become objects on a map, each with a confidence that
grows as it's seen again. The map also remembers places where the robot got stuck, and how far
the cones' listed positions are from where they really turned out to be.

**What am I doing?** The robot keeps a stack of goals. Some are simple, such as driving to a
waypoint. Others are made of smaller ones. To touch a cone in a contest, for example, it works through
these:

1. **Go toward** where the cone is listed.
2. **Search** the area until the camera sees it.
3. **Approach**, slowing down.
4. **Touch** it. The bumper sensor can't tell contact from a near miss, so the robot measures the gap
   from about 50 mm and drives that distance by the encoder.
5. **Back off**, and choose the next cone.

Each goal can have a time limit, and every goal in the stack is checked on every step, so the robot
notices if it has already done what it set out to do. If it gets stuck, a **Get unstuck** goal goes on
top. When that's finished, the goal underneath carries on. In a contest, the order of the
cones isn't fixed either: after each one, the mission works out which of the rest are worth the time and the best route
through them, and keeps time in hand for the final cone.

**Is that safe?** Reflexes can overrule the goals at any moment. The first one in this list with
something to say takes control:

| Reflex | When | What it does |
|---|---|---|
| Failsafe | paused, on RC, or the link is lost | stops |
| Bumper | something is touching or nearly touching the front | backs away |
| Tilt | too steep, or leaning too far | turns down the slope, or backs off it |
| Close avoid | something is close ahead | slows down and steers away |
| Far avoid | the depth camera sees something in the way | steers to the side with more room |
| Geofence | leaving the allowed area, if one is set | turns back |

The idea comes from subsumption robots, in particular David Anderson's. A goal can tell the reflexes
what to ignore, or the robot would shy away from the very cone it's trying to touch.

**Every decision can be replayed.** The controller's decisions depend only on what it logs. A run
from the field can be played back at a desk, through the same code for the same decisions, or
through changed code to see what would have been different.

## Try it in the simulator

The simulator runs the STM32's real firmware against simulated hardware. You need Python 3, but
no robot:

    cd python
    python3 -m crawler --list                           # the missions
    python3 -m crawler --sim --mission "Park course"    # touch six cones, as fast as it will run
    python3 -m crawler --sim --web                      # drive it from a browser: http://localhost:8080/
    python3 -m crawler --sim --mission "Park course" --seed 3 --svg run.svg    # draw the path it took

Each run is logged in `python/logs/runs`. Open the log in `viewer/timeline.html` to step through what
the robot saw, what it decided and why.

The tests need `pytest`:

    python3 -m pytest -q tests

## What's where

| Folder | |
|---|---|
| [`python/autonomy`](python/autonomy) | The controller. It knows nothing about Crawler, so other robots can use it |
| [`python/crawler`](python/crawler) | Crawler's own part: its hardware, sizes, missions and simulator |
| [`stm32f405`](stm32f405) | The STM32's firmware and safety rules |
| [`esp32s3`](esp32s3) | The radio bridge to the URC |
| [`viewer`](viewer) | The run viewer, and the log format |
| [`kicad`](kicad) | The main board's schematic, layout and gerbers |
| [`experiments`](experiments) | What was tried, and how it went |
| [`rpi4`](rpi4), [`squeak`](squeak) | Early camera tests, and a bundled Squeak Smalltalk, from 2024 |

**Read next:** [the controller's README](python/README.md) for running it, setting up the robot and
adding a new one; [the STM32's](stm32f405/README.md) for the firmware; and [the viewer's](viewer/README.md).

## Licence

MIT: see [LICENSE](LICENSE). The cone detector, [ConeSlayer](https://github.com/mkrupczak3/Coneslayer),
isn't included. It's downloaded separately, under its own licence (GPL-3.0).
