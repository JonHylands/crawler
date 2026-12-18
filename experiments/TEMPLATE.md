# <Experiment title>

- **Id:** `<experiment-id>` (what the robot is told: `python3 -m autonomy.runinfo experiment <id> "<question>"`)
- **Date:** YYYY-MM-DD
- **Baseline:** no (or: yes, this is one) · **Compares with:** `<baseline experiment id>`, or none

## Question

What we're trying to find out, in a sentence or two.

## Hypothesis

What we expect, and why.

## Setup

Where (back yard, park, kitchen floor), ground, weather or light, power (battery or wall), and what
changed on the robot or in the code since the baseline (the commit is in each run's log).

## Planned runs

1. Mission, how many times, anything done differently between them.

## Runs

Paste: `python3 -m autonomy.runinfo list logs/runs --experiment <id> --markdown`

## Figures

Paste: `python3 -m autonomy.analyse logs/runs --experiment <id> --markdown` (a baseline's are what
later experiments compare against)

## What happened

Observations beyond the table: marks worth looking at (run, time), video clips, surprises.

## Conclusion

The answer to the question, and what to do next.
