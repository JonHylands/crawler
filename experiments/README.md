# Experiments

One Markdown file per question we're trying to answer with test runs, named
`YYYY-MM-DD-<experiment id>.md`. Copy `TEMPLATE.md` to start one. These files are the "why" and the
conclusions. They're small and in git, so every machine has them. The runs themselves stay out of
git: their logs are in the robot's `logs/runs/` and travel by Dropbox. The files point to runs by
their id (the log's file name without `.jsonl`).

How a session goes:

1. Write the file's question, hypothesis and planned runs at a desk.
2. Before the runs, tell the robot the experiment id, so each run's log records it:

       python3 -m autonomy.runinfo experiment blocked-walk "Does the escape free a held robot?"

   (or `python3 -m crawler --experiment blocked-walk --purpose "..."` when starting it). It
   carries over to every run until changed, and can be changed while the robot's program runs.
3. During the runs, open `http://<robot>:8765/` on a phone or tablet. **Mark** flags a moment to
   look at later. After each run, tap a verdict in the notes panel and say what happened, if
   anything.
4. Afterwards, at a desk, paste the runs table and their figures into the file and write the
   conclusion:

       python3 -m autonomy.runinfo list logs/runs --experiment blocked-walk --markdown
       python3 -m autonomy.analyse logs/runs --experiment blocked-walk --markdown

A **baseline** is an experiment marked as one, with the figures (`autonomy.analyse`) to compare
against. Later
experiments name the baseline they compare with.

The full design is in `../NOTES.md` ("Run tracking, video and the URC trigger").
