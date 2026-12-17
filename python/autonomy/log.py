"""Text log, in the same pipe-separated format as Roz's (and the Smalltalk's):

    2026-12-17|19:57:08|<millis>|<owner>|<message>

One file per day, <log_dir>/YYYY-MM-DD-<robot>.log. Off (nothing written) until configure()
names a directory, so tests and replays leave no files.
"""

import datetime
import os
import threading
import time

_lock = threading.Lock()
_log_dir = None
_robot = 'robot'
_echo = False
_clock = time.monotonic          # the millis field's clock (the cycle log's, so the two line up)


def configure(log_dir=None, robot=None, echo=None, clock=None):
    """clock: what the millis field counts (seconds -> ms); a simulator passes its own clock,
    which its controller's cycle log also uses."""
    global _log_dir, _robot, _echo, _clock
    if clock is not None:
        _clock = clock
    if log_dir is not None:
        _log_dir = log_dir
    if robot is not None:
        _robot = robot.lower()
    if echo is not None:
        _echo = echo


_listeners = []


def add_listener(listener):
    """listener(owner, message) is called for every line logged (the cycle log keeps them as
    events), whether or not the text log is on."""
    _listeners.append(listener)


def remove_listener(listener):
    if listener in _listeners:
        _listeners.remove(listener)


def log(message, owner='Robot'):
    for listener in list(_listeners):
        listener(owner, message)
    if _log_dir is None and not _echo:
        return
    now = datetime.datetime.now()
    line = '{}|{}|{}|{}|{}\n'.format(now.date().isoformat(), now.strftime('%H:%M:%S'),
                                     int(round(_clock() * 1000)), owner, message)
    if _log_dir is not None:
        with _lock:
            os.makedirs(_log_dir, exist_ok=True)
            with open(os.path.join(_log_dir, '{}-{}.log'.format(now.date().isoformat(), _robot)), 'a') as f:
                f.write(line)
    if _echo:
        print(line, end='', flush=True)
