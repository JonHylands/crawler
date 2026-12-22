"""The computer's clock from the phone's, for a robot away from any network time.

A Pi has no battery-backed clock, so on the robot's own access point its clock restarts from about
when it last shut down. The web URC page posts the phone's time when it links (/urc/clock,
urc_web.py). It's used only when the clock isn't synced from the network, no mission is running,
and it is more than TOLERANCE_S out, so logs and run names get the real time. Timing inside the
robot uses the monotonic clock, so the jump only moves timestamps. (From Roz's roz/network.py.)

    web.on_clock = PhoneClock(SET_COMMAND, busy=lambda: controller.brain is not None).offer
"""

import subprocess
import time

from . import runinfo
from .log import log

SET_COMMAND = ['sudo', '-n', '/usr/bin/date', '-u', '-s']   # needs a sudoers rule: python/README.md


class PhoneClock:
    TOLERANCE_S = 2.0

    def __init__(self, command=None, busy=lambda: False, clock=time.time, run=None, source=runinfo.clock_source):
        self.command = command          # SET_COMMAND, or None (a simulator): never set
        self.busy = busy                # True while a mission runs
        self.clock = clock
        self.run = run or (lambda args: subprocess.run(args, capture_output=True, text=True, timeout=5))
        self.source = source

    def offer(self, phone_ms):
        """The phone's time, in ms since the epoch. True if the clock was set from it."""
        if self.command is None:
            return False
        try:
            phone_s = float(phone_ms) / 1000.0
        except (TypeError, ValueError):
            return False
        if not 1.7e9 < phone_s < 1e11:      # before late 2023, or absurd: not a real clock
            return False
        off = phone_s - self.clock()
        if abs(off) <= self.TOLERANCE_S or self.busy() or self.source() in ('ntp', 'gps'):
            return False
        try:
            result = self.run(self.command + ['@{:.3f}'.format(phone_s)])
        except (OSError, subprocess.SubprocessError) as e:
            log('ERROR setting the clock from the phone: {}'.format(e), 'Clock')
            return False
        if result.returncode != 0:
            log('ERROR setting the clock from the phone: {}'.format((result.stderr or '').strip()), 'Clock')
            return False
        runinfo.clock_was_set('phone')
        log('clock: phone (moved {:+.1f} s)'.format(off), 'Clock')
        return True
