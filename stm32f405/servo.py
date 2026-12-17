
import pyb


class ServoTimer:
    """One timer at 1 MHz with a 20 ms period, shared by its PWM channels. (Each Servo used to
    re-initialise the timer itself, which can reset a channel that's already running.)"""

    def __init__(self, timer_num):
        self.timer = pyb.Timer(timer_num)
        self.timer.init(prescaler=(int(self.timer.source_freq() / 1000000) - 1), period=19999)


class Servo:
    MIN_US = 1000
    MAX_US = 2000

    def __init__(self, pin, servo_timer, channel_num):
        self.pin = pin
        self.servo = servo_timer.timer.channel(channel_num, pyb.Timer.PWM, pin=self.pin)
        self.pulse_us = 0

    def position(self, position_us):
        """Pulse width in microseconds, clamped to MIN_US..MAX_US; 0 stops the pulses."""
        if position_us:
            position_us = max(self.MIN_US, min(self.MAX_US, int(position_us)))
        self.pulse_us = position_us
        self.servo.pulse_width(position_us)
