
import pyb
import time
from machine import Pin


class DecoderTimer:
    """Timer 2 at 1 MHz (84 MHz / 84), free running, shared by the receiver channels. (Each
    ServoDecoder used to re-initialise the timer itself.)"""

    def __init__(self, timer_number):
        self.timer = pyb.Timer(timer_number, prescaler=83, period=0x0fffffff)


class ServoDecoder:
    """Measures an RC receiver's pulse width (us) with input capture on both edges."""

    MIN_VALID_US = 800
    MAX_VALID_US = 2200
    SIGNAL_TIMEOUT_MS = 100     # no pulse for this long: no signal

    def __init__(self, servo_pin, decoder_timer, channel_number):
        self.ic_pin = servo_pin
        self.ic_pin.init(Pin.AF_PP, pull=Pin.PULL_NONE, alt=Pin.AF1_TIM2)
        self.ic = decoder_timer.timer.channel(channel_number, pyb.Timer.IC, pin=self.ic_pin, polarity=pyb.Timer.BOTH)
        # Pull down (after the channel, which sets no pull). With nothing driving it, this input
        # otherwise picks up the servo outputs beside it, and an unplugged receiver looks alive.
        self.ic_pin.init(Pin.AF_PP, pull=Pin.PULL_DOWN, alt=Pin.AF1_TIM2)
        self.ic_start = 0
        self.pulse_width = 0
        self.pulse_ms = 0           # time.ticks_ms() of the last good pulse (set in the interrupt)
        self.ic.callback(self.ic_cb)

    def ic_cb(self, tim):
        # Read the GPIO pin to figure out if this was a rising or falling edge
        if self.ic_pin.value():
            self.ic_start = self.ic.capture()
        else:
            width = (self.ic.capture() - self.ic_start) & 0x0fffffff
            if self.MIN_VALID_US <= width <= self.MAX_VALID_US:
                self.pulse_width = width
                self.pulse_ms = time.ticks_ms()

    def signal(self):
        """The last pulse width, or 0 if no good pulse has come within SIGNAL_TIMEOUT_MS."""
        if self.pulse_width and time.ticks_diff(time.ticks_ms(), self.pulse_ms) < self.SIGNAL_TIMEOUT_MS:
            return self.pulse_width
        return 0
