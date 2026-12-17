#
#   Mode decision and output pulses: pure functions, so they can be tested off the board
#   (python/tests/test_stm32_firmware.py).
#

from control_table import (MODE_AUTONOMOUS, MODE_STOPPED, MODE_RC,
                           URC_STATE_IDLE, URC_STATE_PAUSED, URC_STATE_GO)

NEUTRAL_US = 1500
HALF_RANGE_US = 500


def decide_mode(urc_state, command_fresh, link_ok):
    """The mode, from what the URC last said, whether the Pi's commands are fresh, and whether
    the URC link is alive."""
    if urc_state == URC_STATE_IDLE:
        return MODE_RC
    if urc_state == URC_STATE_GO and command_fresh and link_ok:
        return MODE_AUTONOMOUS
    return MODE_STOPPED


def command_to_us(value, limit_percent=100):
    """-100..100 to a pulse width, limited to limit_percent of the full swing."""
    if value > 100:
        value = 100
    elif value < -100:
        value = -100
    if limit_percent < 100:
        bound = limit_percent
        if value > bound:
            value = bound
        elif value < -bound:
            value = -bound
    return NEUTRAL_US + (value * HALF_RANGE_US) // 100


def us_to_command(pulse_us):
    """A receiver pulse width to -100..100 (0 for no signal)."""
    if not pulse_us:
        return 0
    value = ((pulse_us - NEUTRAL_US) * 100) // HALF_RANGE_US
    return max(-100, min(100, value))


def outputs(mode, desired_speed, desired_steering, speed_limit, rc_throttle_us, rc_steering_us):
    """(throttle_us, steering_us) for the ESC and steering servo."""
    if mode == MODE_AUTONOMOUS:
        return command_to_us(desired_speed, speed_limit), command_to_us(desired_steering)
    if mode == MODE_RC and rc_throttle_us and rc_steering_us:
        return rc_throttle_us, rc_steering_us
    return NEUTRAL_US, NEUTRAL_US      # stopped, or RC with no signal
