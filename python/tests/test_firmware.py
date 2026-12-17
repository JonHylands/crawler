"""The STM32 firmware, run in CPython against fake hardware (crawler.firmware), driven over the
Bioloid bus by the Pi's own code. These are the safety rules: the board decides its mode from
what the URC says and how fresh the Pi's commands are, whatever the Pi does."""

import pytest

from crawler import control_table as ct
from crawler import sim as simulation
from crawler.bioloid import BusError, build_packet


def make(**urc):
    """The robot, with a scripted handheld URC (or none, if urc is None)."""
    if urc.get('none'):
        return simulation.SimCrawler('open', 1)

    def script(uart, clock):
        return simulation.ScriptedURC(uart, clock, 'Drive 5 m', cat='Tests', **urc)
    return simulation.SimCrawler('open', 1, urc_script=script)


def drive(robot, seconds, speed=40, steering=0, send=True, every=0.05):
    """The Pi's loop: command, read. Returns the last state."""
    state = None
    end = robot.clock() + seconds
    while robot.clock() < end - 1e-9:
        if send:
            robot.stm32.command(speed, steering)
        robot.advance(every)
        state = robot.stm32.read_state()
    return state


def test_identity_and_ping():
    robot = make(none=True)
    assert robot.stm32.ping()
    ident = robot.stm32.identify()
    assert ident == {'model': ct.MODEL_NUMBER, 'firmware': ct.FIRMWARE_VERSION, 'id': ct.DEVICE_ID}


def test_no_urc_means_rc_and_commands_ignored():
    robot = make(none=True)
    state = drive(robot, 1.0, speed=60)
    assert state.mode == ct.MODE_RC
    assert state.urc_state == ct.URC_STATE_IDLE
    assert state.throttle_out_us == 1500         # no RC transmitter signal: neutral
    assert robot.motor_servo.pulse_us == 1500


def test_go_with_fresh_commands_is_autonomous():
    robot = make()
    state = drive(robot, 3.0, speed=50, steering=-20)
    assert state.urc_state == ct.URC_STATE_GO
    assert state.mode == ct.MODE_AUTONOMOUS
    assert state.flag(ct.FLAG_URC_LINK_OK) and state.flag(ct.FLAG_COMMAND_FRESH) and state.flag(ct.FLAG_HELLO_SEEN)
    assert state.throttle_out_us == 1750
    assert state.steering_out_us == 1400
    assert robot.physics.speed > 0.3


def test_started_but_not_go_is_stopped():
    robot = make(go_after=100.0)
    state = drive(robot, 3.0)
    assert state.urc_state == ct.URC_STATE_PAUSED
    assert state.mode == ct.MODE_STOPPED
    assert state.throttle_out_us == 1500


def test_command_watchdog():
    robot = make()
    drive(robot, 3.0)
    assert robot.stm32.state.mode == ct.MODE_AUTONOMOUS
    state = drive(robot, 0.4, send=False)       # the Pi stops sending (crashed, hung)
    assert state.mode == ct.MODE_STOPPED
    assert state.throttle_out_us == 1500
    assert state.desired_speed == 0             # zeroed, so a restart doesn't resume old commands
    state = drive(robot, 0.3)                   # the Pi comes back: it may drive again
    assert state.mode == ct.MODE_AUTONOMOUS


def test_urc_pause_stops_the_robot():
    robot = make(pause_at=3.0, resume_at=5.0)
    assert drive(robot, 2.9).mode == ct.MODE_AUTONOMOUS
    state = drive(robot, 0.5)
    assert state.urc_state == ct.URC_STATE_PAUSED and state.mode == ct.MODE_STOPPED
    assert drive(robot, 2.0).mode == ct.MODE_AUTONOMOUS


def test_urc_link_loss_latches_paused():
    robot = make(silent_from=3.0)
    assert drive(robot, 3.0).mode == ct.MODE_AUTONOMOUS
    # HELLOs stop; the Pi keeps commanding. Within LINK_TIMEOUT_S (6 s) of the last HELLO it stops.
    state = drive(robot, 7.0)
    assert not state.flag(ct.FLAG_URC_LINK_OK)
    assert state.urc_state == ct.URC_STATE_PAUSED
    assert state.mode == ct.MODE_STOPPED
    assert robot.motor_servo.pulse_us == 1500


def test_urc_mission_ended_hands_back_to_rc():
    robot = make()
    drive(robot, 3.0)
    robot.urc.send({'type': 'MISSION-ENDED'})
    state = drive(robot, 0.2)
    assert state.urc_state == ct.URC_STATE_IDLE and state.mode == ct.MODE_RC


def test_web_urc_event_register():
    """A web URC's packets never pass through the STM32: the Pi writes its state instead."""
    robot = make(none=True)
    robot.stm32.urc_event(ct.URC_STATE_GO)
    state = drive(robot, 0.3)
    assert state.urc_state == ct.URC_STATE_GO and state.mode == ct.MODE_AUTONOMOUS


def test_speed_limit():
    robot = make()
    robot.stm32.set_speed_limit(50)
    state = drive(robot, 3.0, speed=100)
    assert state.throttle_out_us == 1750


def test_mailbox_both_ways():
    robot = make()
    robot.advance(1.0)
    state = robot.stm32.read_state()
    assert state.urc_rx_count > 0
    packets = robot.stm32.receive_urc()
    types = [p.get('type') for p in packets]
    assert types[:4] == ['HELLO', 'MISSION-CATEGORIES', 'MISSION-LIST', 'MISSION-STARTED']
    assert all(p.get('urc') == simulation.URC_MAC for p in packets)
    long_text = 'x' * 600                        # longer than a mailbox chunk
    robot.stm32.send_urc({'type': 'MISSION-STATUS', 'paused': False, 'to': simulation.URC_MAC, 'msg': long_text})
    robot.advance(0.2)
    got = [p for _, p in robot.urc.received if p.get('msg') == long_text]
    assert got and list(got[0])[0] == 'to'


def test_bad_checksum_is_ignored():
    robot = make(none=True)
    packet = bytearray(build_packet(ct.DEVICE_ID, 0x03, bytes([ct.TABLE_SPEED_LIMIT, 10])))
    packet[-1] ^= 0xFF
    robot.serial.write(bytes(packet))
    assert robot.serial.read(64) == b''          # no status packet, and no write
    robot.stm32.read_state()
    robot.advance(0.1)
    data = robot.stm32.bus.read_data(ct.DEVICE_ID, ct.TABLE_SPEED_LIMIT, 1)
    assert data[0] == 100


def test_read_only_registers_refuse_writes():
    robot = make(none=True)
    with pytest.raises(BusError):
        robot.stm32.bus.write_data(ct.DEVICE_ID, ct.TABLE_MODE, bytes([ct.MODE_AUTONOMOUS]))
    assert drive(robot, 0.2).mode == ct.MODE_RC
