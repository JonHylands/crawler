
from telemetry import Telemetry
from machine import UART, Pin
import machine
import time
import json


# The URC to send to until one is heard: URC-LARGE. The bridge then answers
# whichever URC spoke to it last (the old MicroPython URC was f4:12:fa:9f:1c:30).
URC_MAC_ADDRESS = b'\x28\x84\x85\x87\xba\x74'


def mac_text(mac):
    return ':'.join('{:02x}'.format(b) for b in mac)


def mac_bytes(text):
    """b'28:84:85:87:ba:74' -> 6 bytes, or None if it isn't a MAC."""
    try:
        parts = text.decode().split(':')
        if len(parts) != 6:
            return None
        return bytes(int(p, 16) for p in parts)
    except (ValueError, UnicodeError):
        return None


class Metro:
  def __init__(self, interval_millis):
    self.interval = interval_millis
    self.previous = time.ticks_ms()

  def setInterval(self, interval_millis):
    self.interval = interval_millis

  def check(self):
    now = time.ticks_ms()
    if self.interval == 0:
      self.previous = now
      return True
    if (now - self.previous) >= self.interval:
      self.previous = now
      return True
    return False

  def reset(self):
    self.previous = time.ticks_ms()


class RobotComms:
    def __init__(self):
        self.comms = Telemetry(URC_MAC_ADDRESS)
        self.comms.register_telemetry_callback(self.command_callback)
        # rxbuf: a whole long packet (up to ~3.9 KB, sent on as fragments) fits.
        self.robot_port = UART(1, baudrate=1000000, tx=43, rx=44, rxbuf=4096, timeout=1000)

    def command_callback(self, packet, mac):
        # Tell the robot who sent it ("urc": the MAC), so it can tell its URCs apart.
        if isinstance(packet, dict):
            packet['urc'] = mac_text(mac)
        print('Got command from URC: {}'.format(packet))
        packet_bytes = json.dumps(packet)
        print('Length: {}'.format(len(packet_bytes)))  # the whole packet: fragments are joined already
        self.robot_port.write(packet_bytes)
        self.robot_port.write('\n')

    def update(self):
        if self.robot_port.any():
            time.sleep_ms(10)
            line = self.robot_port.readline()
            print('Got command from robot: {}'.format(line[:120]))
            # A packet for one URC starts {"to":"28:84:85:87:ba:74",... (the robot
            # puts "to" first); one for a web URC ("to":"web-...") isn't ours to send.
            to = None
            if line.startswith(b'{"to":"'):
                to = mac_bytes(line[7:24])
                if to is None:
                    return
            try:
                self.comms.send_packet(line, to)  # split into fragments if long
            except ValueError as err:     # longer than frag.MAX_MESSAGE
                print('Not sent: {}'.format(err))


print('URC Telemetry on Robot (ESP32), long packets supported')

led = Pin(21, Pin.OUT)
led.off()

led_value = 0
led_metro = Metro(250)

rc = RobotComms()
try:
    while True:
        if led_metro.check():
            led.value(led_value)
            led_value = led_value ^ 1
        rc.update()
        time.sleep_ms(1)
except KeyboardInterrupt:
    # Ctrl-C (rshell, mpremote) stops here, at the REPL, so files can be copied.
    # (A bare except used to catch it too and reset, which left no way in over USB.)
    print('Stopped')
except Exception as err:
    print('Bridge failed: {!r}; resetting'.format(err))
    machine.reset()
