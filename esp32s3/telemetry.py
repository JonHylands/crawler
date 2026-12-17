
import network
import espnow
import json

import frag  # long packets: split and joined again (copy peer/frag.py alongside)


class Telemetry:
    def __init__(self, peer_mac):
        self.peer_mac = peer_mac
        # A WLAN interface must be active to send()/recv()
        self.wlan = network.WLAN(network.STA_IF)
        self.wlan.active(True)
        self.wlan.disconnect()   # Because ESP8266 auto-connects to last Access Point
        # Power saving lets the radio doze and miss packets (they go unacked);
        # MicroPython's ESP-NOW docs warn about it. The GEEK bridge does the same.
        try:
            self.wlan.config(pm=self.wlan.PM_NONE)
        except (AttributeError, ValueError):
            pass

        self.esp_now = espnow.ESPNow()
        # The default buffer (526 bytes) holds two packets; a long packet
        # from the URC comes as a burst of up to 16.
        self.esp_now.config(rxbuf=8192)
        self.esp_now.active(True)
        self.esp_now.irq(self.receive_callback)
        self.esp_now.add_peer(self.peer_mac)

        self.telemetry_callback = None
        self.splitter = frag.Splitter()
        self.joiners = {}   # one per URC: fragments from two URCs can interleave
        self.peers = {self.peer_mac}

    def register_telemetry_callback(self, callback):
        self.telemetry_callback = callback

    # Packets are JSON strings; long ones arrive as fragments. The callback
    # gets the packet and the MAC of the URC that sent it.
    def process_packet(self, packet_bytes, mac):
        joiner = self.joiners.get(mac)
        if joiner is None:
            joiner = self.joiners[mac] = frag.Joiner()
        drops = joiner.drops
        whole = joiner.feed(packet_bytes)
        if joiner.drops != drops:
            print('Incomplete long packet from URC dropped')
        if whole is None or not whole.startswith(b'{'):
            return  # a fragment of a longer packet, or a keep-alive (the GEEK sends b'~')
        try:
            packet = json.loads(whole)
        except ValueError:
            print('Not JSON from URC: {}'.format(whole[:60]))
            return
        if self.telemetry_callback is not None:
            self.telemetry_callback(packet, mac)

    # Any length up to frag.MAX_MESSAGE: longer than one ESP-NOW packet goes
    # as fragments. Returns False if any part wasn't acked.
    # to: a URC's MAC (bytes), or None for the URC heard last.
    def send_packet(self, packet_bytes, to=None):
        mac = to or self.peer_mac
        if mac not in self.peers:
            try:
                self.esp_now.add_peer(mac)
            except OSError:
                pass  # already a peer
            self.peers.add(mac)
        ok = True
        for part in self.splitter.split(packet_bytes.rstrip(b'\r\n') if isinstance(packet_bytes, bytes) else packet_bytes):
            ok = self.esp_now.send(mac, part, True) and ok
        return ok

    def receive_callback(self, interface):
        while True:
            mac, msg = interface.recv(0)  # 0 timeout == no waiting
            if mac is None:
                return
            # Packets the robot doesn't address ("to") go to the URC heard last.
            # Only real packets (JSON or a fragment) count, never the GEEK
            # bridge's 1-byte keep-alives.
            if mac != self.peer_mac and (msg[:1] == b'{' or frag.is_fragment(msg)):
                if mac not in self.peers:
                    try:
                        self.esp_now.add_peer(mac)
                    except OSError:
                        pass  # already a peer
                    self.peers.add(mac)
                    print('New URC {}'.format(mac))
                self.peer_mac = mac
            self.process_packet(msg, mac)

    def shutdown(self):
        self.esp_now.active(False)
        self.wlan.active(False)
