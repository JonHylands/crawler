#
#   frag.py - long URC packets, split into ESP-NOW-sized fragments and joined
#   again. The same format as the URC's components/comms/include/comms/fragment.h:
#
#       a packet of at most 250 bytes goes unchanged;
#       a longer one (up to 16 x 244 = 3904 bytes) goes as fragments
#       b'~IINC:' + chunk, II the message id (2 hex digits, rolling per
#       sender), N the fragment's index, C the count - 1 (1 hex digit each).
#
#   Runs on MicroPython (the robots' bridge, ../urc/urc_peer) and on the
#   desktop (tools/robot_sim.py). Copy it next to the bridge's main.py.
#

try:
    from time import ticks_ms, ticks_diff
except ImportError:  # CPython
    import time

    def ticks_ms():
        return int(time.monotonic() * 1000)

    def ticks_diff(a, b):
        return a - b

PACKET = 250
HEADER = 6
CHUNK = PACKET - HEADER
MAX_PARTS = 16
MAX_MESSAGE = CHUNK * MAX_PARTS
TIMEOUT_MS = 500
HEX = b'0123456789abcdef'


def is_fragment(data):
    return len(data) >= HEADER and data[0] == 0x7e and data[5] == 0x3a  # '~', ':'


class Splitter:
    """split(message) -> the packets to send, in order (bytes). Chunks end on
    UTF-8 character boundaries, so each fragment is valid text. `packet` can
    be smaller than ESP-NOW's 250 (the GEEK's USB input takes lines of only
    about 250 bytes, its "S " prefix included)."""

    def __init__(self, packet=PACKET):
        self.id = 0
        self.packet = packet

    def split(self, data):
        if isinstance(data, str):
            data = data.encode()
        if len(data) <= self.packet:
            return [data]
        size = self.packet - HEADER
        chunks = []
        at = 0
        while at < len(data):
            n = min(size, len(data) - at)
            while at + n < len(data) and n > size - 4 and (data[at + n] & 0xC0) == 0x80:
                n -= 1
            chunks.append(data[at:at + n])
            at += n
            if len(chunks) > MAX_PARTS:
                raise ValueError('packet too long ({} bytes)'.format(len(data)))
        mid = self.id
        self.id = (self.id + 1) & 0xff
        last = len(chunks) - 1
        return [bytes((0x7e, HEX[mid >> 4], HEX[mid & 15], HEX[i], HEX[last], 0x3a)) + c
                for i, c in enumerate(chunks)]


def _hex(b):
    if 48 <= b <= 57:
        return b - 48
    if 97 <= b <= 102:
        return b - 87
    if 65 <= b <= 70:
        return b - 55
    raise ValueError


class Joiner:
    """One per sender. feed(packet) -> the whole message (bytes) or None.
    Plain packets come straight back. Abandoned partial messages are counted
    in .drops."""

    def __init__(self):
        self.drops = 0
        self._reset()

    def _reset(self):
        self.active = False
        self.buf = []
        self.id = self.next = self.count = 0
        self.last = 0

    def expire(self, now=None):
        if self.active and ticks_diff(ticks_ms() if now is None else now, self.last) > TIMEOUT_MS:
            self.drops += 1
            self._reset()

    def feed(self, data):
        now = ticks_ms()
        self.expire(now)
        if not is_fragment(data):
            return data
        try:
            mid = _hex(data[1]) * 16 + _hex(data[2])
            index = _hex(data[3])
            count = _hex(data[4]) + 1
        except ValueError:
            self.drops += 1
            self._reset()
            return None
        if index == 0:
            if self.active:
                self.drops += 1
            self._reset()
            self.active = True
            self.id = mid
            self.count = count
        elif not self.active or mid != self.id or index != self.next or count != self.count:
            if self.active:  # the partial message is lost; orphans after it aren't counted again
                self.drops += 1
            self._reset()
            return None
        self.buf.append(bytes(data[HEADER:]))
        self.last = now
        self.next += 1
        if self.next < self.count:
            return None
        whole = b''.join(self.buf)
        self._reset()
        return whole


if __name__ == '__main__':  # self-test on the desktop
    s = Splitter()
    for n in (1, 250, 251, 1000, MAX_MESSAGE):
        msg = bytes(97 + i % 26 for i in range(n))
        parts = s.split(msg)
        assert all(len(p) <= PACKET for p in parts)
        j = Joiner()
        got = [j.feed(p) for p in parts]
        assert got[-1] == msg and all(g is None for g in got[:-1]) and j.drops == 0
    parts = s.split(b'x' * 800)
    j = Joiner()
    j.feed(parts[0])
    assert j.feed(parts[2]) is None and j.drops == 1
    assert j.feed(parts[3]) is None and j.drops == 1
    assert j.feed(b'~') == b'~'
    text = ('Rotate Roz slowly … 90° each way. ' * 40).encode()
    for size in (PACKET, 236):
        parts = Splitter(size).split(text)
        assert all(len(p) <= size for p in parts)
        for p in parts:
            p.decode()  # each one is valid UTF-8
        j = Joiner()
        assert [j.feed(p) for p in parts][-1] == text
    print('frag.py: ok')
