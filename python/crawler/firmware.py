"""Load the STM32 firmware (../../stm32f405) into CPython, on fake hardware.

The simulator and the tests run the firmware's own bus device, URC link, mode logic and
control table (crawler_board.py, bus_device.py, urc_link.py, safety.py, ...), so what they
test is what's on the board. MicroPython's modules are faked just enough:

- `machine.UART`: in-memory pipes. `FakeUART.feed(bytes)` is the far end writing to the board;
  `FakeUART.take()` is the far end reading what the board wrote.
- `time.ticks_ms`, `ticks_diff`, `sleep_ms`: from a SimClock, so firmware time is sim time.
- `pyb`, `micropython`, `machine.Pin/I2C/ADC`: stubs (the hardware drivers aren't loaded).

    fw = Firmware(clock)
    board_module = fw.module('crawler_board')
"""

import importlib.util
import os
import struct
import sys
import types

FIRMWARE_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'stm32f405'))

# The firmware's own modules, in dependency order. (Hardware drivers are left out.)
MODULES = ['control_table', 'util', 'byte_queue', 'Packet', 'safety', 'bus_device', 'urc_link', 'crawler_board']

TICKS_PERIOD = 1 << 30


class SimClock:
    def __init__(self, t=0.0):
        self.t = t

    def __call__(self):
        return self.t

    def advance(self, dt):
        self.t += dt


class FakeUART:
    """One UART. rx: bytes waiting for the board to read; tx: what the board wrote."""

    def __init__(self, number, *args, **kwargs):
        self.number = number
        self.rx = bytearray()
        self.tx = bytearray()
        self.on_write = None          # called after each board write (the far end may answer)

    def init(self, *args, **kwargs):
        pass

    def any(self):
        return len(self.rx)

    def read(self, n=None):
        if not self.rx:
            return None
        n = len(self.rx) if n is None else min(n, len(self.rx))
        data = bytes(self.rx[:n])
        del self.rx[:n]
        return data

    def readinto(self, buf, n=None):
        n = len(buf) if n is None else min(n, len(buf))
        n = min(n, len(self.rx))
        if n == 0:
            return None
        buf[:n] = self.rx[:n]
        del self.rx[:n]
        return n

    def readline(self):
        i = self.rx.find(b'\n')
        if i < 0:
            return self.read()
        return self.read(i + 1)

    def write(self, data):
        self.tx += bytes(data)
        if self.on_write:
            self.on_write()
        return len(data)

    # -- the far end --
    def feed(self, data):
        self.rx += data

    def take(self):
        data = bytes(self.tx)
        self.tx.clear()
        return data


class Firmware:
    """A fresh copy of the firmware modules, bound to one clock and one set of UARTs."""

    def __init__(self, clock, echo=False):
        self.clock = clock
        self.echo = echo
        self.printed = []             # the firmware's print() lines, newest last (the last 200)
        self.uarts = {}
        self.modules = {}
        self._install_fakes()
        saved = {name: sys.modules.get(name) for name in MODULES}
        try:
            for name in MODULES:
                path = os.path.join(FIRMWARE_DIR, name + '.py')
                spec = importlib.util.spec_from_file_location(name, path)
                module = importlib.util.module_from_spec(spec)
                sys.modules[name] = module      # so the next firmware module's imports find it
                spec.loader.exec_module(module)
                if hasattr(module, 'time'):
                    module.time = self.fake_time
                module.print = self._print
                self.modules[name] = module
        finally:
            for name, old in saved.items():
                if old is None:
                    sys.modules.pop(name, None)
                else:
                    sys.modules[name] = old

    def _print(self, *args, **kwargs):
        line = ' '.join(str(a) for a in args)
        self.printed.append(line)
        del self.printed[:-200]
        if self.echo:
            print('[stm32] ' + line)

    def module(self, name):
        return self.modules[name]

    def uart(self, number):
        return self.uarts[number]

    def _install_fakes(self):
        firmware = self

        class UART(FakeUART):
            def __init__(self, number, *args, **kwargs):
                super().__init__(number)
                firmware.uarts[number] = self

        machine = types.ModuleType('machine')
        machine.UART = UART
        machine.Pin = _Stub
        machine.I2C = _Stub
        machine.ADC = _Stub
        sys.modules['machine'] = machine
        sys.modules.setdefault('pyb', types.ModuleType('pyb'))
        micropython = sys.modules.setdefault('micropython', types.ModuleType('micropython'))
        micropython.alloc_emergency_exception_buf = lambda n: None
        micropython.const = lambda v: v
        sys.modules.setdefault('ustruct', struct)

        t = types.SimpleNamespace()
        t.ticks_ms = lambda: int(self.clock() * 1000) % TICKS_PERIOD
        t.ticks_us = lambda: int(self.clock() * 1e6) % TICKS_PERIOD

        def ticks_diff(a, b):
            d = (a - b) % TICKS_PERIOD
            return d - TICKS_PERIOD if d >= TICKS_PERIOD // 2 else d

        t.ticks_diff = ticks_diff
        t.sleep_ms = lambda ms: None
        t.sleep_us = lambda us: None
        self.fake_time = t


class _Stub:
    def __init__(self, *args, **kwargs):
        pass

    def __getattr__(self, name):
        return lambda *a, **k: None
