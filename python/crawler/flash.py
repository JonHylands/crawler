"""Flash Crawler's STM32 firmware (../../stm32f405) over the board's own USB port.

    python3 -m crawler.flash                # send what changed, restart the board, show its start-up
    python3 -m crawler.flash --check        # only compare
    python3 -m crawler.flash --port /dev/ttyACM1

Put the wheels off the ground first. The source doesn't fit in the board's 95 KB, so everything but
main.py is precompiled. That needs mpy-cross for the board's MicroPython (1.22):

    pip install "mpy-cross==1.22.*"         # in a virtual environment, or give --mpy-cross PATH

Each file is checked by its SHA-256 after it's written. main.py is removed first and written last,
so a flash cut short leaves the board idle at its prompt, not running half of each version.
"""

import argparse
import ast
import glob
import hashlib
import os
import shutil
import subprocess
import sys
import tempfile
import time

FIRMWARE_DIR = os.path.normpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'stm32f405'))
MODULES = ['crawler_board', 'control_table', 'safety', 'bus_device', 'urc_link', 'byte_queue', 'Packet', 'util',
           'encoder', 'servo', 'servo_decoder', 'imu', 'laser', 'crystal_pin', 'vl53l1x', 'vl6180x']
MPY_VERSION = 6         # MicroPython 1.19 on
BOARD_PORTS = '/dev/serial/by-id/usb-MicroPython_*'


class Board:
    """The board's raw REPL."""

    def __init__(self, port):
        import serial
        self.port = serial.Serial(port, 115200, timeout=1)
        self.port.write(b'\r\x03\x03')      # stop main.py: it leaves the outputs neutral
        time.sleep(0.5)
        self.port.reset_input_buffer()
        self.port.write(b'\r\x01')
        self._until(b'raw REPL; CTRL-B to exit\r\n>')

    def _until(self, end, timeout=20):
        data, stop = b'', time.time() + timeout
        while not data.endswith(end):
            if time.time() > stop:
                raise TimeoutError('no answer from the board: {!r}'.format(data[-200:]))
            data += self.port.read(1)
        return data[:-len(end)]

    def run(self, code):
        code = code.encode()
        for i in range(0, len(code), 128):
            self.port.write(code[i:i + 128])
            time.sleep(0.004)
        self.port.write(b'\x04')
        if self.port.read(2) != b'OK':
            raise RuntimeError('the board refused a command')
        out, error = self._until(b'\x04'), self._until(b'\x04')
        self.port.read(1)
        if error:
            raise RuntimeError(error.decode(errors='replace'))
        return out.decode()

    def files(self):
        """{name: sha256} of /flash."""
        return ast.literal_eval(self.run(
            'import os,uhashlib,ubinascii\nr={}\n'
            'for e in os.ilistdir("/flash"):\n'
            '    if e[1]&0x4000: continue\n'
            '    h=uhashlib.sha256(); f=open("/flash/"+e[0],"rb")\n'
            '    while 1:\n        x=f.read(512)\n        if not x: break\n        h.update(x)\n'
            '    f.close(); r[e[0]]=ubinascii.hexlify(h.digest()).decode()\nprint(r)'))

    def remove(self, name):
        self.run('import os\nos.remove({!r})'.format('/flash/' + name))

    def write(self, name, data):
        self.run('f=open({!r},"wb")'.format('/flash/' + name))
        for i in range(0, len(data), 192):
            self.run('f.write({!r})'.format(data[i:i + 192]))
        self.run('f.close()\nimport os\nos.sync()')

    def restart(self):
        self.port.write(b'import machine\nmachine.reset()\n\x04')
        time.sleep(0.3)
        self.port.close()


def find_mpy_cross():
    try:
        import mpy_cross
        return mpy_cross.mpy_cross
    except (ImportError, AttributeError):
        return shutil.which('mpy-cross')


def build(mpy_cross, firmware_dir=FIRMWARE_DIR):
    """{name: bytes} of everything that goes on the board."""
    files = {}
    with tempfile.TemporaryDirectory() as tmp:
        for name in MODULES:
            out = os.path.join(tmp, name + '.mpy')
            subprocess.run([mpy_cross, '-march=armv7emsp', '-s', name + '.py', '-o', out,
                            os.path.join(firmware_dir, name + '.py')], check=True)
            with open(out, 'rb') as f:
                files[name + '.mpy'] = f.read()
            if files[name + '.mpy'][1] != MPY_VERSION:
                sys.exit('This mpy-cross is for another MicroPython: pip install "mpy-cross==1.22.*"')
    with open(os.path.join(firmware_dir, 'main.py'), 'rb') as f:
        files['main.py'] = f.read()
    return files


def plan(files, on_board):
    """(names to write, stale names to remove). A leftover .py would be loaded instead of its .mpy."""
    write = [n for n, data in files.items() if on_board.get(n) != hashlib.sha256(data).hexdigest()]
    stale = [m + '.py' for m in MODULES if m + '.py' in on_board]
    return write, stale


def start_up(port, seconds=7):
    """What the board prints as it starts."""
    import serial
    stop, out = time.time() + seconds, b''
    while time.time() < stop:
        try:
            with serial.Serial(port, 115200, timeout=0.3) as p:
                while time.time() < stop:
                    out += p.read(256)
        except (OSError, serial.SerialException):
            time.sleep(0.2)                 # its USB port goes away while it restarts
    return out.decode(errors='replace')


def main(argv=None):
    parser = argparse.ArgumentParser(prog='python3 -m crawler.flash', description=__doc__.split('\n\n')[0])
    parser.add_argument('--port', help='the board\'s USB port (default: the MicroPython board that\'s plugged in)')
    parser.add_argument('--check', action='store_true', help='compare only, change nothing')
    parser.add_argument('--mpy-cross', help='the compiler, if it isn\'t installed for this Python')
    args = parser.parse_args(argv)
    port = args.port
    if not port:
        found = glob.glob(BOARD_PORTS)
        if len(found) != 1:
            sys.exit('{} MicroPython boards on USB: give --port'.format(len(found) or 'No'))
        port = found[0]
    mpy_cross = args.mpy_cross or find_mpy_cross()
    if not mpy_cross:
        sys.exit('No mpy-cross: pip install "mpy-cross==1.22.*" (in a virtual environment), or give --mpy-cross')
    files = build(mpy_cross)
    board = Board(port)
    changed = False
    try:
        write, stale = plan(files, board.files())
        for name in stale:
            print('old source on the board:', name)
        for name in write:
            print('differs:', name)
        if not write and not stale:
            print('The board is up to date ({} files)'.format(len(files)))
        elif not args.check:
            changed = True
            if 'main.py' in board.files():
                board.remove('main.py')
            for name in stale:
                board.remove(name)
            for name in [n for n in write if n != 'main.py']:
                board.write(name, files[name])
            left, _ = plan(files, board.files())
            if [n for n in left if n != 'main.py']:
                sys.exit('Didn\'t write correctly: {}. main.py is left off: run this again.'.format(left))
            board.write('main.py', files['main.py'])
            if plan(files, board.files()) != ([], []):
                sys.exit('main.py didn\'t write correctly: run this again')
            print('Flashed and checked')
    finally:
        board.restart()
    if changed:
        print(start_up(port))


if __name__ == '__main__':
    main()
