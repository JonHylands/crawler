"""Camera recordings that belong to runs: video (H.264 in an MP4) and depth pictures, in
<log dir>/videos, timed by the cycle log's clock.

    <run id>.oak.mp4      the robot's camera; every frame carries its real time (t = 0: the first frame)
    <run id>.oak.depth    its depth pictures, losslessly (DepthWriter)
    <run id>.oak.json     what they are: {camera, run, seconds, segments: [{ms, video_s}], depth, ...}
    <start>_<mission>.mp4 or .webm, .json     a phone's, sent by the web URC's camera pane

`segments` says when each stretch of a video was filmed: at video_s seconds into it, the cycle
log's clock said ms. A phone gives the computer's clock instead (robot_ms), which the run header's
wall_ms turns into the log's (clips_of).

The MP4 is written as the frames come, already compressed, so stopping costs nothing. If the power
goes first, `recover` finishes it from the index kept beside it (.part.idx).

    python3 -m autonomy.recording LOG_DIR            # what's there; finishes any cut short
    python3 -m autonomy.recording X.depth --at 12.5  # one depth picture's distances, as a grid

Standard library only.
"""

import array
import glob
import json
import os
import queue
import shutil
import struct
import sys
import threading
import zlib

VIDEO_EXTENSIONS = ('.mp4', '.webm')
MIN_FREE_BYTES = 2_000_000_000


# -- H.264 into an MP4 ------------------------------------------------------------------------

def split_nals(data):
    """The NAL units of an H.264 byte stream (Annex B), without their start codes."""
    nals, start = [], data.find(b'\x00\x00\x01')
    while start >= 0:
        start += 3
        end = data.find(b'\x00\x00\x01', start)
        nal = data[start:] if end < 0 else data[start:end]
        nal = nal.rstrip(b'\x00')                # a four-byte start code's first zero, and padding
        if nal:
            nals.append(nal)
        start = end
    return nals


def _box(kind, *parts):
    body = b''.join(parts)
    return struct.pack('>I4s', len(body) + 8, kind) + body


def _full(kind, *parts, version=0, flags=0):
    return _box(kind, struct.pack('>I', version << 24 | flags), *parts)


MATRIX = struct.pack('>9I', 0x10000, 0, 0, 0, 0x10000, 0, 0, 0, 0x40000000)
FTYP = _box(b'ftyp', b'isom', struct.pack('>I', 0x200), b'isomiso2avc1mp41')


def _moov(width, height, sps, pps, samples, data_offset):
    """samples: [(ms, size, key)]. One millisecond is one tick of the movie's clock."""
    times = [s[0] for s in samples]
    steps = [max(1, b - a) for a, b in zip(times, times[1:])]
    steps.append(steps[-1] if steps else 50)
    runs = []
    for d in steps:
        if runs and runs[-1][1] == d:
            runs[-1][0] += 1
        else:
            runs.append([1, d])
    length, n = sum(steps), len(samples)
    keys = [i + 1 for i, s in enumerate(samples) if s[2]]
    avcc = _box(b'avcC', bytes([1, sps[1], sps[2], sps[3], 0xFF, 0xE1]), struct.pack('>H', len(sps)), sps,
                b'\x01', struct.pack('>H', len(pps)), pps)
    avc1 = _box(b'avc1', bytes(6), struct.pack('>H', 1), bytes(16), struct.pack('>HHIIIH', width, height, 0x480000, 0x480000, 0, 1),
                bytes(32), struct.pack('>Hh', 24, -1), avcc)
    stbl = _box(b'stbl',
                _full(b'stsd', struct.pack('>I', 1), avc1),
                _full(b'stts', struct.pack('>I', len(runs)), b''.join(struct.pack('>II', *r) for r in runs)),
                _full(b'stss', struct.pack('>I', len(keys)), struct.pack('>{}I'.format(len(keys)), *keys)),
                _full(b'stsc', struct.pack('>IIII', 1, 1, n, 1)),
                _full(b'stsz', struct.pack('>II', 0, n), struct.pack('>{}I'.format(n), *(s[1] for s in samples))),
                _full(b'co64', struct.pack('>IQ', 1, data_offset)))
    minf = _box(b'minf', _full(b'vmhd', bytes(8), flags=1), _box(b'dinf', _full(b'dref', struct.pack('>I', 1), _full(b'url ', flags=1))), stbl)
    mdia = _box(b'mdia', _full(b'mdhd', struct.pack('>IIIIHH', 0, 0, 1000, length, 0x55C4, 0)),
                _full(b'hdlr', bytes(4), b'vide', bytes(12), b'video\x00'), minf)
    tkhd = _full(b'tkhd', struct.pack('>IIIII', 0, 0, 1, 0, length), bytes(8), struct.pack('>hhhh', 0, 0, 0, 0), MATRIX,
                 struct.pack('>II', width << 16, height << 16), flags=3)
    mvhd = _full(b'mvhd', struct.pack('>IIII', 0, 0, 1000, length), struct.pack('>IH', 0x10000, 0x100), bytes(10), MATRIX,
                 bytes(24), struct.pack('>I', 2))
    return _box(b'moov', mvhd, _box(b'trak', tkhd, mdia))


class MP4Writer:
    """path is written as path.part, with its index beside it (path.part.idx), until close()."""

    def __init__(self, path, width, height):
        self.path, self.width, self.height = path, width, height
        self.file = open(path + '.part', 'wb')
        self.file.write(FTYP + struct.pack('>I4sQ', 1, b'mdat', 0))
        self.index = open(path + '.part.idx', 'w')
        self.sps = self.pps = None
        self.samples = []
        self.bytes = 0

    def parameters(self, sps, pps):
        self.sps, self.pps = sps, pps
        self.index.write(json.dumps({'width': self.width, 'height': self.height, 'sps': sps.hex(), 'pps': pps.hex()}) + '\n')

    def add(self, ms, nals, key):
        data = b''.join(struct.pack('>I', len(n)) + n for n in nals)
        self.file.write(data)
        self.samples.append((ms, len(data), key))
        self.bytes += len(data)
        self.index.write('[{},{},{}]\n'.format(ms, len(data), int(key)))
        if key:
            self.file.flush()                    # the frames before their index: recover trusts it
            self.index.flush()

    def close(self):
        """Returns True if there's a video."""
        self.file.close()
        self.index.close()
        return finish_mp4(self.path)


def finish_mp4(path):
    """path.part and its index into a playable path. False (and nothing kept) if no frame came."""
    part, idx = path + '.part', path + '.part.idx'
    head, samples = None, []
    with open(idx) as f:
        for line in f:
            try:
                record = json.loads(line)
            except ValueError:
                break                            # the line the power went on
            if isinstance(record, dict):
                head = head or record
            else:
                samples.append(tuple(record))
    first = len(FTYP) + 16
    room = os.path.getsize(part) - first
    while samples and sum(s[1] for s in samples) > room:
        samples.pop()
    if head is None or not samples:
        os.remove(part)
        os.remove(idx)
        return False
    size = sum(s[1] for s in samples)
    with open(part, 'r+b') as f:
        f.truncate(first + size)
        f.seek(len(FTYP) + 8)
        f.write(struct.pack('>Q', size + 16))
        f.seek(0, 2)
        f.write(_moov(head['width'], head['height'], bytes.fromhex(head['sps']), bytes.fromhex(head['pps']), samples, first))
    os.replace(part, path)
    os.remove(idx)
    return True


# -- depth pictures ---------------------------------------------------------------------------

DEPTH_FRAME = struct.Struct('<4sqI')             # b'DPTH', ms, the compressed length


class DepthWriter:
    """A JSON line ({width, height, unit: mm, fx, fy, cx, cy}), then per picture DEPTH_FRAME and its
    pixels: 16-bit mm, row by row, 0 for unknown; all the low bytes, then all the high ones (they
    pack smaller apart), zlib."""

    def __init__(self, path, header):
        self.path = path
        self.file = open(path, 'wb')
        self.file.write((json.dumps(dict({'k': 'depth', 'unit': 'mm'}, **header)) + '\n').encode())
        self.frames = 0
        self.bytes = 0

    def add(self, ms, data):
        data = bytes(data)
        packed = zlib.compress(data[0::2] + data[1::2], 1)
        self.file.write(DEPTH_FRAME.pack(b'DPTH', ms, len(packed)) + packed)
        self.frames += 1
        self.bytes += len(packed)
        if self.frames % 10 == 0:
            self.file.flush()

    def close(self):
        self.file.close()


class DepthReader:
    def __init__(self, path):
        self.path = path
        self.index = []                          # (ms, offset, length)
        with open(path, 'rb') as f:
            self.header = json.loads(f.readline())
            at, size = f.tell(), os.path.getsize(path)
            while at + DEPTH_FRAME.size <= size:
                f.seek(at)
                magic, ms, length = DEPTH_FRAME.unpack(f.read(DEPTH_FRAME.size))
                at += DEPTH_FRAME.size
                if magic != b'DPTH' or at + length > size:
                    break                        # cut short
                self.index.append((ms, at, length))
                at += length

    def at(self, ms):
        """(ms, pixels) of the picture nearest `ms`, or None. pixels: 16-bit little-endian bytes."""
        if not self.index:
            return None
        when, offset, length = min(self.index, key=lambda e: abs(e[0] - ms))
        with open(self.path, 'rb') as f:
            f.seek(offset)
            planes = zlib.decompress(f.read(length))
        half = len(planes) // 2
        data = bytearray(len(planes))
        data[0::2], data[1::2] = planes[:half], planes[half:]
        return when, bytes(data)

    def grid(self, ms, columns=16, rows=9):
        """The picture nearest `ms` as rows of median distances in mm (None: unknown)."""
        found = self.at(ms)
        if found is None:
            return None
        pixels, w, h = array.array('H', found[1]), self.header['width'], self.header['height']
        if sys.byteorder == 'big':
            pixels.byteswap()
        out = []
        for r in range(rows):
            line = []
            for c in range(columns):
                values = sorted(v for y in range(r * h // rows, (r + 1) * h // rows, 4)
                                for v in pixels[y * w + c * w // columns:y * w + (c + 1) * w // columns:4] if v)
                line.append(values[len(values) // 2] if values else None)
            out.append(line)
        return out


# -- recording --------------------------------------------------------------------------------

class Recorder:
    """Takes a camera's frames as they come and, between start and stop, files them on its own
    thread, so the caller never waits on the disk. Every frame goes to video() even when nothing is
    being recorded: a video can only start on a key frame, and needs the stream's parameters."""

    WAITING_DEPTH = 10            # pictures waiting for the disk: more, and new ones are dropped
    WAITING_VIDEO = 200

    def __init__(self, log=lambda text: None, min_free=MIN_FREE_BYTES):
        self.log = log
        self.min_free = min_free
        self.queue = queue.Queue()
        self.waiting = {'video': 0, 'depth': 0}
        self.lock = threading.Lock()
        self.sps = self.pps = None
        self.mp4 = self.depth_file = self.base = None
        self.last_sequence = None
        self.need_key = True
        self.thread = threading.Thread(target=self._work, name='recorder', daemon=True)
        self.thread.start()

    # -- from the camera's thread --

    def start(self, base, video, depth, meta=None):
        """base: the files' path without .mp4. video: {width, height}. depth: DepthWriter's header, or None."""
        self.queue.put(('start', base, video, depth, dict(meta or {})))

    def video(self, ms, data, sequence=None):
        self._put('video', self.WAITING_VIDEO, int(ms), bytes(data), sequence)

    def depth(self, ms, data):
        self._put('depth', self.WAITING_DEPTH, int(ms), data)

    def stop(self):
        self.queue.put(('stop',))

    def close(self, timeout=10.0):
        self.queue.put(('stop',))
        self.queue.put(('quit',))
        self.thread.join(timeout)

    def _put(self, kind, most, *args):
        with self.lock:
            if self.waiting[kind] >= most:
                if self.base:
                    self.dropped[kind] += 1
                return                           # (a gap in the video's sequence: see _video)
            self.waiting[kind] += 1
        self.queue.put((kind,) + args)

    # -- on its own thread --

    def _work(self):
        while True:
            kind, *args = self.queue.get()
            if kind in self.waiting:
                with self.lock:
                    self.waiting[kind] -= 1
            if kind == 'quit':
                return
            try:
                getattr(self, '_' + kind)(*args)
            except Exception as ex:              # a full or broken disk mustn't take the camera down
                self.log('Recording failed: {!r}'.format(ex))
                self.base = self.mp4 = self.depth_file = None

    def _start(self, base, video, depth, meta):
        if self.base:
            self._stop()
        os.makedirs(os.path.dirname(base) or '.', exist_ok=True)
        if shutil.disk_usage(os.path.dirname(base) or '.').free < self.min_free:
            self.log('Not recording: the disk is nearly full')
            return
        self.meta, self.dropped, self.need_key = meta, {'video': 0, 'depth': 0}, True
        self.mp4 = MP4Writer(base + '.mp4', video['width'], video['height'])
        self.depth_file = DepthWriter(base + '.depth', depth) if depth else None
        self.base = base
        self.log('Recording {}'.format(os.path.basename(base)))

    def _video(self, ms, data, sequence):
        nals = split_nals(data)
        for n in nals:
            if n[0] & 31 == 7:
                self.sps = n
            elif n[0] & 31 == 8:
                self.pps = n
        if sequence is not None:
            if self.last_sequence is not None and sequence != self.last_sequence + 1:
                self.need_key = True             # a frame is missing: the next ones build on it
            self.last_sequence = sequence
        picture = [n for n in nals if n[0] & 31 in (1, 5)]
        key = any(n[0] & 31 == 5 for n in picture)
        if self.mp4 is None or not picture or self.sps is None or self.pps is None or (self.need_key and not key):
            return
        self.need_key = False
        if self.mp4.sps is None:
            self.mp4.parameters(self.sps, self.pps)
        self.mp4.add(ms, picture, key)
        if key and shutil.disk_usage(os.path.dirname(self.base) or '.').free < self.min_free:
            self.log('Recording stopped: the disk is nearly full')
            self._stop()

    def _depth(self, ms, data):
        if self.depth_file is not None:
            self.depth_file.add(ms, data)

    def _stop(self):
        if not self.base:
            return
        base, mp4, depth = self.base, self.mp4, self.depth_file
        self.base = self.mp4 = self.depth_file = None
        if depth is not None:
            depth.close()
        samples = mp4.samples
        meta = dict(self.meta, dropped=self.dropped)
        if mp4.close():
            meta.update(video_details(samples), bytes=mp4.bytes)
        if depth is not None:
            meta['depth'] = {'frames': depth.frames, 'bytes': depth.bytes}
        write_details(base, meta)
        self.log('Recorded {}: {:.0f} s, {:.0f} MB of video, {} depth pictures, {:.0f} MB'.format(
            os.path.basename(base), meta.get('seconds', 0), mp4.bytes / 1e6, depth.frames if depth else 0,
            depth.bytes / 1e6 if depth else 0))


def video_details(samples):
    return {'frames': len(samples), 'seconds': (samples[-1][0] - samples[0][0]) / 1000.0,
            'segments': [{'ms': samples[0][0], 'video_s': 0.0}]}


def write_details(base, meta):
    with open(base + '.json.tmp', 'w') as f:
        json.dump(meta, f, indent=1)
    os.replace(base + '.json.tmp', base + '.json')


def recover(videos_dir):
    """Finish the recordings that were cut short (the power went). Returns their paths. Only when
    nothing is recording there."""
    done = []
    for idx in sorted(glob.glob(os.path.join(glob.escape(videos_dir), '*.mp4.part.idx'))):
        path = idx[:-len('.part.idx')]
        base = path[:-len('.mp4')]
        try:
            with open(idx) as f:
                samples = [tuple(json.loads(line)) for line in f if line.startswith('[') and line.endswith(']\n')]
            if not finish_mp4(path):
                continue
        except (OSError, ValueError):
            continue
        name = os.path.basename(base)
        meta = {'camera': name.rsplit('.', 1)[-1], 'run': name.rsplit('.', 1)[0], 'recovered': True}
        meta.update(video_details(samples))
        if os.path.exists(base + '.depth'):
            meta['depth'] = {'frames': len(DepthReader(base + '.depth').index)}
        write_details(base, meta)
        done.append(path)
    return done


# -- which clips show a run -------------------------------------------------------------------

def clips_of(videos_dir, header, end=None):
    """The clips that show a run, from its log's header (and end record): [{file, camera, seconds,
    segments: [{ms, video_s}] on the log's clock, depth: bool, approx: the phone's clock wasn't
    measured against the robot's}]."""
    run_id, start = header.get('id'), header.get('ms') or 0
    clips = []
    for path in sorted(glob.glob(os.path.join(glob.escape(videos_dir), '*.json'))):
        try:
            with open(path) as f:
                meta = json.load(f)
        except (OSError, ValueError):
            continue
        base = path[:-len('.json')]
        video = next((base + e for e in VIDEO_EXTENSIONS if os.path.exists(base + e)), None)
        depth = os.path.exists(base + '.depth')
        if not isinstance(meta, dict) or not (video or depth):
            continue
        approx = False
        if 'run' in meta:
            if meta['run'] != run_id:
                continue
            segments = meta.get('segments') or []
        else:                                    # a phone's: by the clocks
            if header.get('wall_ms') is None:
                continue
            segments = []
            for g in meta.get('segments') or []:
                wall = g.get('robot_ms', g.get('wall_ms'))
                approx = approx or 'robot_ms' not in g
                if wall is not None:
                    segments.append({'ms': int(round(wall - header['wall_ms'] + start)), 'video_s': g['video_s']})
            if not segments:
                continue
            last = segments[-1]
            over = last['ms'] + (meta.get('seconds', 0) - last['video_s']) * 1000
            if over < start or (end and end.get('ms') is not None and segments[0]['ms'] > end['ms']):
                continue
        clips.append({'file': os.path.basename(video) if video else None, 'camera': meta.get('camera') if 'run' in meta else 'phone',
                      'seconds': meta.get('seconds'), 'segments': segments, 'depth': depth,
                      'base': os.path.basename(base), 'approx': approx})
    return clips


def main(argv=None):
    import argparse
    parser = argparse.ArgumentParser(prog='python3 -m autonomy.recording')
    parser.add_argument('path', help='the log folder, or a .depth file')
    parser.add_argument('--at', type=float, default=0.0, help='a .depth file: seconds from its start')
    args = parser.parse_args(argv)
    if args.path.endswith('.depth'):
        reader = DepthReader(args.path)
        print('{}: {} pictures'.format(reader.header, len(reader.index)))
        if reader.index:
            for line in reader.grid(reader.index[0][0] + args.at * 1000):
                print(' '.join('   .' if v is None else '{:4.1f}'.format(v / 1000) for v in line))
        return
    videos = os.path.join(args.path, 'videos')
    for path in recover(videos):
        print('finished', path)
    for path in sorted(glob.glob(os.path.join(glob.escape(videos), '*'))):
        print('{:8.1f} MB  {}'.format(os.path.getsize(path) / 1e6, os.path.basename(path)))


if __name__ == '__main__':
    main()
