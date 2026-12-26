"""A second film with what the robot saw and thought drawn on it: the objects it detected, with their distance
and bearing, the depth grid, and a few lines of live text.

    python3 -m autonomy.overlay logs/runs/2026-12-26_14-09-39_Touch-cone.jsonl      (or nothing: the newest filmed run)

It writes <the film's name>-overlay.mp4 beside the film. For the desk, not the robot: it needs ffmpeg and Pillow.
Everything comes from the cycle log and the camera's own files (recording.py):

- The box round an object is the detector's. A log without boxes gets a line at the object's bearing.
- The numbers on the picture are the depth pictures' medians, in metres, one per cell. Near ones are tinted.
- The strip along the bottom is what it steers by: the nearest obstacle in each column, the floor left out.
  A dash is no reading: nothing in range, or nothing it could measure.
"""

import argparse
import bisect
import glob
import json
import math
import os
import subprocess
import sys

from .recording import DepthReader

WIDTH, HEIGHT, FPS = 1280, 720, 20
COLUMNS, ROWS = 15, 9
HELD_MS = 250                 # a detection stays drawn this long, unless there's a newer one
STRIP = 44                    # pixels
FONTS = ('/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf', '/Library/Fonts/Arial Bold.ttf', 'arialbd.ttf')
WHITE, CONE, DARK = (255, 255, 255, 255), (60, 255, 120, 255), (0, 0, 0, 150)


class Run:
    """A run's log and one camera's files, asked for by the log's clock (ms)."""

    def __init__(self, log_path, film):
        with open(log_path) as f:
            records = [json.loads(line) for line in f if line.strip()]
        self.header = records[0]
        self.cycles = [r for r in records if r.get('k') == 'c']
        self.times = [r['ms'] for r in self.cycles]
        self.seen = [r for r in self.cycles if r.get('det')]
        self.seen_times = [r['ms'] for r in self.seen]
        self.start = next((r['ms'] for r in self.cycles if r.get('run')), self.times[0])
        self.started_at = next((r.get('odo') or 0.0 for r in self.cycles if r.get('run')), 0.0)
        with open(film[:-len('.mp4')] + '.json') as f:
            self.film = json.load(f)
        depth = film[:-len('.mp4')] + '.depth'
        self.depth = DepthReader(depth) if os.path.exists(depth) else None
        kinds = [i['kind'] for i in self.header.get('range_info', [])]
        self.sectors = [i for i, kind in enumerate(kinds) if kind == 'depth']
        self.bumpers = [i for i, kind in enumerate(kinds) if kind == 'bumper']
        self.near = (self.header.get('profile') or {}).get('slow_range', 1.5)

    def ms(self, video_s):
        """The log's clock at this many seconds into the film."""
        segment = [s for s in self.film['segments'] if s['video_s'] <= video_s + 1e-6][-1]
        return segment['ms'] + (video_s - segment['video_s']) * 1000

    def cycle(self, ms):
        i = bisect.bisect_right(self.times, ms) - 1
        return self.cycles[max(0, i)]

    def detections(self, ms):
        i = bisect.bisect_right(self.seen_times, ms) - 1
        return self.seen[i]['det'] if i >= 0 and ms - self.seen_times[i] <= HELD_MS else []

    def across(self, bearing):
        """Where a bearing is across the picture, 0..1, by the camera's own calibration; None without one."""
        h = self.depth.header if self.depth else {}
        if 'fx' not in h:
            return None
        return (h['cx'] + h['fx'] * math.tan(math.radians(bearing))) / h['width']


def side(bearing):
    return 'ahead' if abs(bearing) < 0.5 else '{:.0f}° {}'.format(abs(bearing), 'right' if bearing > 0 else 'left')


def text_lines(run, ms):
    """The live text: [line, ...]."""
    c = run.cycle(ms)
    lines = ['{}   {:.1f} s'.format(run.header.get('mission', ''), (ms - run.start) / 1000),
             '{}{}'.format(c.get('nav') or '', ': ' + c['why'] if c.get('why') else ''),
             '{:.2f} m/s   {:.2f} m driven   heading {:.0f}°'.format(
                 c.get('speed') or 0, (c.get('odo') or 0) - run.started_at, c.get('heading') or 0)]
    ranges = c.get('rng') or []
    gaps = [ranges[i] for i in run.bumpers if i < len(ranges) and ranges[i] is not None]
    if gaps:
        lines.append('bumper sensor {} mm'.format(min(gaps)))
    return lines


def tint(metres, near):
    """How a distance is coloured: red close, amber getting there, or not at all."""
    if metres < near / 2:
        return (255, 40, 40, 90)
    if metres < near:
        return (255, 170, 0, 70)
    return None


def draw(run, ms, fonts, grid=True):
    """A transparent picture to lay over the film's frame at `ms`."""
    from PIL import Image, ImageDraw
    image = Image.new('RGBA', (WIDTH, HEIGHT), (0, 0, 0, 0))
    d = ImageDraw.Draw(image)
    small, medium = fonts
    if grid and run.depth is not None:
        for r, row in enumerate(run.depth.grid(ms, COLUMNS, ROWS) or []):
            for c, mm in enumerate(row):
                x0, y0, x1, y1 = c * WIDTH / COLUMNS, r * HEIGHT / ROWS, (c + 1) * WIDTH / COLUMNS, (r + 1) * HEIGHT / ROWS
                d.rectangle([x0, y0, x1, y1], fill=tint(mm / 1000, run.near) if mm else None, outline=(255, 255, 255, 40))
                if mm:
                    d.text(((x0 + x1) / 2, (y0 + y1) / 2), '{:.1f}'.format(mm / 1000), font=small, anchor='mm',
                           fill=(255, 255, 255, 190), stroke_width=1, stroke_fill=(0, 0, 0, 160))
    ranges = run.cycle(ms).get('rng') or []
    if run.sectors and max(run.sectors) < len(ranges):
        n = len(run.sectors)
        for k, i in enumerate(run.sectors):
            x0, x1, mm = k * WIDTH / n, (k + 1) * WIDTH / n, ranges[i]
            colour = tint(mm / 1000, run.near) if mm is not None else None
            d.rectangle([x0, HEIGHT - STRIP, x1, HEIGHT], fill=colour[:3] + (210,) if colour else DARK, outline=(255, 255, 255, 90))
            d.text(((x0 + x1) / 2, HEIGHT - STRIP / 2), '-' if mm is None else '{:.1f}'.format(mm / 1000), font=small,
                   anchor='mm', fill=WHITE)
    for kind, bearing, mm, confidence, *box in run.detections(ms):
        label = '{} {:.2f} m, {}, {:.0f}%'.format(kind, mm / 1000, side(bearing), confidence * 100)
        if box:
            x0, y0, x1, y1 = (v * s for v, s in zip(box[0], (WIDTH, HEIGHT, WIDTH, HEIGHT)))
            d.rectangle([x0, y0, x1, y1], outline=CONE, width=4)
            x, y = (x0 + x1) / 2, y0 - 8
        else:
            at = run.across(bearing)
            if at is None:
                continue
            x, y = at * WIDTH, HEIGHT * 0.36
            d.line([x, y, x, HEIGHT * 0.8], fill=CONE, width=3)
        half = d.textlength(label, font=medium) / 2 + 8
        x, y = min(max(x, half), WIDTH - half), max(y, 34)
        d.rectangle([x - half, y - 32, x + half, y], fill=DARK)
        d.text((x, y - 16), label, font=medium, anchor='mm', fill=CONE)
    lines = text_lines(run, ms)
    d.rectangle([0, 0, max(d.textlength(t, font=medium) for t in lines) + 24, 30 * len(lines) + 12], fill=DARK)
    for i, line in enumerate(lines):
        d.text((12, 6 + 30 * i), line, font=medium, fill=WHITE)
    return image


def load_fonts():
    from PIL import ImageFont
    path = next((p for p in FONTS if os.path.exists(p)), None)
    return [ImageFont.truetype(path, size) if path else ImageFont.load_default(size) for size in (17, 23)]


def make(log_path, film, out=None, grid=True):
    """Film in, film with the overlay out. Returns its path."""
    from PIL import Image
    run, fonts = Run(log_path, film), load_fonts()
    out = out or film[:-len('.mp4')] + '-overlay.mp4'
    size = '{}x{}'.format(WIDTH, HEIGHT)
    reader = subprocess.Popen(['ffmpeg', '-v', 'error', '-i', film, '-vf', 'fps={},scale={}:{}'.format(FPS, WIDTH, HEIGHT),
                               '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-'], stdout=subprocess.PIPE)
    writer = subprocess.Popen(['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', size, '-r', str(FPS),
                               '-i', '-', '-c:v', 'libx264', '-crf', '20', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out],
                              stdin=subprocess.PIPE)
    n = 0
    while True:
        data = reader.stdout.read(WIDTH * HEIGHT * 3)
        if len(data) < WIDTH * HEIGHT * 3:
            break
        frame = Image.frombytes('RGB', (WIDTH, HEIGHT), data)
        over = draw(run, run.ms(n / FPS), fonts, grid)
        frame.paste(over, (0, 0), over)
        writer.stdin.write(frame.tobytes())
        n += 1
    writer.stdin.close()
    if reader.wait() or writer.wait() or not n:
        raise RuntimeError('ffmpeg could not make {}'.format(out))
    return out


def films_of(log_path):
    base = os.path.basename(log_path)[:-len('.jsonl')]
    videos = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(log_path))), 'videos')
    return [f for f in sorted(glob.glob(os.path.join(glob.escape(videos), glob.escape(base) + '.*.mp4')))
            if not f.endswith('-overlay.mp4') and os.path.exists(f[:-len('.mp4')] + '.json')]


def main():
    parser = argparse.ArgumentParser(description='Draw what the robot saw on the film of a run.')
    parser.add_argument('log', nargs='?', help='the run\'s .jsonl (default: the newest filmed run in logs/runs)')
    parser.add_argument('--no-grid', action='store_true', help='leave out the depth grid')
    args = parser.parse_args()
    logs = [args.log] if args.log else sorted(glob.glob('logs/runs/*.jsonl'), key=os.path.getmtime, reverse=True)
    log_path = next((p for p in logs if films_of(p)), None)
    if log_path is None:
        sys.exit('No film found for {}'.format(args.log or 'any run in logs/runs'))
    for film in films_of(log_path):
        print(make(log_path, film, grid=not args.no_grid))


if __name__ == '__main__':
    main()
