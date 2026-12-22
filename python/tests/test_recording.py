"""Camera recordings (autonomy/recording.py), and serving them beside their runs."""
import array
import http.client
import json
import os
import shutil
import subprocess
import time

import pytest

from autonomy import recording
from autonomy.live import LiveHub, serve_live
from test_by_hand import drive

needs_ffmpeg = pytest.mark.skipif(shutil.which('ffmpeg') is None, reason='no ffmpeg to make and check H.264 with')
START = b'\x00\x00\x00\x01'
SPS, PPS = bytes([0x67, 77, 0, 40, 1, 2, 3]), bytes([0x68, 1, 2])


def frame(key, n=0):
    return (START + SPS + START + PPS if key else b'') + START + bytes([0x65 if key else 0x41, 9, n % 250 + 1, 7])


def depth_picture(mm, width=64, height=36):
    return array.array('H', [mm] * (width * height)).tobytes()


def record(base, frames=40, depth=True, **kw):
    said = []
    r = recording.Recorder(log=said.append, min_free=kw.pop('min_free', 0))
    r.video(900, frame(True), 0)                                      # before the start: not kept
    r.start(str(base), {'width': 640, 'height': 360}, {'width': 64, 'height': 36} if depth else None,
            {'camera': 'oak', 'run': 'R1'})
    for i in range(frames):
        r.video(1000 + 50 * i, frame(i % 20 == 5, i), i + 1)
        if depth and i % 2 == 0:
            r.depth(1000 + 50 * i, depth_picture(1000 + i))
        time.sleep(0.0005)
    r.close()
    return said, r


def test_a_recording_starts_on_a_key_frame_and_says_when(tmp_path):
    said, _ = record(tmp_path / 'R1.oak')
    meta = json.load(open(tmp_path / 'R1.oak.json'))
    assert meta['segments'] == [{'ms': 1250, 'video_s': 0.0}] and meta['frames'] == 35     # the first key frame
    assert meta['seconds'] == pytest.approx(1.7) and meta['depth']['frames'] == 20
    assert not list(tmp_path.glob('*.part*')) and 'Recorded R1.oak' in said[-1]


def test_depth_pictures_come_back_exactly(tmp_path):
    record(tmp_path / 'R1.oak')
    reader = recording.DepthReader(str(tmp_path / 'R1.oak.depth'))
    ms, pixels = reader.at(1512)
    assert ms == 1500 and pixels == depth_picture(1010)
    assert reader.grid(1512, 4, 2) == [[1010] * 4] * 2


def test_a_lost_frame_waits_for_the_next_key_frame(tmp_path):
    r = recording.Recorder(min_free=0)
    r.start(str(tmp_path / 'x'), {'width': 640, 'height': 360}, None)
    for i in [0, 1, 2, 4, 5, 10, 11]:                                 # 3 is lost; 10 is a key frame, after a gap
        r.video(i * 50, frame(i in (0, 10), i), i)
    r.close()
    assert json.load(open(tmp_path / 'x.json'))['frames'] == 5        # 0 1 2, 10 11


def test_the_power_goes(tmp_path):
    w = recording.MP4Writer(str(tmp_path / 'R1.oak.mp4'), 640, 360)
    w.parameters(SPS, PPS)
    for i in range(10):
        w.add(i * 50, [b'\x65abc'], True)
    w.index.write('[500,')
    w.index.flush()
    w.file.flush()
    d = recording.DepthWriter(str(tmp_path / 'R1.oak.depth'), {'width': 64, 'height': 36})
    for i in range(3):
        d.add(i, depth_picture(500))
    d.file.write(b'DPTH12')
    d.close()
    assert [os.path.basename(p) for p in recording.recover(str(tmp_path))] == ['R1.oak.mp4']
    meta = json.load(open(tmp_path / 'R1.oak.json'))
    assert meta['run'] == 'R1' and meta['camera'] == 'oak' and meta['frames'] == 10 and meta['depth']['frames'] == 3
    assert recording.recover(str(tmp_path)) == []


def test_a_full_disk_is_left_alone(tmp_path):
    said, _ = record(tmp_path / 'R1.oak', min_free=1 << 62)
    assert 'nearly full' in said[0] and not list(tmp_path.iterdir())


@needs_ffmpeg
def test_real_video_plays_with_its_real_times(tmp_path):
    raw = subprocess.run(['ffmpeg', '-v', 'error', '-f', 'lavfi', '-i', 'testsrc=size=640x360:rate=20:duration=3', '-c:v', 'libx264',
                          '-bf', '0', '-g', '20', '-x264-params', 'aud=1:repeat-headers=1:slices=1', '-pix_fmt', 'yuv420p', '-f', 'h264', '-'],
                         capture_output=True, check=True).stdout
    pictures = [START + b'\x09' + p for p in raw.split(START + b'\x09')[1:]]
    assert len(pictures) == 60
    r = recording.Recorder(min_free=0)
    r.start(str(tmp_path / 'v'), {'width': 640, 'height': 360}, None)
    times = [i * 50 + (400 if i >= 40 else 0) for i in range(60)]    # the camera stalls for 0.4 s at 2 s
    for i, (ms, p) in enumerate(zip(times, pictures)):
        r.video(5000 + ms, p, i)
    r.close()
    out = subprocess.run(['ffprobe', '-v', 'error', '-select_streams', 'v', '-show_entries', 'frame=pts_time,width,height', '-of', 'csv=p=0',
                          str(tmp_path / 'v.mp4')], capture_output=True, text=True)
    assert out.stderr == ''
    got = [round(float(next(x for x in line.split(',') if '.' in x)) * 1000) for line in out.stdout.split()]
    assert got == times


def test_clips_find_their_runs(tmp_path):
    record(tmp_path / 'R1.oak')
    phone = {'name': 'p.mp4', 'seconds': 8, 'segments': [{'wall_ms': 1, 'robot_ms': 1_000_002_000, 'video_s': 0},
                                                         {'wall_ms': 2, 'robot_ms': 1_000_009_000, 'video_s': 5}]}
    (tmp_path / 'p.mp4').write_bytes(b'x')
    (tmp_path / 'p.json').write_text(json.dumps(phone))
    header = {'id': 'R1', 'ms': 500, 'wall_ms': 1_000_000_000}
    oak, held = sorted(recording.clips_of(str(tmp_path), header, {'ms': 20000}), key=lambda c: c['camera'])
    assert oak['camera'] == 'oak' and oak['depth'] and oak['segments'][0]['ms'] == 1250
    assert held['camera'] == 'phone' and not held['approx']
    assert held['segments'] == [{'ms': 2500, 'video_s': 0}, {'ms': 9500, 'video_s': 5}]
    assert recording.clips_of(str(tmp_path), dict(header, id='R2', wall_ms=1_000_100_000)) == []


def test_record_rc_records_and_other_missions_do_not(tmp_path):
    asked = []

    class Camera:
        def start_recording(self, base, run_id):
            asked.append((base, run_id))

        def stop_recording(self):
            asked.append('stop')

    def script(sim, controller):
        if controller.brain is None:
            p = sim.platform.perception
            p.start_recording, p.stop_recording = Camera().start_recording, Camera().stop_recording
    sim, controller, _ = drive(tmp_path, script=script)
    controller.end_mission('over')
    (base, run_id), stop = asked
    assert stop == 'stop' and base == os.path.join(str(tmp_path), 'videos', run_id + '.oak')
    header = json.loads(open(tmp_path / 'runs' / (run_id + '.jsonl')).readline())
    assert header['id'] == run_id and abs(header['wall_ms'] - time.time() * 1000) < 60000


def test_the_server_gives_clips_parts_and_depth(tmp_path):
    (tmp_path / 'runs').mkdir()
    (tmp_path / 'runs' / 'R1.jsonl').write_text(json.dumps({'k': 'run', 'id': 'R1', 'ms': 0, 'version': 2}) + '\n')
    record(tmp_path / 'videos' / 'R1.oak')
    server = serve_live(LiveHub(), '127.0.0.1', 0, runs_dir=str(tmp_path / 'runs'))

    def get(path, **headers):
        c = http.client.HTTPConnection('127.0.0.1', server.server_address[1], timeout=5)
        c.request('GET', path, headers=headers)
        r = c.getresponse()
        return r, r.read()
    try:
        r, body = get('/clips?run=R1')
        assert json.loads(body)[0]['file'] == 'R1.oak.mp4'
        whole = (tmp_path / 'videos' / 'R1.oak.mp4').read_bytes()
        assert get('/videos/R1.oak.mp4')[1] == whole
        r, body = get('/videos/R1.oak.mp4', Range='bytes=10-19')
        assert r.status == 206 and body == whole[10:20] and r.getheader('Content-Range') == 'bytes 10-19/{}'.format(len(whole))
        assert get('/videos/R1.oak.mp4', Range='bytes=-5')[1] == whole[-5:]
        assert get('/videos/R1.oak.mp4', Range='bytes=99999999-')[0].status == 416
        r, body = get('/depth?clip=R1.oak&ms=1500')
        assert r.getheader('X-Depth-Ms') == '1500' and body == depth_picture(1010)
        for bad in ('/videos/../runs/R1.jsonl', '/videos/R1.oak.json', '/videos/none.mp4', '/depth?clip=../x&ms=1', '/depth?clip=none'):
            assert get(bad)[0].status == 404
    finally:
        server.shutdown()
        server.server_close()
