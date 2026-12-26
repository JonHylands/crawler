"""The overlay film's parts (autonomy/overlay.py), and the detector's box in the log."""

import json

import pytest

from autonomy import cyclelog
from autonomy.world import Detection, Sensors
from crawler.perception import cone_detections


def test_box_survives_the_log():
    boxed, plain = Detection('cone', 1.5, 2.0, 0.9, [0.4, 0.3, 0.5, 0.7]), Detection('cone', -3.0, 1.0, 0.8)
    sensors = Sensors(1.0, 'AUTONOMOUS', 0.0, 0.0, 0.0, 0.0, 0.0, [], [boxed, plain], None, None, 0.0)
    record = json.loads(json.dumps(cyclelog.sensors_record(sensors, [])))
    assert record['det'] == [['cone', 1.5, 2000, 0.9, [0.4, 0.3, 0.5, 0.7]], ['cone', -3.0, 1000, 0.8]]
    assert cyclelog.sensors_from_record(record, []).detections == [boxed, plain]


def test_box_is_in_the_whole_picture():
    # The detector sees the middle square of a 1920 x 1080 picture.
    raw = [(0.9, 0.0, 0.25, 1.0, 0.75, 0, 0, 2000)]
    found, = cone_detections(raw, 571, 208, 208, 416, tilt=0.0, frame_x=(420 / 1920, 1080 / 1920))
    assert found.box == pytest.approx([420 / 1920, 0.25, 1500 / 1920, 0.75])


def test_draws_a_detection_and_the_text(tmp_path):
    pytest.importorskip('PIL')
    from autonomy import overlay
    log, film = tmp_path / 'run.jsonl', tmp_path / 'run.oak.mp4'
    tick = {'k': 'c', 'run': True, 'nav': 'Approach', 'why': 'closing', 'speed': 0.3, 'heading': 90.0, 'odo': 5.0, 'rng': [40, None, 700]}
    info = [{'name': n, 'kind': k, 'bearing': 0.0} for n, k in (('front', 'bumper'), ('d0', 'depth'), ('d1', 'depth'))]
    records = [{'k': 'run', 'mission': 'Touch cone', 'range_info': info, 'profile': {'slow_range': 1.6}},
               dict(tick, ms=1000, det=[['cone', 2.0, 1500, 0.9, [0.4, 0.4, 0.6, 0.8]]]), dict(tick, ms=2000, odo=5.5)]
    log.write_text('\n'.join(json.dumps(r) for r in records))
    (tmp_path / 'run.oak.json').write_text(json.dumps({'segments': [{'ms': 900, 'video_s': 0.0}]}))
    run = overlay.Run(str(log), str(film))
    assert run.ms(0.1) == 1000
    assert overlay.text_lines(run, 2000) == ['Touch cone   1.0 s', 'Approach: closing', '0.30 m/s   0.50 m driven   heading 90°',
                                             'bumper sensor 40 mm']
    left_edge = (int(0.4 * overlay.WIDTH) + 1, int(0.6 * overlay.HEIGHT))
    assert overlay.draw(run, 1000, overlay.load_fonts()).getpixel(left_edge) == overlay.CONE
    assert overlay.draw(run, 2000, overlay.load_fonts()).getpixel(left_edge)[3] == 0      # long gone: not held
