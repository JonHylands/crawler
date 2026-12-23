"""The OAK-D failing to start: a clear error soon, not a wait and a crash later."""
import json
import time

import pytest

from crawler import oak


def broken_model(tmp_path):
    """A model whose blob isn't one: the camera process fails whether or not there's a camera or
    DepthAI here."""
    blob, json_path = oak.model_paths(str(tmp_path))
    with open(blob, 'wb') as f:
        f.write(b'not a blob')
    meta = {'classes': 1, 'coordinates': 4, 'anchors': [10, 13], 'anchor_masks': {'side26': [0]},
            'iou_threshold': 0.5, 'confidence_threshold': 0.5}
    with open(json_path, 'w') as f:
        json.dump({'nn_config': {'input_size': '416x416', 'NN_specific_metadata': meta}}, f)
    return str(tmp_path)


def test_a_camera_that_cannot_start_says_why_at_once(tmp_path):
    started = time.monotonic()
    with pytest.raises(RuntimeError, match='the OAK-D did not start') as error:
        oak.OAKPerception(model_dir=broken_model(tmp_path), ready_timeout=20.0)
    assert time.monotonic() - started < 15.0               # (the failure, not the timeout)
    assert 'gave no answer' not in str(error.value)


def test_turning_the_right_lens():
    """The correction for a moved lens: about the upright axis only, and still a rotation."""
    square = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    assert oak.turn(square, 0) == square
    assert oak.turn(square, 90)[0] == pytest.approx([0, 0, 1]) and oak.turn(square, 90)[2] == pytest.approx([-1, 0, 0])
    there_and_back = oak.turn(oak.turn([[0.6, 0, 0.8], [0, 1, 0], [-0.8, 0, 0.6]], 0.3), -0.3)
    assert there_and_back[0] == pytest.approx([0.6, 0, 0.8]) and there_and_back[2] == pytest.approx([-0.8, 0, 0.6])


def _chatty(conn, settings):
    """A camera process that sends all the time, as the real one does, and stops when it's told to."""
    conn.send(('ready', None))
    while not (conn.poll() and conn.recv()[0] == 'quit'):
        conn.send(('depth', 0.0, [(0, 0.0, 0.0, 0.0)] * 135))


def test_closing_a_camera_nobody_was_reading(monkeypatch):
    monkeypatch.setattr(oak, '_camera_process', _chatty)
    camera = oak.OAKPerception(cones=False)
    time.sleep(0.3)                                        # its pipe fills up
    started = time.monotonic()
    camera.close()
    assert time.monotonic() - started < 3.0 and camera.process.exitcode == 0
