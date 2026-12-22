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
