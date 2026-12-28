"""The OAK-D Lite, in its own process: cones (ConeSlayer, on the camera) and depth sectors.

On the camera (DepthAI v2 API, as rpi4/write_obstacles.py):

    mono L + R -> StereoDepth (aligned to the colour camera) -+-> SpatialLocationCalculator: a
                                                              |   15 x 9 grid -> depth sectors
    colour 1080p -> 416 x 416 preview -> YoloSpatialDetectionNetwork (ConeSlayer) -> boxes,
                                                                  each with its stereo position

ConeSlayer (github.com/mkrupczak3/Coneslayer, GPL-3.0) is YOLOv7-tiny trained on traffic cones:
one class, 416 x 416 input, about 30 fps on the Myriad X. Its blob and its JSON (the anchors and
thresholds) are fetched once with

    python3 -m crawler.oak --fetch          # to ~/crawler-models/coneslayer/

and `python3 -m crawler.oak` shows what the camera sees, for bringing it up (see --help).

The preview is a square: `crop` (the default) takes the middle of the frame, which the detector
sees as it was trained but only about 40 degrees wide; `full` squashes the whole width (about 69
degrees) into it, which makes cones look thinner than the detector learned them. The detector's
real field of view comes from the camera's calibration, and the platform gives it to the world
model, so a cone out of the detector's view isn't counted as missing.

Only metadata comes back over USB for driving (the depth grid's 135 positions and the cone boxes):
the pipeline runs on the camera, so a Pi keeps up at 20-30 Hz with CPU to spare. With record=True the
camera also sends its 1080p colour video, H.264 encoded on the camera (1 MB/s), and ten 640 x 360
depth pictures a second (5 MB/s), and start_recording files them (autonomy/recording.py).

The pure arithmetic (boxes to bearings and ranges; depth grid to sectors) is perception.py, and
tested there. This file needs the camera.
"""

import json
import math
import multiprocessing as mp
import os
import queue
import signal
import time

from autonomy.log import log

from .perception import Perception, cone_detections, depth_sectors

COLUMNS = 15
ROWS = 9
MODEL_DIR = os.path.expanduser('~/crawler-models/coneslayer')
MODEL_URL = 'https://raw.githubusercontent.com/mkrupczak3/Coneslayer/main/'
MODEL_FILES = ('coneslayer_openvino_2022.1_6shave.blob', 'coneslayer.json')
DEPTH_WIDTH, DEPTH_HEIGHT, DEPTH_FPS = 640, 360, 10      # the recorded depth pictures
VIDEO_KBPS = 8000                               # 60 MB a minute
NOMINAL_HFOV = {'crop': 39.0, 'full': 69.0}     # if the calibration can't be read


def model_paths(model_dir=MODEL_DIR):
    return tuple(os.path.join(model_dir, f) for f in MODEL_FILES)


def fetch_model(model_dir=MODEL_DIR):
    import urllib.request
    os.makedirs(model_dir, exist_ok=True)
    for name, path in zip(MODEL_FILES, model_paths(model_dir)):
        if os.path.exists(path):
            print('have', path)
            continue
        print('fetching', name)
        urllib.request.urlretrieve(MODEL_URL + name, path + '.part')
        os.replace(path + '.part', path)
    return model_paths(model_dir)


def load_model_config(json_path):
    with open(json_path) as f:
        config = json.load(f)
    meta = config['nn_config']['NN_specific_metadata']
    width, height = (int(v) for v in config['nn_config']['input_size'].split('x'))
    return {'width': width, 'height': height, 'classes': meta['classes'], 'coordinates': meta['coordinates'],
            'anchors': meta['anchors'], 'anchor_masks': meta['anchor_masks'],
            'iou': meta['iou_threshold'], 'confidence': meta['confidence_threshold'],
            'labels': config.get('mappings', {}).get('labels', [])}


def build_pipeline(dai, settings):
    model, record = settings.get('model'), settings.get('record')
    pipeline = dai.Pipeline()

    left = pipeline.create(dai.node.MonoCamera)
    left.setResolution(dai.MonoCameraProperties.SensorResolution.THE_480_P)
    left.setBoardSocket(dai.CameraBoardSocket.LEFT)
    right = pipeline.create(dai.node.MonoCamera)
    right.setResolution(dai.MonoCameraProperties.SensorResolution.THE_480_P)
    right.setBoardSocket(dai.CameraBoardSocket.RIGHT)
    stereo = pipeline.create(dai.node.StereoDepth)
    stereo.setConfidenceThreshold(50)
    stereo.setLeftRightCheck(True)
    stereo.setExtendedDisparity(True)
    stereo.setDepthAlign(dai.CameraBoardSocket.RGB)
    if record:
        stereo.setOutputSize(DEPTH_WIDTH, DEPTH_HEIGHT)      # (else the colour frame's: 4 MB a picture)
    left.out.link(stereo.left)
    right.out.link(stereo.right)

    slc = pipeline.create(dai.node.SpatialLocationCalculator)
    for x in range(COLUMNS):
        for y in range(ROWS):
            config = dai.SpatialLocationCalculatorConfigData()
            config.depthThresholds.lowerThreshold = 200
            config.depthThresholds.upperThreshold = 10000
            config.roi = dai.Rect(dai.Point2f(x / COLUMNS, y / ROWS), dai.Point2f((x + 1) / COLUMNS, (y + 1) / ROWS))
            config.calculationAlgorithm = dai.SpatialLocationCalculatorAlgorithm.MEDIAN
            slc.initialConfig.addROI(config)
    stereo.depth.link(slc.inputDepth)
    slc_out = pipeline.create(dai.node.XLinkOut)
    slc_out.setStreamName('slc')
    slc.out.link(slc_out.input)

    if model is not None or record:
        colour = pipeline.create(dai.node.ColorCamera)
        colour.setBoardSocket(dai.CameraBoardSocket.RGB)
        colour.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
        colour.setFps(settings.get('fps', 20))
    if record:
        encoder = pipeline.create(dai.node.VideoEncoder)
        encoder.setDefaultProfilePreset(settings.get('fps', 20), dai.VideoEncoderProperties.Profile.H264_MAIN)
        encoder.setKeyframeFrequency(settings.get('fps', 20))        # one a second: a recording starts on one
        encoder.setNumBFrames(0)                                     # frames come in the order they're shown
        encoder.setBitrateKbps(VIDEO_KBPS)
        colour.video.link(encoder.input)
        video_out = pipeline.create(dai.node.XLinkOut)
        video_out.setStreamName('video')
        encoder.bitstream.link(video_out.input)
        depth_out = pipeline.create(dai.node.XLinkOut)
        depth_out.setStreamName('depth')
        # (not depth_out.setFpsLimit: in DepthAI 2.34 it lets through one picture in 8 s, not 10 a
        # second; they're thinned in _run_camera instead, which costs ~13 MB/s more over USB)
        depth_out.input.setBlocking(False)
        depth_out.input.setQueueSize(1)
        stereo.depth.link(depth_out.input)
    if model is not None:
        colour.setPreviewSize(model['width'], model['height'])
        colour.setPreviewKeepAspectRatio(settings['view'] == 'crop')
        colour.setInterleaved(False)
        colour.setColorOrder(dai.ColorCameraProperties.ColorOrder.BGR)
        net = pipeline.create(dai.node.YoloSpatialDetectionNetwork)
        net.setBlobPath(settings['blob'])
        net.setConfidenceThreshold(min(model['confidence'], settings.get('confidence', 1.0)) * 0.8)
        net.setNumClasses(model['classes'])
        net.setCoordinateSize(model['coordinates'])
        net.setAnchors(model['anchors'])
        net.setAnchorMasks(model['anchor_masks'])
        net.setIouThreshold(model['iou'])
        net.setBoundingBoxScaleFactor(0.4)      # depth from the middle of the box: the cone, not round it
        net.setDepthLowerThreshold(200)
        net.setDepthUpperThreshold(10000)
        net.input.setBlocking(False)
        colour.preview.link(net.input)
        stereo.depth.link(net.inputDepth)
        nn_out = pipeline.create(dai.node.XLinkOut)
        nn_out.setStreamName('nn')
        net.out.link(nn_out.input)
    return pipeline


def turn(rotation, degrees):
    """A 3 x 3 rotation matrix (rows), turned this much more about the camera's upright axis."""
    c, s = math.cos(math.radians(degrees)), math.sin(math.radians(degrees))
    x, y, z = rotation
    return [[c * a + s * b for a, b in zip(x, z)], list(y), [c * b - s * a for a, b in zip(x, z)]]


def correct_stereo(dai, device, pipeline, degrees):
    """Use the camera's stored calibration with its right depth lens turned by `degrees`, for this run
    only (nothing is written to the camera). A lens that has moved a third of a degree since the
    calibration puts something 2.8 m away at 3.4."""
    left, right = dai.CameraBoardSocket.CAM_B, dai.CameraBoardSocket.CAM_C
    calibration = device.readCalibration()
    m = calibration.getCameraExtrinsics(left, right)
    calibration.setCameraExtrinsics(left, right, turn([row[:3] for row in m[:3]], degrees), [row[3] for row in m[:3]],
                                    calibration.getCameraTranslationVector(left, right, True))
    pipeline.setCalibrationData(calibration)


def _camera_process(conn, settings):
    signal.signal(signal.SIGINT, signal.SIG_IGN)      # Ctrl-C reaches us too: finish the files first
    said = queue.SimpleQueue()                        # the recorder's thread mustn't use the pipe
    recorder = None
    try:
        import depthai as dai
        from autonomy.recording import Recorder
        pipeline = build_pipeline(dai, settings)
        recorder = Recorder(log=said.put) if settings.get('record') else None
        _run_camera(dai, conn, settings, pipeline, recorder, said)
    except (BrokenPipeError, EOFError):
        pass                                          # the controller's gone
    except Exception as ex:                           # (no camera, no DepthAI, a bad blob, unplugged...)
        try:
            conn.send(('error', '{}: {}'.format(type(ex).__name__, ex)))
        except OSError:
            pass
    finally:
        if recorder:
            recorder.close()
            try:
                while not said.empty():
                    conn.send(('log', said.get()))
            except OSError:
                pass


def _run_camera(dai, conn, settings, pipeline, recorder, said):
    model, record, parent = settings.get('model'), settings.get('record'), os.getppid()
    stereo_yaw = settings.get('stereo_yaw', 0.0)
    depth_header = {'width': DEPTH_WIDTH, 'height': DEPTH_HEIGHT, 'stereo_yaw': stereo_yaw}
    speed = dai.UsbSpeed.HIGH if settings.get('usb2') else dai.UsbSpeed.SUPER
    with dai.Device(dai.OpenVINO.VERSION_UNIVERSAL, speed) as device:
        if stereo_yaw:
            correct_stereo(dai, device, pipeline, stereo_yaw)
        device.startPipeline(pipeline)
        intrinsics = None
        if model is not None:
            w, h = model['width'], model['height']
            try:
                calib = device.readCalibration()
                if settings['view'] == 'crop':
                    # the preview is the middle square of the 1080p frame, scaled
                    m = calib.getCameraIntrinsics(dai.CameraBoardSocket.RGB, 1920, 1080)
                    scale = w / 1080.0
                    fx, cx, cy = m[0][0] * scale, (m[0][2] - 420) * scale, m[1][2] * scale
                    fy = m[1][1] * scale
                else:
                    m = calib.getCameraIntrinsics(dai.CameraBoardSocket.RGB, 1920, 1080)
                    fx, cx = m[0][0] * w / 1920.0, m[0][2] * w / 1920.0
                    fy, cy = m[1][1] * h / 1080.0, m[1][2] * h / 1080.0
                intrinsics = {'fx': fx, 'fy': fy, 'cx': cx, 'cy': cy, 'width': w, 'height': h, 'source': 'calibration'}
            except Exception as ex:
                hfov = NOMINAL_HFOV[settings['view']]
                f = w / 2 / math.tan(math.radians(hfov / 2))
                fy = f if settings['view'] == 'crop' else f * (h / w) * (1920 / 1080.0)
                intrinsics = {'fx': f, 'fy': fy, 'cx': w / 2, 'cy': h / 2, 'width': w, 'height': h,
                              'source': 'nominal ({})'.format(ex)}
        if record:
            try:                       # to turn a pixel and its distance back into a place
                m = device.readCalibration().getCameraIntrinsics(dai.CameraBoardSocket.RGB, DEPTH_WIDTH, DEPTH_HEIGHT)
                depth_header.update(fx=m[0][0], fy=m[1][1], cx=m[0][2], cy=m[1][2])
            except Exception as ex:
                conn.send(('log', 'No calibration for the depth pictures: {}'.format(ex)))
            video_queue = device.getOutputQueue('video', maxSize=60, blocking=False)
            depth_queue = device.getOutputQueue('depth', maxSize=4, blocking=False)
            next_depth = 0.0
        conn.send(('ready', intrinsics))
        slc_queue = device.getOutputQueue('slc', maxSize=2, blocking=False)
        nn_queue = device.getOutputQueue('nn', maxSize=2, blocking=False) if model is not None else None
        while True:
            got = False
            if os.getppid() != parent:
                return                         # the controller was killed
            while not said.empty():
                conn.send(('log', said.get()))
            if conn.poll():
                command = conn.recv()
                if command[0] == 'quit':
                    return
                if recorder and command[0] == 'start':
                    recorder.start(command[1], {'width': 1920, 'height': 1080}, depth_header, command[2])
                elif recorder and command[0] == 'stop':
                    recorder.stop()
            if record:
                # Their timestamps are on this computer's monotonic clock, as the cycle log's are.
                message = video_queue.tryGet()
                if message is not None:
                    got = True
                    recorder.video(message.getTimestamp().total_seconds() * 1000, message.getData().tobytes(),
                                   message.getSequenceNum())
                message = depth_queue.tryGet()
                if message is not None:
                    got = True
                    ms = message.getTimestamp().total_seconds() * 1000
                    if ms >= next_depth:                     # DEPTH_FPS of them; the rest unread
                        next_depth = max(next_depth + 1000.0 / DEPTH_FPS, ms - 500.0 / DEPTH_FPS)
                        recorder.depth(ms, message.getData().tobytes())
            message = slc_queue.tryGet()
            if message is not None:
                got = True
                rois = []
                for i, loc in enumerate(message.getSpatialLocations()):
                    c = loc.spatialCoordinates
                    rois.append((i // ROWS, c.x, c.y, c.z))
                conn.send(('depth', time.monotonic(), rois))
            if nn_queue is not None:
                message = nn_queue.tryGet()
                if message is not None:
                    got = True
                    raw = [(d.confidence, d.xmin, d.ymin, d.xmax, d.ymax, d.spatialCoordinates.x,
                            d.spatialCoordinates.y, d.spatialCoordinates.z) for d in message.detections]
                    conn.send(('cones', time.monotonic(), raw))
            if not got:
                time.sleep(0.005)


class OAKPerception(Perception):
    """The camera process's newest depth grid and cones, for the controller's tick.

    camera_height, tilt: the lens above the ground (m) and its pitch on the robot (degrees, + up).
    y_down: how this DepthAI reports y (v2: up, so False). view: 'crop' or 'full' (see above).
    stereo_yaw: a correction to the camera's own calibration, degrees (correct_stereo).
    usb2: run it at USB 2 speed (CrawlerConfig.camera_usb2 says why).
    cones: False runs the depth grid only. cone_height: m (RoboMagellan's are 18 inches)."""

    STALE_S = 0.5

    def __init__(self, camera_height=0.30, tilt=-8.0, step=0.10, max_slope=30.0, y_down=False, view='crop', cones=True,
                 model_dir=MODEL_DIR, cone_height=0.46, min_confidence=None, fps=20, ready_timeout=20.0,
                 record=False, stereo_yaw=0.0, usb2=False):
        self.camera_height = camera_height
        self.step, self.max_slope = step, max_slope      # perception.depth_sectors
        self.tilt = tilt
        self.y_down = y_down
        self.cone_height = cone_height
        self.frame_x = (420 / 1920, 1080 / 1920) if view == 'crop' else (0.0, 1.0)     # the detector's part of the picture
        settings = {'view': view, 'fps': fps, 'record': record, 'stereo_yaw': stereo_yaw, 'usb2': usb2}
        self.record = record
        self.model = None
        if cones:
            blob, json_path = model_paths(model_dir)
            if not (os.path.exists(blob) and os.path.exists(json_path)):
                raise FileNotFoundError('no ConeSlayer model in {} (python3 -m crawler.oak --fetch)'.format(model_dir))
            self.model = load_model_config(json_path)
            settings.update(model=self.model, blob=blob)
        self.min_confidence = min_confidence if min_confidence is not None else (
            self.model['confidence'] if self.model else 1.0)
        self.parent, child = mp.Pipe()
        self.process = mp.Process(target=_camera_process, args=(child, settings), name='oak', daemon=True)
        self.process.start()
        child.close()                    # (or the pipe never ends when the camera process does)
        self.intrinsics = None
        self.depth = None
        self.cones = None
        self.failed = None               # why the camera stopped, once it has
        give_up = time.monotonic() + ready_timeout
        try:
            while self.parent.poll(max(0.0, give_up - time.monotonic())):
                message = self.parent.recv()
                if message[0] == 'ready':
                    self.intrinsics = message[1]
                    return
                if message[0] == 'error':
                    self.failed = message[1]
                    break
                self._message(message)
            else:
                self.failed = 'it gave no answer in {:.0f} s'.format(ready_timeout)
        except (EOFError, OSError):
            self.failed = self.failed or 'its process stopped'
        self.close()
        raise RuntimeError('the OAK-D did not start: {}'.format(self.failed))

    @property
    def detect_fov(self):
        """The detector's horizontal field of view, degrees (None: no detector)."""
        i = self.intrinsics
        if not i:
            return None
        return math.degrees(2 * math.atan(i['width'] / 2 / i['fx']))

    def _drain(self):
        if self.failed:
            return
        try:
            while self.parent.poll():
                self._message(self.parent.recv())
        except (EOFError, OSError):
            self._stopped('its process stopped')

    def _stopped(self, why):
        # Its depth and cones go stale, so the world model sees nothing new: the robot drives on
        # without the camera, as it would with none.
        self.failed = why
        log('The OAK-D stopped: {}'.format(why), 'Camera')

    def _message(self, message):
        if message[0] == 'depth':
            self.depth = message[1:]
        elif message[0] == 'cones':
            self.cones = message[1:]
        elif message[0] == 'ready':
            self.intrinsics = message[1]
        elif message[0] == 'log':
            log(message[1], 'Camera')
        elif message[0] == 'error':
            self._stopped(message[1])

    def start_recording(self, base, run_id):
        self._send(('start', base, {'camera': 'oak', 'run': run_id}))

    def stop_recording(self):
        self._send(('stop',))

    def _send(self, command):
        if self.record and not self.failed:
            try:
                self.parent.send(command)
            except OSError:
                self._stopped('its process stopped')

    def read(self, t, pitch=0.0, roll=0.0):
        self._drain()
        now = time.monotonic()
        sectors, detections = [], []
        if self.depth is not None and now - self.depth[0] <= self.STALE_S:
            sectors = depth_sectors(self.depth[1], COLUMNS, camera_height=self.camera_height, tilt=self.tilt,
                                    pitch=pitch, roll=roll, step=self.step, max_slope=self.max_slope,
                                    y_down=self.y_down)
        if self.cones is not None and self.intrinsics and now - self.cones[0] <= self.STALE_S:
            i = self.intrinsics
            detections = cone_detections(self.cones[1], i['fx'], i['cx'], i['cy'], i['height'],
                                         cone_height=self.cone_height, tilt=self.tilt, pitch=pitch, roll=roll,
                                         y_down=self.y_down, min_confidence=self.min_confidence, fy=i['fy'],
                                         image_width=i['width'], frame_x=self.frame_x)
            self.cones = None          # each frame's cones once: the world model counts sightings
        return detections, sectors

    def close(self):
        failed = self.failed
        give_up = time.monotonic() + (2.0 if failed else 12.0)
        try:
            self.parent.send(('quit',))        # it finishes the files first
            while time.monotonic() < give_up:  # keep reading: with the pipe full it never gets to "quit"
                if self.parent.poll(0.1):
                    self._message(self.parent.recv())
        except (OSError, EOFError):
            pass                               # (it ends the pipe as it goes: not a failure)
        self.process.join(max(0.1, give_up - time.monotonic()))
        self.failed = failed or 'closed'
        self.process.terminate()
        self.parent.close()


def main(argv=None):
    import argparse
    from .config import CONFIG
    parser = argparse.ArgumentParser(prog='python3 -m crawler.oak', description=(
        'Bring up the OAK-D: print the cones it sees and the depth sectors. With the robot on '
        'open, flat ground and nothing ahead, every sector must be empty ("."): if they all show '
        'a range, the ground is being seen as an obstacle; try --y-down (or check --tilt and '
        '--height). Then stand a cone 1, 3 and 6 m ahead and check the ranges.'))
    parser.add_argument('--fetch', action='store_true', help='download ConeSlayer to ' + MODEL_DIR)
    parser.add_argument('--view', choices=('crop', 'full'), default='crop')
    parser.add_argument('--no-cones', action='store_true')
    parser.add_argument('--y-down', action='store_true')
    parser.add_argument('--tilt', type=float, default=CONFIG.camera_tilt)
    parser.add_argument('--height', type=float, default=CONFIG.camera_height)
    parser.add_argument('--stereo-yaw', type=float, default=CONFIG.camera_stereo_yaw)
    args = parser.parse_args(argv)
    if args.fetch:
        fetch_model()
        return
    oak = OAKPerception(camera_height=args.height, tilt=args.tilt, y_down=args.y_down, view=args.view,
                        cones=not args.no_cones, stereo_yaw=args.stereo_yaw, usb2=CONFIG.camera_usb2)
    print('intrinsics', oak.intrinsics, 'detector fov', oak.detect_fov)
    try:
        while True:
            time.sleep(0.2)
            detections, sectors = oak.read(time.monotonic())
            line = ''.join('.' if s.range is None else str(min(9, int(s.range))) for s in sectors)
            cones = ', '.join('{:+.0f} deg {:.2f} m ({:.2f})'.format(d.bearing, d.range, d.confidence)
                              for d in detections)
            print('[{}]  {}'.format(line, cones or '-'))
    except KeyboardInterrupt:
        pass
    finally:
        oak.close()


if __name__ == '__main__':
    main()
