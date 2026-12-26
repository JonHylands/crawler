"""Perception: what the OAK-D Lite gives the controller each tick.

    detections    objects of interest (cones) at a bearing and range
    depth sectors the depth grid reduced to obstacle ranges per bearing (RangeReading, kind 'depth')

The pure parts, tested without a camera:

- `depth_sectors(rois, ...)`: the spatial-location ROIs (a grid across the image, as
  rpi4/write_obstacles.py sets them up) to one range per column, counting only steps
  and slopes too steep to drive (from the camera's height and tilt and the IMU's pitch and roll), and using a low
  value per column rather than the median.
- `cone_detections(raw, ...)`: the on-camera detector's boxes (ConeSlayer, a YOLOv7-tiny cone
  model) to Detections at a bearing and range, from the box's stereo position, or (far off,
  where the OAK-D Lite's stereo gives out) from its height in the image.

Camera points are x right, z forward, mm; y down unless y_down is False (DepthAI v2 reports y up;
v3, and its docs now, y down). The DepthAI pipeline that feeds these is oak.py, in its own
process.
"""

import math

from autonomy.world import Detection, RangeReading


class Perception:
    """No camera: nothing seen."""

    def read(self, t, pitch=0.0, roll=0.0):
        return [], []

    def close(self):
        pass


def level_point(x_mm, y_mm, z_mm, tilt=-8.0, pitch=0.0, roll=0.0, y_down=True):
    """A camera point (mm) to the level frame: (forward, right, up) in metres from the lens.
    tilt: the camera's pitch on the robot (+ up); pitch (+ nose up) and roll (+ right side down)
    from the IMU."""
    p = math.radians(tilt + pitch)
    r = math.radians(roll)
    xm, ym, zm = x_mm / 1000.0, (y_mm if y_down else -y_mm) / 1000.0, z_mm / 1000.0
    # camera frame (x right, y down, z forward) -> level: pitch about x, then roll about z
    up = -ym * math.cos(p) + zm * math.sin(p)
    forward = ym * math.sin(p) + zm * math.cos(p)
    right = xm
    # right side down by r: the camera's right axis dips, its up axis leans right
    up, right = up * math.cos(r) - right * math.sin(r), right * math.cos(r) + up * math.sin(r)
    return forward, right, up


def depth_sectors(rois, columns, hfov=72.0, camera_height=0.30, tilt=-8.0, pitch=0.0, roll=0.0,
                  step=0.10, max_slope=30.0, max_height=1.2, max_range=4.0, low_fraction=0.25, y_down=True):
    """rois: [(column, x_mm, y_mm, z_mm)] from the spatial location calculator (0 for invalid).
    Returns `columns` RangeReadings, left to right.

    Each column is followed outwards from the robot's feet, lowest look first, keeping the last point
    that was drivable ground. A point is an obstacle if it's more than `step` (m) above that and the
    way up to it is steeper than max_slope (degrees): a wall, a tree or a ledge, but not a hill.
    Points more than max_height above the ground are overhead. camera_height: lens above the
    ground, m. Each column's range is the low_fraction quantile of its obstacle points' distances
    (robust to a stray pixel, unlike the minimum; not fooled by far background, unlike the median)."""
    width = hfov / columns
    per_column = [[] for _ in range(columns)]
    for column, x, y, z in rois:
        if z <= 0 or not 0 <= column < columns:
            continue
        forward, right, up = level_point(x, y, z, tilt, pitch, roll, y_down)
        if forward > 0:
            per_column[column].append((math.hypot(forward, right), up))
    # The ground under the camera: straight down from it as the robot leans, not as gravity goes.
    foot_forward, foot_right, foot_up = level_point(0.0, camera_height * 1000, 0.0, 0.0, pitch, roll)
    steepest = math.tan(math.radians(max_slope))
    readings = []
    for i in range(columns):
        bearing = -hfov / 2 + width * (i + 0.5)
        b = math.radians(bearing)
        ground = (foot_forward * math.cos(b) + foot_right * math.sin(b), foot_up)
        values = []
        for away, up in sorted(per_column[i], key=lambda p: math.atan2(p[1], p[0])):
            rise, run = up - ground[1], away - ground[0]
            if rise > max_height:
                continue
            if rise <= max(0.0, run) * steepest:
                ground = (away, up)
            elif rise > step:
                values.append(away)
        values.sort()
        rng = None
        if values:
            rng = values[min(len(values) - 1, int(len(values) * low_fraction))]
            if rng > max_range:
                rng = None
        readings.append(RangeReading('depth{}'.format(i), bearing, rng, max_range, width, 'depth'))
    return readings


def cone_detections(raw, fx, cx, cy, image_height, cone_height=0.46, tilt=-8.0, pitch=0.0, roll=0.0,
                    y_down=True, min_confidence=0.54, max_range=10.0, stereo_max=6.0, fy=None, image_width=None,
                    frame_x=(0.0, 1.0)):
    """raw: [(confidence, xmin, ymin, xmax, ymax, x_mm, y_mm, z_mm)], the box normalised 0..1
    across the detector's input image, the position from the stereo depth inside the box (z 0
    if there was none). fx, fy, cx, cy: that image's intrinsics, pixels (fy defaults to fx;
    they differ when the preview squashes the frame); image_width defaults to image_height.

    Range: the stereo position when there is one, closer than stereo_max (the OAK-D Lite's
    7.5 cm baseline is good to a few metres); otherwise from the box's height and the cone's
    (RoboMagellan: 18 inches). frame_x: where that image starts across the camera's whole picture,
    and how much of it it covers: each Detection's box is in the whole picture. Bearing: from the box's centre column, which needs no depth."""
    fy = fy or fx
    image_width = image_width or image_height
    found = []
    for confidence, xmin, ymin, xmax, ymax, x, y, z in raw:
        if confidence < min_confidence:
            continue
        u = (xmin + xmax) / 2 * image_width
        bearing_cam = math.degrees(math.atan2(u - cx, fx))
        rng = None
        if z > 0:
            forward, right, _ = level_point(x, y, z, tilt, pitch, roll, y_down)
            if 0 < forward < stereo_max:
                rng = math.hypot(forward, right)
                bearing_cam = math.degrees(math.atan2(right, forward))
        if rng is None:
            pixels = (ymax - ymin) * image_height
            if pixels < 4 or ymin <= 0.005 or ymax >= 0.995:   # cut off by the frame edge: no size
                continue
            rng = cone_height * fy / pixels
        if not 0.2 < rng < max_range:
            continue
        found.append(Detection('cone', round(bearing_cam, 2), round(rng, 3), round(confidence, 3),
                               [frame_x[0] + frame_x[1] * xmin, ymin, frame_x[0] + frame_x[1] * xmax, ymax]))
    return found
