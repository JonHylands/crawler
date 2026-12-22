"""GPS sentences, the depth grid's ground filter, and the geometry conventions."""

import math

import pytest

from autonomy.geometry import LocalFrame, Pose, bearing, heading_difference, wrap180, wrap360
from crawler.gps import NMEAParser
from crawler.perception import depth_sectors


def nmea(body):
    c = 0
    for ch in body:
        c ^= ord(ch)
    return '${}*{:02X}'.format(body, c)


def test_gga_with_rmc_speed_and_course():
    p = NMEAParser()
    assert p.feed(nmea('GPRMC,123519,A,4807.038,N,01131.000,E,1.944,084.4,230394,003.1,W'), 1.0) is None
    fix = p.feed(nmea('GPGGA,123520,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,'), 1.1)
    assert fix.lat == pytest.approx(48 + 7.038 / 60)
    assert fix.lon == pytest.approx(11 + 31.0 / 60)
    assert (fix.sats, fix.quality, fix.hdop) == (8, 1, 0.9)
    assert fix.speed == pytest.approx(1.0, abs=0.01)       # 1.944 knots
    assert fix.course == pytest.approx(84.4)


def test_southern_western_and_rtk_quality():
    fix = NMEAParser().feed(nmea('GNGGA,1,3351.000,S,15112.000,W,4,12,0.6,10,M,0,M,,'), 0.0)
    assert fix.lat < 0 and fix.lon < 0
    assert fix.quality == 2            # RTK and DGPS both count as "corrected"


def test_bad_checksum_and_no_fix():
    p = NMEAParser()
    good = nmea('GPGGA,123520,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,')
    assert p.feed(good[:-2] + '00', 0.0) is None
    nofix = p.feed(nmea('GPGGA,123520,,,,,0,00,99.9,,M,,M,,'), 0.0)
    assert nofix.quality == 0


def test_geometry_conventions():
    assert bearing(0, 0, 0, 1) == pytest.approx(0)          # north
    assert bearing(0, 0, 1, 0) == pytest.approx(90)         # east
    assert wrap360(-10) == 350 and wrap180(190) == -170
    assert heading_difference(10, 350) == pytest.approx(20)
    pose = Pose(0, 0, 90)
    assert pose.relative_bearing_to(0, -1) == pytest.approx(90)    # south is to the right, facing east
    x, y = pose.project(0, 2)
    assert (x, y) == (pytest.approx(2), pytest.approx(0))


def test_local_frame_round_trip():
    frame = LocalFrame(43.0, -79.0)
    x, y = frame.to_local(43.0001, -78.9999)
    assert y == pytest.approx(11.1, abs=0.1) and x == pytest.approx(8.1, abs=0.2)
    lat, lon = frame.to_latlon(x, y)
    assert lat == pytest.approx(43.0001, abs=1e-9) and lon == pytest.approx(-78.9999, abs=1e-9)


def _ground_point(column, forward, height, camera_height=0.30, tilt=-8.0):
    """The camera-frame (mm) point of something `forward` m ahead, `height` m up."""
    p = math.radians(tilt)
    up = height - camera_height
    # invert: up = -y cos p + z sin p ; forward = y sin p + z cos p
    z = up * math.sin(p) + forward * math.cos(p)
    y = -up * math.cos(p) + forward * math.sin(p)
    return (column, 0.0, y * 1000, z * 1000)


def test_depth_sectors_ignore_the_ground_and_see_a_box():
    rois = []
    for column in range(5):
        for d in (0.8, 1.2, 1.6, 2.0):
            rois.append(_ground_point(column, d, 0.0))          # the ground: not an obstacle
    for h in (0.15, 0.3, 0.45):
        rois.append(_ground_point(2, 1.1, h))                   # a box in the middle column
    sectors = depth_sectors(rois, 5)
    assert [s.range is None for s in sectors] == [True, True, False, True, True]
    assert sectors[2].range == pytest.approx(1.1, abs=0.02)
    assert sectors[0].bearing < 0 < sectors[4].bearing


def test_depth_sectors_pitch_compensation():
    """Nose down 35 degrees (going downhill): the ground ahead rises in the camera's view. With
    the IMU's pitch it's still the ground; without, it would look too steep to drive."""
    rois = [_ground_point(0, d, 0.0, tilt=-8.0 - 35.0) for d in (0.8, 1.5)]
    assert depth_sectors(rois, 1, pitch=-35.0)[0].range is None
    assert depth_sectors(rois, 1, pitch=0.0)[0].range is not None


# -- cones from the detector's boxes -----------------------------------------------------

from crawler.perception import cone_detections, level_point

FX = 416 / 2 / math.tan(math.radians(20))       # a 40-degree-wide 416 x 416 preview


def _box(bearing, rng, cone_height=0.46, camera_height=0.30, confidence=0.8, stereo=True, y_down=True):
    """The detector's box (and stereo position) for a cone `rng` m away at `bearing`, level camera."""
    u = 208 + FX * math.tan(math.radians(bearing))
    top = 208 - FX * (cone_height - camera_height) / rng
    bottom = 208 + FX * camera_height / rng
    w = FX * 0.18 / rng
    x = rng * math.sin(math.radians(bearing)) * 1000
    z = rng * math.cos(math.radians(bearing)) * 1000
    y = (camera_height - cone_height / 2) * 1000 * (1 if y_down else -1)
    return (confidence, (u - w) / 416, top / 416, (u + w) / 416, bottom / 416, x, y, z if stereo else 0.0)


def test_cone_from_stereo():
    [d] = cone_detections([_box(10.0, 2.0)], FX, 208, 208, 416, tilt=0.0)
    assert d.kind == 'cone' and d.bearing == pytest.approx(10.0, abs=0.1)
    assert d.range == pytest.approx(2.0, abs=0.01) and d.confidence == 0.8


def test_far_cone_ranged_from_its_height():
    """No stereo (or beyond its useful range): the box's height and the cone's give the range."""
    [d] = cone_detections([_box(-15.0, 8.0, stereo=False)], FX, 208, 208, 416, tilt=0.0)
    assert d.bearing == pytest.approx(-15.0, abs=0.2)
    assert d.range == pytest.approx(8.0 / math.cos(math.radians(15)), rel=0.1)
    [d] = cone_detections([_box(5.0, 7.0)], FX, 208, 208, 416, tilt=0.0, stereo_max=6.0)
    assert d.range == pytest.approx(7.0 / math.cos(math.radians(5)), rel=0.1)


def test_weak_and_cut_off_boxes_are_dropped():
    weak = _box(0.0, 3.0, confidence=0.3)
    cut = (0.9, 0.4, 0.0, 0.5, 0.6, 0.0, 0.0, 0.0)      # top at the frame edge, no depth: no size
    assert cone_detections([weak, cut], FX, 208, 208, 416, tilt=0.0) == []


def test_y_up_reporting():
    """DepthAI v2 reports y up: the same cone, flipped, comes out the same."""
    a = cone_detections([_box(10.0, 2.0)], FX, 208, 208, 416, tilt=-8.0)
    b = cone_detections([_box(10.0, 2.0, y_down=False)], FX, 208, 208, 416, tilt=-8.0, y_down=False)
    assert a == b
    assert level_point(0, 100, 1000, 0, y_down=True)[2] == pytest.approx(-0.1)
    assert level_point(0, 100, 1000, 0, y_down=False)[2] == pytest.approx(0.1)
