import math

import numpy as np
import pytest

from striker_vision.ball_detector import detect_hsv
from striker_vision.camera_model import Camera


@pytest.mark.parametrize('x, y', [(0.8, 0.0), (1.5, 0.4), (3.0, -1.2), (2.2, 0.9)])
def test_project_then_back_project_round_trips(x, y):
    cam = Camera()
    radius = 0.11
    u, v, _ = cam.project(x, y, radius)
    gx, gy = cam.pixel_to_ground(u, v, plane_z=radius)
    assert gx == pytest.approx(x, abs=1e-6)
    assert gy == pytest.approx(y, abs=1e-6)


def test_ball_straight_ahead_is_on_the_centre_column():
    u, _, _ = Camera().project(2.0, 0.0, 0.11)
    assert u == pytest.approx(160.0)


def test_ball_to_the_left_appears_left_in_the_image():
    u, _, _ = Camera().project(2.0, 0.5, 0.11)
    assert u < 160.0


def test_ray_above_the_horizon_has_no_ground_point():
    cam = Camera(tilt_deg=0.0)
    assert cam.pixel_to_ground(160, 10) is None


def test_point_behind_camera_is_not_projected():
    assert Camera().project(-1.0, 0.0, 0.0) is None


def test_hsv_detector_finds_an_orange_disc():
    img = np.zeros((240, 320, 3), np.uint8)
    img[:] = (40, 120, 40)  # green field
    import cv2
    cv2.circle(img, (200, 150), 12, (0, 130, 255), -1)  # orange in BGR
    found = detect_hsv(img, [5, 120, 120], [22, 255, 255])
    assert found is not None
    u, v, r = found
    assert math.hypot(u - 200, v - 150) < 1.5
    assert r == pytest.approx(12, abs=1.5)


def test_hsv_detector_ignores_an_empty_field():
    img = np.zeros((240, 320, 3), np.uint8)
    img[:] = (40, 120, 40)
    assert detect_hsv(img, [5, 120, 120], [22, 255, 255]) is None
