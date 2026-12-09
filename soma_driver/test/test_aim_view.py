"""scripts/aim_view.py: the tilt it shows while the camera is aimed.

Pure tests: the camera and OpenCV are imported inside the functions that
need them, so this runs anywhere.
"""
import math
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'scripts'))

import aim_view as av  # noqa: E402
from arm_side_view import IMU_TO_CAM, imu_to_camera  # noqa: E402


def test_the_level_reading_of_2026_10_27_is_level_and_a_little_up():
    # Accelerometer of this unit, upright and level (arm_side_view.py).
    pitch, roll = av.tilt_deg(imu_to_camera((-0.08, 9.69, -0.46), IMU_TO_CAM))
    assert pitch == pytest.approx(-2.7, abs=0.1)
    assert abs(roll) < 1.0


def test_looking_down_is_positive_pitch_and_straight_down_is_ninety():
    tilt = math.radians(40)
    up = (0.0, -math.cos(tilt), -math.sin(tilt))      # nose 40 deg down
    assert av.tilt_deg(up)[0] == pytest.approx(40.0)
    assert av.tilt_deg((0.0, 0.0, -9.8)) == (pytest.approx(90.0), 0.0)


def test_roll_follows_the_picture_after_rotation():
    up_right = (1.0, 0.0, 0.0)                        # raw frame: up points right
    assert av.tilt_deg(up_right, 'none')[1] == pytest.approx(90.0)
    assert av.tilt_deg(up_right, 'ccw')[1] == pytest.approx(0.0)   # the old mast mount
    assert abs(av.tilt_deg(up_right, 'cw')[1]) == pytest.approx(180.0)   # upside down
    assert abs(av.tilt_deg((0.0, -1.0, 0.0), '180')[1]) == pytest.approx(180.0)


def test_unknown_rotation_and_no_gravity_are_refused():
    with pytest.raises(ValueError):
        av.turn_vector(1.0, 0.0, 'sideways')
    with pytest.raises(ValueError):
        av.tilt_deg((0.0, 0.0, 0.0))
