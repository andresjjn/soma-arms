"""scripts/marker_pose.py: the pure geometry (no camera, no OpenCV)."""
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts'))
import marker_pose as mp  # noqa: E402


def test_the_corners_follow_arucos_order_and_size():
    pts = mp.marker_object_points(70.0)
    assert pts == [(-35.0, 35.0, 0.0), (35.0, 35.0, 0.0), (35.0, -35.0, 0.0), (-35.0, -35.0, 0.0)]
    assert math.dist(pts[0], pts[1]) == pytest.approx(70.0)
    with pytest.raises(ValueError):
        mp.marker_object_points(0.0)


def test_a_level_marker_puts_the_tip_straight_below():
    assert mp.tip_below((70.0, -85.0, 163.0), (0.0, 0.0, 1.0), 103.0) == pytest.approx((70.0, -85.0, 60.0))


def test_a_leaning_tool_moves_the_tip_the_other_way():
    lean = math.radians(5.0)                      # top of the tool leans forward 5 deg
    tip = mp.tip_below((70.0, 0.0, 163.0), (math.sin(lean), 0.0, math.cos(lean)), 103.0)
    assert tip[0] == pytest.approx(70.0 - 103.0 * math.sin(lean))   # about 9 mm back
    assert tip[2] == pytest.approx(163.0 - 103.0 * math.cos(lean))
    assert mp.tilt_components_deg((math.sin(lean), 0.0, math.cos(lean))) == pytest.approx((5.0, 0.0))


def test_a_marker_facing_down_is_refused():
    with pytest.raises(ValueError, match='down'):
        mp.tilt_components_deg((0.0, 0.0, -1.0))
