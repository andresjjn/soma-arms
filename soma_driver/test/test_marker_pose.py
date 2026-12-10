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


def test_an_offset_card_puts_the_tip_back_toward_the_robot():
    tip = mp.tip_below((120.0, 85.0, 170.0), (0.0, 0.0, 1.0), 103.0, back_mm=55.0, left_mm=-4.0)
    assert tip == pytest.approx((65.0, 81.0, 67.0))


def test_the_offset_leans_with_the_tool():
    lean = math.radians(10.0)                     # top of the tool leans forward
    n = (math.sin(lean), 0.0, math.cos(lean))
    tip = mp.tip_below((0.0, 0.0, 0.0), n, 100.0, back_mm=50.0)
    # the vertical-tool vector (-50, 0, -100), turned 10 deg about +y
    assert tip[0] == pytest.approx(-50.0 * math.cos(lean) - 100.0 * math.sin(lean))
    assert tip[1] == pytest.approx(0.0)
    assert tip[2] == pytest.approx(50.0 * math.sin(lean) - 100.0 * math.cos(lean))
    assert math.dist(tip, (0.0, 0.0, 0.0)) == pytest.approx(math.hypot(50.0, 100.0))


def _rot_y(deg):
    a = math.radians(deg)
    return [[math.cos(a), 0.0, math.sin(a)], [0.0, 1.0, 0.0], [-math.sin(a), 0.0, math.cos(a)]]


def test_the_rest_reference_round_trips():
    r, c, tip = _rot_y(-14.0), (73.3, -92.0, 117.0), (23.0, -92.0, 10.0)
    d = mp.offset_in_marker(r, c, tip)
    assert mp.tip_from_offset(r, c, d) == pytest.approx(tip)


def test_a_card_mounted_crooked_does_not_bias_the_tip():
    # the card leans 14 deg on its mount: a pure translation of the arm
    # moves the tip exactly as much as the marker, whatever the lean
    r = _rot_y(-14.0)
    d = mp.offset_in_marker(r, (73.0, -92.0, 117.0), (23.0, -92.0, 10.0))
    tip = mp.tip_from_offset(r, (73.0 + 40.0, -92.0, 117.0 + 50.0), d)
    assert tip == pytest.approx((63.0, -92.0, 60.0))


def test_a_turned_tool_turns_the_offset():
    d = mp.offset_in_marker(_rot_y(0.0), (0.0, 0.0, 0.0), (-50.0, 0.0, -100.0))
    tip = mp.tip_from_offset(_rot_y(10.0), (0.0, 0.0, 0.0), d)
    assert tip == pytest.approx(mp.tip_below((0.0, 0.0, 0.0),
                                             (math.sin(math.radians(10.0)), 0.0, math.cos(math.radians(10.0))),
                                             100.0, back_mm=50.0))


def test_watch_logs_a_pose_only_once_it_holds_still_at_a_new_place():
    from marker_pose import steady_new_pose
    rest = (100.0, -90.0, 150.0)
    assert not steady_new_pose(None, rest, None)                       # one reading is not still
    assert steady_new_pose((100.5, -90.0, 150.0), rest, None)          # held: the first pose
    assert not steady_new_pose((100.5, -90.0, 150.0), rest, rest)      # the same place again
    swung = (104.0, -40.0, 160.0)
    assert not steady_new_pose((108.0, -48.0, 158.0), swung, rest)     # still oscillating
    assert steady_new_pose((104.5, -40.5, 160.0), swung, rest)         # settled somewhere new


def test_watch_logs_the_return_to_rest_after_the_arm_was_away():
    from marker_pose import steady_new_pose
    rest = (100.0, -90.0, 150.0)
    assert not steady_new_pose((100.4, -90.0, 150.0), rest, rest, moved=False)
    assert steady_new_pose((100.4, -90.0, 150.0), rest, rest, moved=True)
