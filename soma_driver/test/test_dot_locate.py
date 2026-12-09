"""scripts/dot_locate.py: the pure geometry (no camera, no OpenCV)."""
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts'))
import dot_locate as dl  # noqa: E402

LEVEL = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]]


def test_the_box_edge_is_the_near_side_of_the_card():
    z, near = dl.box_from_marker((110.0, 81.0, 55.0), LEVEL, 70.0, 17.5)
    assert z == 55.0
    assert near == pytest.approx(110.0 - 35.0 - 17.5)


def test_a_turned_marker_still_gives_its_nearest_corner():
    c, s = 2 ** -0.5, 2 ** -0.5                      # turned 45 deg about z
    rot = [[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]
    _, near = dl.box_from_marker((110.0, 81.0, 55.0), rot, 70.0, 0.0)
    assert near == pytest.approx(110.0 - 35.0 * 2 ** 0.5)


def test_each_target_takes_its_nearest_dot_once():
    dots = [(66.0, 80.0), (74.0, 83.0), (140.0, 81.0)]
    m = dl.match_dots(dots, [65.0, 75.0, 85.0], 81.0, 25.0)
    assert m[0] == (66.0, 80.0)
    assert m[1] == (74.0, 83.0)
    assert m[2] is None                               # 74 is taken; 140 is too far


def test_the_lanes_mirror():
    assert dl.lane_y_mm('left') == -dl.lane_y_mm('right') > 0
