"""scripts/deck_calibrate.py: grid indexing, the robot-frame registration
and the leave-one-out error, on synthetic dots (no camera, no OpenCV)."""
import math
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'scripts'))
sys.path.insert(0, str(REPO / 'soma_driver'))

import deck_calibrate as dc  # noqa: E402
from soma_driver.homography import fit_homography  # noqa: E402

# The sheet of 2026-12-09: 6 columns, 4 rows, 40 mm, row 0 without its ends.
GRID = [(c, r) for r in range(4) for c in range(6) if not (r == 0 and c in (0, 5))]


def picture(indices, deg=5.0, px=11.0, origin=(300.0, 900.0), keystone=0.0):
    """Image dots of a grid: rows go UP the picture, columns to the right,
    turned deg on screen, with an optional mild perspective."""
    a = math.radians(deg)
    out = []
    for c, r in indices:
        x, y = c * px * (1.0 + keystone * r), -r * px
        out.append((origin[0] + x * math.cos(a) - y * math.sin(a),
                    origin[1] + x * math.sin(a) + y * math.cos(a)))
    return out


def test_the_grid_is_indexed_from_its_dots_turned_and_unordered():
    dots = picture(GRID, deg=-8.0)
    shuffled = dots[7:] + dots[:7]
    expected = GRID[7:] + GRID[:7]
    idx = dc.index_grid(shuffled)
    shift_c = min(c for c, _ in idx) - min(c for c, _ in expected)
    assert [(c - shift_c, r) for c, r in idx] == expected


def test_a_stray_mark_off_the_grid_is_refused():
    dots = picture(GRID) + [(300.0 + 5.5, 900.0 - 16.0)]
    with pytest.raises(ValueError):
        dc.index_grid(dots)


def test_equal_forward_distances_put_the_grid_square_and_centered():
    idx = dc.index_grid(picture(GRID))
    by = dict(zip(idx, dc.deck_points(idx, 40.0, 70.0, 70.0)))
    assert by[(1, 0)] == pytest.approx((70.0, 60.0))    # row 0's left end, robot's left
    assert by[(4, 0)] == pytest.approx((70.0, -60.0))
    assert by[(0, 3)] == pytest.approx((190.0, 100.0))  # far left corner
    assert by[(5, 3)] == pytest.approx((190.0, -100.0))


def test_a_turned_sheet_keeps_row_0_centered_and_turns_the_rest():
    idx = dc.index_grid(picture(GRID))
    by = dict(zip(idx, dc.deck_points(idx, 40.0, 68.0, 72.0)))
    assert by[(4, 0)][0] - by[(1, 0)][0] == pytest.approx(4.0)
    mid = [(by[(2, r)][1] + by[(3, r)][1]) / 2 for r in (0, 3)]
    assert mid == pytest.approx([0.0, 120.0 * 4.0 / 120.0], abs=1e-9)  # row 0 on it, row 3 turned off it
    assert math.dist(by[(0, 3)], by[(5, 3)]) == pytest.approx(200.0)


def test_an_implausible_turn_is_refused():
    idx = dc.index_grid(picture(GRID))
    with pytest.raises(ValueError, match='turned'):
        dc.deck_points(idx, 40.0, 70.0, 110.0)


def test_leave_one_out_is_small_for_a_true_homography_and_catches_a_bad_dot():
    idx = dc.index_grid(picture(GRID, keystone=0.02))
    deck = dc.deck_points(idx, 40.0, 70.0, 70.0)
    dots = picture(GRID, keystone=0.02)

    def fit(img, dk):
        return fit_homography(img, dk, image_size=(1080, 1920))
    loo = dc.leave_one_out(dots, deck, fit)
    assert max(loo) < 3.0
    bad = list(dots)
    bad[10] = (bad[10][0] + 0.5, bad[10][1])                      # ~2 mm off at 11 px/40 mm
    loo_bad = dc.leave_one_out(bad, deck, fit)
    assert max(loo_bad) == loo_bad[10]


def test_the_upright_ray_matches_the_turned_intrinsics():
    fx, fy, cx, cy, w = 1500.0, 1490.0, 1001.0, 519.0, 1920
    u_up, v_up = 400.0, 1300.0                      # a pixel of the upright frame
    u, v = dc.upright_to_raw(u_up, v_up, w)
    assert (v, w - 1 - u) == (u_up, v_up)            # cv2.ROTATE_90_COUNTERCLOCKWISE
    xn, yn = dc.raw_norm_to_upright((u - cx) / fx, (v - cy) / fy)
    # the upright frame's own intrinsics: fx and fy swap, the center turns
    assert xn == pytest.approx((u_up - cy) / fy)
    assert yn == pytest.approx((v_up - (w - 1 - cx)) / fx)


DOWN = [[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]]   # looking straight down


def test_a_ray_straight_down_lands_under_the_camera():
    t = [-(DOWN[i][0] * 80 + DOWN[i][1] * 10 + DOWN[i][2] * 915) for i in range(3)]
    assert dc.ray_to_plane(DOWN, t, 0.0, 0.0, 50.0) == pytest.approx((80.0, 10.0))
    # 0.1 of a radian off the axis at 865 mm of drop: 86.5 mm on the plane
    x, y = dc.ray_to_plane(DOWN, t, 0.0, 0.1, 50.0)
    assert (x, y) == pytest.approx((80.0 - 86.5, 10.0))
    # the same pixel on a lower plane lands farther: why z must be known
    assert dc.ray_to_plane(DOWN, t, 0.0, 0.1, -7.4)[0] < x


def test_a_plane_above_the_camera_is_refused():
    t = [-(DOWN[i][2] * 915) for i in range(3)]
    with pytest.raises(ValueError, match='behind'):
        dc.ray_to_plane(DOWN, t, 0.0, 0.0, 2000.0)


def test_1080p_intrinsics_halve_the_4k_crop_not_the_full_width():
    # the factory numbers of the bench OAK-D Lite, 2026-12-09
    fx, fy, cx, cy = dc.intrinsics_1080p(3001.6, 3000.4, 2185.9, 1517.8, 4208, 3120)
    assert (fx, fy) == pytest.approx((1500.8, 1500.2))
    assert (cx, cy) == pytest.approx((1000.95, 518.9))
    assert fx > 3001.6 * 1920 / 4208 * 1.09                    # not depthai's width scaling
    with pytest.raises(ValueError):
        dc.intrinsics_1080p(1500.0, 1500.0, 960.0, 540.0, 1920, 1080)


def _saved(indices, dots):
    return [{'grid': list(i), 'px': list(p), 'deck_mm': [0.0, 0.0]} for i, p in zip(indices, dots)]


def test_drift_is_zero_for_the_same_dots_and_reads_a_shift():
    dots = picture(GRID)
    idx = dc.index_grid(dots)
    assert max(m for m, _, _ in dc.drift(_saved(idx, dots), idx, dots)) == pytest.approx(0.0)
    moved = [(u + 3.0, v - 4.0) for u, v in dots]
    assert [m for m, _, _ in dc.drift(_saved(idx, dots), dc.index_grid(moved), moved)] == \
        pytest.approx([5.0] * len(dots))


def test_drift_survives_a_missed_corner_dot():
    dots = picture(GRID)
    idx = dc.index_grid(dots)
    keep = [i for i, g in enumerate(GRID) if g not in ((0, 1), (0, 2), (0, 3))]  # column 0 lost
    now = [dots[i] for i in keep]
    out = dc.drift(_saved(idx, dots), dc.index_grid(now), now)
    assert len(out) == len(keep)
    assert max(m for m, _, _ in out) == pytest.approx(0.0)


def test_the_cube_marker_sits_centered_on_the_cube_reaching_outboard():
    def flat(corners):                     # pytest.approx refuses nested tuples on newer pytest
        return [v for corner in sorted(corners) for v in corner]
    left = dc.cube_marker_corners((115.0, 20.0), 'left', 100.0, 70.0)
    assert flat(left) == pytest.approx(flat([(130.0, 35.0), (130.0, 105.0), (200.0, 105.0), (200.0, 35.0)]))
    right = dc.cube_marker_corners((115.0, -20.0), 'right', 100.0, 70.0)
    assert flat(right) == pytest.approx(flat([(130.0, -105.0), (130.0, -35.0), (200.0, -35.0), (200.0, -105.0)]))
    with pytest.raises(ValueError):
        dc.cube_marker_corners((0.0, 0.0), 'middle', 100.0, 70.0)
    with pytest.raises(ValueError):
        dc.cube_marker_corners((0.0, 0.0), 'left', 100.0, 120.0)


def test_corners_are_matched_by_place_and_a_far_one_is_refused():
    pred = [(0.0, 0.0), (100.0, 0.0), (100.0, 100.0), (0.0, 100.0)]
    det = [(101.0, 99.0), (1.0, -1.0), (-1.0, 101.0), (99.0, 1.0)]       # rotated order
    assert dc.match_corners(pred, det, 10.0) == [det[1], det[3], det[0], det[2]]
    with pytest.raises(ValueError, match='right dot'):
        dc.match_corners(pred, [(p[0] + 50.0, p[1]) for p in det], 10.0)


def test_a_turned_square_reads_its_turn_and_turns_back_about_the_corner():
    sq = dc.cube_marker_corners((115.0, -20.0), 'right', 105.0, 70.0)
    turned = dc.rotate_about(sq, (115.0, -20.0), math.radians(-3.1))
    assert math.degrees(dc.turn_between(sq, turned)) == pytest.approx(-3.1)
    back = dc.rotate_about(turned, (115.0, -20.0), math.radians(3.1))
    assert [p for q in back for p in q] == pytest.approx([p for q in sq for p in q])
    assert dc.rotate_about([(115.0, -20.0)], (115.0, -20.0), 1.0)[0] == pytest.approx((115.0, -20.0))
