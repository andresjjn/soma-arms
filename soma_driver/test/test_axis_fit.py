"""scripts/axis_fit.py: one joint's axis from the marker's poses."""
import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts'))
import axis_fit as af  # noqa: E402


def _walk(u, p, c0, r0, angles_deg, noise_mm=0.0, noise_deg=0.0, seed=0):
    rng = np.random.default_rng(seed)
    u, p, c0 = np.array(u, float) / np.linalg.norm(u), np.array(p, float), np.array(c0, float)
    rots, cs = [], []
    for a in angles_deg:
        q = af.rotation_from_vector(u * math.radians(a))
        wobble = af.rotation_from_vector(rng.normal(0, math.radians(noise_deg), 3))
        rots.append(wobble @ q @ r0)
        cs.append(q @ (c0 - p) + p + rng.normal(0, noise_mm, 3))
    return rots, cs


R0 = af.rotation_from_vector([0.3, -0.2, 0.1])


def test_a_clean_walk_gives_back_its_axis_point_and_angles():
    u, p, c0 = (0.0, 1.0, 0.0), (20.0, -95.0, 320.0), (88.0, -80.0, 118.0)
    rots, cs = _walk(u, p, c0, R0, [0, -5.7, -11.5, -17.2, -22.9, 0])
    fit = af.fit_axis(rots, cs)
    assert np.allclose(fit['u'], [0, -1, 0], atol=1e-9) or np.allclose(fit['u'], [0, 1, 0], atol=1e-9)
    sign = fit['u'][1]
    assert [sign * t for t in fit['theta']] == pytest.approx(
        [0, math.radians(-5.7), math.radians(-11.5), math.radians(-17.2), math.radians(-22.9), 0], abs=1e-9)
    # the point on the axis nearest the card at rest
    assert fit['p'] == pytest.approx([20.0, -80.0, 320.0], abs=1e-6)
    assert fit['rms'] < 1e-6
    assert fit['lever'] == pytest.approx(math.hypot(68.0, 202.0))


def test_camera_noise_leaves_the_axis_within_the_budget():
    # what the watch log shows: 0.5 mm on the centers, 0.3 deg on the card's turn
    p, c0 = (60.0, -120.0, 300.0), (88.0, -80.0, 118.0)
    # Over eight noise draws the direction lands within 1 to 1.8 deg and the
    # line within 1 to 7.4 mm: a 23 deg walk knows its angle span to about
    # 3 %, and the radius (so the axis' distance) with it. Bounds below
    # hold for every draw with some room; a longer walk tightens them.
    true_u = np.array([1.0, 0.0, 0.05]) / np.linalg.norm([1.0, 0.0, 0.05])
    for seed in range(1, 9):
        rots, cs = _walk((1.0, 0.0, 0.05), p, c0, R0, [0, -5.7, -11.5, -17.2, -22.9, 0],
                         noise_mm=0.5, noise_deg=0.3, seed=seed)
        fit = af.fit_axis(rots, cs)
        assert math.degrees(math.acos(abs(float(np.dot(fit['u'], true_u))))) < 2.5
        ang, dist, _, _ = af.compare_axes(fit, {'u': true_u.tolist(), 'p': list(p)})
        assert dist < 9.0
        assert fit['rms'] < 2.0


def test_two_poses_that_do_not_turn_have_no_axis():
    rots, cs = _walk((0, 1, 0), (0, 0, 300), (88, -80, 118), R0, [0, 0.5])
    with pytest.raises(ValueError, match='less than 2 deg'):
        af.fit_axis(rots, cs)


def test_compare_gives_the_angle_and_the_offset_between_two_joints():
    yaw = {'u': [0.0, 1.0, 0.0], 'p': [0.0, -60.0, 327.0]}
    shoulder = {'u': [1.0, 0.0, 0.0], 'p': [0.0, -95.0, 300.0]}
    ang, dist, q1, q2 = af.compare_axes(yaw, shoulder)
    assert ang == pytest.approx(90.0)
    assert dist == pytest.approx(27.0)
    assert q1 == pytest.approx([0.0, -95.0, 327.0]) and q2 == pytest.approx([0.0, -95.0, 300.0])
    ang, dist, _, _ = af.compare_axes(shoulder, {'u': [1.0, 0.0, 0.0], 'p': [0.0, -95.0, 220.0]})
    assert ang == pytest.approx(0.0) and dist == pytest.approx(80.0)


def test_describe_names_the_nearest_deck_direction():
    assert af.describe([0.0, -1.0, 0.0]).startswith('along -y')
    assert 'along +x' in af.describe([0.99, 0.1, 0.0])


def test_nearly_parallel_axes_are_measured_near_the_arm_not_meters_away():
    upper = {'u': [1.0, 0.0, 0.0], 'p': [100.0, -83.0, 344.0]}
    tilted = {'u': [0.9999, 0.0, 0.014], 'p': [100.0, -74.0, 256.0]}    # 0.8 deg off
    ang, dist, q1, q2 = af.compare_axes(upper, tilted)
    assert ang == pytest.approx(0.8, abs=0.05)
    assert dist == pytest.approx(math.hypot(9.0, 88.0), abs=0.1)
    assert abs(q2[0] - 100.0) < 1.0
