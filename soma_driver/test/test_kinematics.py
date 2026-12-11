"""Tests for soma_driver.kinematics, safety invariants, and mock round-trip.

Rewritten 2026-12-10 with the model: the column camera measured the arm's
axes that day, and the shoulder, elbow and wrist pitch swing the arm
SIDEWAYS (perpendicular to J1), not forward as the planar 4R model held.
Every planar expectation of the old file (lane targets as (x, z), the yaw
scan, the clavicle angle) described a geometry the metal does not have.
The safety invariants are the same ones, plus two the old geometry never
needed: the shoulder's sideways load, and the box and the other arm.
"""
import itertools
import math
import random
import re
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from soma_driver.kinematics import (  # noqa: E402
    ELBOW_CURL_FLOOR_RAD,
    JOINTS,
    MAX_JOINT_TORQUE_KGCM,
    SIDES,
    check_trajectory_safety,
    estimate_base_torque_kgcm,
    fk,
    ik,
    joint_torques_kgcm,
    lane_y,
    limits,
    load_dimensions,
    pose_safety_fault,
    solve_pose,
    wrap,
)
from soma_driver.servo_map import SERVO_MAP  # noqa: E402
from soma_driver.trajectory import JointMotion  # noqa: E402


@pytest.fixture(scope='module')
def dims():
    return load_dimensions()


@pytest.mark.parametrize('side', SIDES)
def test_the_hanging_tip_is_where_the_plumb_and_ruler_found_it(dims, side):
    # 2026-12-09: plumb and ruler put the hanging tip 23 mm forward of the
    # disc axis and 40 mm over the plate; chain_fwd and chain_up are derived
    # from that, so this pins the derivation, not the bench.
    pts, tool = fk((0.0, 0.0, 0.0, 0.0), side, dims)
    tip = pts[-1]
    assert tip[0] == pytest.approx(0.023, abs=2e-4)
    assert tip[1] == pytest.approx(lane_y(side, dims), abs=1e-9)
    assert tip[2] == pytest.approx(0.040, abs=2e-4)
    # the chain hangs chain_pitch back: the tool leans backward, not sideways
    assert tool[0] == pytest.approx(-math.sin(dims['chain_pitch']), abs=1e-9)
    assert tool[1] == pytest.approx(0.0, abs=1e-12)


@pytest.mark.parametrize('side', SIDES)
def test_yaw_swings_forward_and_the_chain_joints_swing_inward(dims, side):
    home = fk((0.0, 0.0, 0.0, 0.0), side, dims)[0][-1]
    yaw = fk((-0.25, 0.0, 0.0, 0.0), side, dims)[0][-1]
    assert yaw[0] > home[0] + 0.05 and yaw[1] == pytest.approx(home[1])
    for k in (1, 2, 3):
        q = [0.0, 0.0, 0.0, 0.0]
        q[k] = -0.25
        moved = fk(tuple(q), side, dims)[0][-1]
        assert abs(moved[1]) < abs(home[1]) - 0.005, (side, JOINTS[k])
        assert abs(moved[0] - home[0]) < 0.1 * abs(moved[1] - home[1]), (side, JOINTS[k])


@pytest.mark.parametrize('side', SIDES)
def test_ik_recovers_every_configuration_in_the_limits(dims, side):
    lim = limits(side, margin=0.0)
    rng = random.Random(3)
    for _ in range(500):
        q = tuple(rng.uniform(*lim[j]) for j in JOINTS)
        pts, _ = fk(q, side, dims)
        sols = ik(pts[-1], q[1] + q[2] + q[3], side, dims)
        assert any(max(abs(wrap(a - b)) for a, b in zip(s, q)) < 1e-6 for s in sols), q
        for s in sols:
            assert math.dist(fk(s, side, dims)[0][-1], pts[-1]) < 1e-9


def test_solve_pose_returns_full_six_joint_dict_within_soft_limits(dims):
    pose = solve_pose((0.060, 0.081, 0.060), 'left', dims)
    assert pose is not None
    expected_keys = {
        'left_arm_yaw_joint',
        'left_arm_shoulder_joint',
        'left_arm_elbow_joint',
        'left_arm_wrist_pitch_joint',
        'left_arm_wrist_roll_joint',
        'left_arm_finger_l_joint',
    }
    assert set(pose) == expected_keys
    for name, value in pose.items():
        spec = SERVO_MAP[name]
        if any(name.endswith(f'_{j}_joint') for j in JOINTS):
            assert spec.lower + 0.1 <= value <= spec.upper - 0.1
        else:
            assert spec.lower <= value <= spec.upper


def test_solve_pose_rejects_non_finite_and_invalid_inputs(dims):
    with pytest.raises(ValueError, match='finite'):
        solve_pose((float('nan'), 0.081, 0.030), 'left', dims)
    with pytest.raises(ValueError, match='finite'):
        solve_pose((0.0, 0.081, float('inf')), 'left', dims)
    with pytest.raises(ValueError, match='finite'):
        ik((float('nan'), 0.081, 0.030), 0.0, 'left', dims)
    with pytest.raises(ValueError, match='unknown side'):
        solve_pose((0.0, 0.081, 0.030), 'center', dims)
    # An old planar caller passing (x, z) must fail loudly, never be read as (x, y).
    with pytest.raises(ValueError, match=r'\(x, y, z\)'):
        solve_pose((0.060, 0.060), 'left', dims)
    with pytest.raises(ValueError):
        ik((0.060, 0.060), 0.0, 'left', dims)


def test_pose_safety_catches_overloads_collisions_and_body_curl(dims):
    # 1. The arm swung sideways to the horizontal loads the SHOULDER past
    #    the MG996R margin: a load the planar model never computed.
    sideways = (0.0, math.pi / 2, 0.0, 0.0)
    assert joint_torques_kgcm(sideways, 'left', dims)[1] > MAX_JOINT_TORQUE_KGCM
    fault = pose_safety_fault(sideways, 'left', dims)
    assert fault is not None and 'shoulder torque' in fault

    # 2. Below-plate targets are refused even if the joints could get there.
    assert solve_pose((0.023, 0.081, -0.010), 'left', dims) is None
    assert solve_pose((0.023, 0.081, 0.002), 'left', dims) is None

    # 3. Elbow curl past measured body clearance (-1.30 rad) is refused.
    curled = (-0.87, 0.0, ELBOW_CURL_FLOOR_RAD - 0.15, 0.0)
    curl_fault = pose_safety_fault(curled, 'right', dims)
    assert curl_fault is not None and 'body clearance' in curl_fault

    # 4. A forearm folded back up into the central box is refused...
    box_fault = pose_safety_fault((-0.205, -0.339, 0.697, -0.358), 'left', dims)
    assert box_fault is not None and 'central box' in box_fault
    # ... and so is a tool reaching across to the other arm's side.
    across = pose_safety_fault((0.0, -0.3, -1.2, 0.0), 'left', dims)
    assert across is not None and 'center line' in across

    # 5. Non-finite and out-of-limit angles are refused.
    assert pose_safety_fault((float('nan'), 0.0, 0.0, 0.0), 'left', dims) is not None
    assert pose_safety_fault((-10.0, 0.0, 0.0, 0.0), 'left', dims) is not None


def _urdf_mass_torques_kgcm(q, side, dims):
    """Reference: the URDF's per-link masses at their link centers, on J1
    and on the shoulder.

    The xacro's <inertial> blocks carry no origin, so this places each mass
    where its visual box sits: clavicle, upper arm and forearm at their
    midpoints; wrist, gripper base and the two fingers along the tool.
    Every lever counted as positive, the same conservative choice as
    joint_torques_kgcm.
    """
    pts, _ = fk(q, side, dims)
    d, s, e, w, t = pts
    tool = math.dist(w, t)

    def at(a, b, frac):
        return [u + (v - u) * frac for u, v in zip(a, b)]

    wl, gh, fl = dims['wrist_len'], dims['gripper_base_h'], dims['finger_len']
    chain = [
        (0.18, at(s, e, 0.5)),
        (0.16, at(e, w, 0.5)),
        (0.09, at(w, t, (wl / 2) / tool)),
        (0.12, at(w, t, (wl + gh / 2) / tool)),
        (0.06, at(w, t, (wl + gh + fl / 2) / tool)),
    ]
    base = 100.0 * sum(m * abs(p[0] - d[0]) for m, p in [(0.10, at(d, s, 0.5))] + chain)
    theta = q[0] + dims['chain_pitch']
    shoulder = 100.0 * sum(m * abs(p[1] - s[1]) * math.cos(theta) for m, p in chain)
    return base, abs(shoulder)


def test_reference_masses_match_the_xacro():
    xacro = (Path(__file__).resolve().parents[2]
             / 'soma_description' / 'urdf' / 'soma_arm.xacro').read_text()
    found = [float(m) for m in re.findall(r'box_inertia m="([0-9.]+)"', xacro)]
    # turntable, upper arm, forearm, wrist, gripper base, finger l, finger r
    assert found == [0.10, 0.18, 0.16, 0.09, 0.12, 0.03, 0.03]


def test_torque_model_never_passes_a_pose_the_urdf_masses_reject(dims):
    # 2026-12-03: the uniform 0.7 kg model must stay the stricter one near
    # the limit until an arm is weighed: a model that passes what the URDF
    # estimate rejects has loosened a safety limit. Since 2026-12-10 the
    # same holds for the shoulder, which carries the arm's sideways lean.
    lim = limits('left')

    def grid(joint, n):
        lo, up = lim[joint]
        return [lo + (up - lo) * i / (n - 1) for i in range(n)]

    loosened = []
    for q in itertools.product(grid('yaw', 21), grid('shoulder', 11),
                               grid('elbow', 11), grid('wrist_pitch', 7)):
        ref_base, ref_shoulder = _urdf_mass_torques_kgcm(q, 'left', dims)
        model = joint_torques_kgcm(q, 'left', dims)
        if ref_base > MAX_JOINT_TORQUE_KGCM >= model[0]:
            loosened.append(('yaw', q, ref_base))
        if ref_shoulder > MAX_JOINT_TORQUE_KGCM >= model[1]:
            loosened.append(('shoulder', q, ref_shoulder))
    assert loosened == []

    # Stretched straight forward, the arm's heaviest pose for J1. The chain's
    # root sits 23 mm BEHIND the axis once J1 turns it level (chain_up), so
    # this reads lower than the planar model's 13.0.
    stretched = (-math.pi / 2 - dims['chain_pitch'], 0.0, 0.0, 0.0)
    assert _urdf_mass_torques_kgcm(stretched, 'left', dims)[0] == pytest.approx(7.4, abs=0.1)
    assert estimate_base_torque_kgcm(stretched, 'left', dims) == pytest.approx(9.1, abs=0.1)


def test_trajectory_safety_catches_mid_ramp_overload_between_safe_endpoints(dims):
    # Both (-1.5, 0.3, 0.3, 0.0) and home are safe, but going straight home
    # the chain straightens out before J1 has swung back under the horizontal:
    # J1 peaks at 9.84 kg.cm on the way.
    q_high = (-1.5, 0.3, 0.3, 0.0)
    q_home = (0.0, 0.0, 0.0, 0.0)
    assert pose_safety_fault(q_high, 'left', dims) is None
    assert max(joint_torques_kgcm(q_high, 'left', dims)) < 8.5
    assert pose_safety_fault(q_home, 'left', dims) is None
    mid_fault = check_trajectory_safety(q_high, q_home, 'left', dims)
    assert mid_fault is not None and 'tick' in mid_fault and 'yaw torque' in mid_fault

    # Safe transition from home to a lane target passes every 50 Hz tick.
    pose = solve_pose((0.060, 0.081, 0.060), 'left', dims)
    assert pose is not None
    q_safe = tuple(pose[f'left_arm_{j}_joint'] for j in JOINTS)
    assert check_trajectory_safety(q_home, q_safe, 'left', dims) is None


def test_solve_pose_leans_the_tool_only_when_asked(dims):
    # The right arm's wrist bends outward only 0.40 rad, so with the tool
    # held along the plane it cannot fold onto its own lane at (60, 60).
    target = (0.060, -0.081, 0.060)
    assert solve_pose(target, 'right', dims) is None
    pose = solve_pose(target, 'right', dims, tool_scan_deg=30.0)
    assert pose is not None
    q = tuple(pose[f'right_arm_{j}_joint'] for j in JOINTS)
    assert math.dist(fk(q, 'right', dims)[0][-1], target) < 1e-9
    lean = math.degrees(abs(q[1] + q[2] + q[3]))
    assert 0.5 <= lean <= 30.0 + 1e-6


def test_mock_round_trip_ik_then_fk_over_both_arms(dims):
    """Mock round trip solve_pose() then fk() on and off each lane."""
    dt = 1.0 / 50.0  # ArmController RATE_HZ
    points_mm = {
        'left': [(50, 81, 60), (80, 81, 60), (100, 81, 80), (80, 40, 60), (80, 120, 60)],
        'right': [(90, -81, 60), (100, -81, 60), (80, -100, 60), (80, -130, 60), (140, -81, 80)],
    }

    for side in SIDES:
        assert abs(lane_y(side, dims)) == pytest.approx(0.081, abs=1e-6)
        arm_joints = [f'{side}_arm_{j}_joint' for j in JOINTS]
        motion = {j: JointMotion(SERVO_MAP[j].clamp(0.0), SERVO_MAP[j].max_rate)
                  for j in arm_joints}

        for target_mm in points_mm[side]:
            target = tuple(v / 1000.0 for v in target_mm)
            pose = solve_pose(target, side, dims)
            assert pose is not None, (side, target_mm)
            for j in arm_joints:
                motion[j].set_target(SERVO_MAP[j].clamp(pose[j]))

            # Step the minimum-jerk planner tick-by-tick until settled.
            settled = {}
            for _ in range(250):
                for j in arm_joints:
                    val = motion[j].step(dt)
                    spec = SERVO_MAP[j]
                    assert spec.lower <= val <= spec.upper
                    settled[j] = val

            q_settled = tuple(settled[j] for j in arm_joints)
            assert pose_safety_fault(q_settled, side, dims) is None
            pts, _ = fk(q_settled, side, dims)
            assert math.dist(pts[-1], target) < 1e-6
            assert abs(q_settled[1] + q_settled[2] + q_settled[3]) < 1e-6
