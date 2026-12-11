"""Kinematics (FK, IK, safety) of SOMA's hanging arms, as the camera measured them.

PURE module (no ROS): runs under pytest on any machine, no hardware needed.

The structure, from the camera's axis fits of 2026-12-10 (docs/log.md):

  - J1 ("yaw", the slew disc) turns about a LATERAL axis (robot y) through
    the disc center, mount_h over the plate. Negative swings the whole arm
    forward, positive back.
  - Shoulder, elbow and wrist pitch are parallel to each other (within
    0.8 deg) and PERPENDICULAR to J1 (87.4 and 87.6 deg on the two arms).
    At J1 = 0 their axes point forward, so they swing the arm SIDEWAYS:
    negative inward, toward the robot's center line (the hug).
  - So each arm is the classic articulated arm turned on its side: a
    planar 3R chain (shoulder, elbow, wrist pitch) in a plane that always
    contains the lateral direction, and J1 tilts that plane forward and
    back. Until 2026-12-10 this module held all four axes parallel (a
    planar 4R chain in a vertical plane): that is what sent the left arm
    out and up on 2026-12-09 (safety.md).
  - The chain's plane hangs chain_pitch BACK from J1's frame at a zero
    command (the three axes run 5.6 to 7.5 deg below the horizontal going
    forward), and its root (where the shoulder axis meets the plane) sits
    chain_fwd forward of and chain_up over the J1 axis, in J1's own frame.
    With every chain joint at zero the chain hangs straight down its plane
    at the lane, y = +-tip_lane_y.

Checked against all 34 camera poses of the joint walks of 2026-12-10
(card on the gripper, caliper lengths, nothing tuned but the card's own
mount): 3.3 mm rms on the right arm, 5.2 mm on the left, worst 8.5 mm. The
misses are gear play, not geometry: the left arm came back to the same zero
7 mm apart within one minute.

Frame: the robot frame, meters. x forward (away from the column), y left,
z up from the plate top. A target is (x, y, z) of the closed fingertip,
which sits on the wrist roll axis.

phi_tool: the tool's angle inside the chain's plane, from the plane's own
"down", positive outboard. 0 points the tool along the hanging direction,
which is as vertical as this arm can hold it: the tool is truly vertical
only while J1 sits at -chain_pitch. The roll never moves the tip.

Angles are in the hug convention of SERVO_MAP (negative = forward for J1,
inward for the other three), the command frame: the v0.2 sign check
passed all of them on the metal on 2026-10-12, and the camera agrees.
"""
import math
from pathlib import Path

import yaml

from .servo_map import SERVO_MAP
from .trajectory import JointMotion

# Printed by every tool that plans with this model, so a run on stale code
# shows (2026-12-10: a failed pull left the planar model planning a real
# touch test, and nothing on screen said so).
MODEL = '2026-12-10, J1 tilts a planar 3R chain (axes from the column camera)'

JOINTS = ('yaw', 'shoulder', 'elbow', 'wrist_pitch')
SIDES = ('left', 'right')

# Safety invariants grounded in bench measurements:
# - ARM_MASS_KG: 0.7 kg estimate (docs/plan.md), spread uniformly along the
#   links from the shoulder out. NOT calibrated: nobody has weighed an arm,
#   and the URDF's per-link masses (0.71 kg from the disc out) are estimates
#   too. Near the limit this model stays the stricter of the two
#   (test_kinematics locks that). It stays until an arm is weighed.
# - MAX_JOINT_TORQUE_KGCM: 9.5 kg.cm of gravity torque on ANY of the four
#   big joints, margin under the MG996R's ~10 kg.cm. J1 carries the arm's
#   forward lean, the shoulder its sideways lean (a load nobody checked
#   while the shoulder was thought to swing the arm forward).
# - MIN_CLEARANCE_Z_M: 5 mm above the base plate surface.
# - ELBOW_CURL_FLOOR_RAD: -1.30 rad (ELBOW_REACH_CLEAN, 2026-10-26): the
#   elbow curling inward meets the box.
# - Box keep-out: the forearm and the tool stay out of the central box
#   grown by the link's half sizes (the upper arm's own way into the box
#   is stopped by its captured shoulder limit); each arm stays on its own
#   side of the center line, CENTER_CLEAR_M at most past it, where the
#   other arm's links hang 65 mm further on.
ARM_MASS_KG = 0.7
MAX_JOINT_TORQUE_KGCM = 9.5
MAX_BASE_TORQUE_KGCM = MAX_JOINT_TORQUE_KGCM
MIN_CLEARANCE_Z_M = 0.005
ELBOW_CURL_FLOOR_RAD = -1.30
LINK_HALF_Y_M = 0.016          # half the link plate width seen from the front (plate_w 31.9)
LINK_HALF_X_M = 0.026          # half the arm sandwich along the axes (plate_t 52.8)
CENTER_CLEAR_M = 0.020
SAMPLE_M = 0.010               # spacing of the points checked along each link


def default_dimensions_path() -> Path:
    """Locate soma_description/config/dimensions.yaml from repo or install."""
    repo_path = (Path(__file__).resolve().parents[2]
                 / 'soma_description' / 'config' / 'dimensions.yaml')
    if repo_path.exists():
        return repo_path
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('soma_description')) / 'config' / 'dimensions.yaml'


def load_dimensions(path: Path | None = None) -> dict[str, float]:
    """Every arm and bench dimension as {name: meters (or radians)}."""
    target = default_dimensions_path() if path is None else Path(path)
    doc = yaml.safe_load(target.read_text())
    dims = {}
    for section in ('arm', 'bench'):
        for name, entry in doc[section]['dimensions'].items():
            dims[name] = float(entry['value'])
    # The tool is the one direct reading, closed (2026-10-27): the parts add
    # to 149.1 mm, the caliper across the whole tool reads 150.0.
    dims['tool_len'] = dims['tool_closed_len']
    return dims


def link_lengths(dims: dict[str, float]) -> tuple[float, float, float]:
    """The planar chain: upper arm, forearm, tool (wrist pitch axis to tip)."""
    return (dims['upper_len'], dims['fore_len'], dims['tool_len'])


def side_sign(side: str) -> float:
    """+1 for the left arm (outboard is +y), -1 for the right."""
    if side not in SIDES:
        raise ValueError(f'unknown side {side!r}: expected one of {SIDES}')
    return 1.0 if side == 'left' else -1.0


def lane_y(side: str, dims: dict[str, float]) -> float:
    """Lateral position of the hanging chain (and the hanging tip), meters."""
    return side_sign(side) * dims['tip_lane_y']


def limits(side: str, margin: float = 0.1) -> dict[str, tuple[float, float]]:
    """Joint limits, `margin` radians inside the captured band."""
    out = {}
    for joint in JOINTS:
        spec = SERVO_MAP[f'{side}_arm_{joint}_joint']
        out[joint] = (spec.lower + margin, spec.upper - margin)
    return out


def wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _turn(theta: float, v: tuple[float, float, float]) -> tuple[float, float, float]:
    """Rotate v about +y by theta: positive swings 'down' toward the back."""
    c, s = math.cos(theta), math.sin(theta)
    return (v[0] * c + v[2] * s, v[1], -v[0] * s + v[2] * c)


def fk(q: tuple[float, float, float, float], side: str, dims: dict[str, float]
       ) -> tuple[list[tuple[float, float, float]], tuple[float, float, float]]:
    """Points D (on the J1 axis, at the lane), S, E, W and the fingertip T,
    meters, and the tool's unit direction (wrist toward tip)."""
    s = side_sign(side)
    theta = q[0] + dims['chain_pitch']
    origin = (0.0, s * dims['tip_lane_y'], dims['mount_h'])
    local = [(dims['chain_fwd'], 0.0, dims['chain_up'])]
    phi = 0.0
    for angle, length in zip(q[1:], link_lengths(dims)):
        phi += angle
        x, y, z = local[-1]
        local.append((x, y + length * s * math.sin(phi), z - length * math.cos(phi)))
    pts = [origin]
    for v in local:
        r = _turn(theta, v)
        pts.append((origin[0] + r[0], origin[1] + r[1], origin[2] + r[2]))
    tool = _turn(theta, (0.0, s * math.sin(phi), -math.cos(phi)))
    return pts, tool


def ik(target: tuple[float, float, float], phi_tool: float, side: str,
       dims: dict[str, float]) -> list[tuple[float, float, float, float]]:
    """Every configuration putting the fingertip at `target` with the tool
    at `phi_tool` in the chain's plane. Unchecked against limits; empty if
    out of reach.

    J1 has one job: turn the chain's plane until it holds the target. The
    plane runs chain_fwd from the J1 axis, so two J1 angles do it: one
    leaves the target below the axis in J1's frame (the hanging arm, listed
    first), the other above. The planar 3R chain then reaches the point
    inside the plane: two links to the wrist, the wrist closes the tool,
    with two elbow branches each.
    """
    if len(target) != 3 or not all(math.isfinite(v) for v in (*target, phi_tool)):
        raise ValueError('ik inputs must be finite (x, y, z) and a tool angle')
    s = side_sign(side)
    a1, a2, tool = link_lengths(dims)
    dx, dz = target[0], target[2] - dims['mount_h']
    rho = math.hypot(dx, dz)
    cx = dims['chain_fwd']
    if rho <= abs(cx):
        return []
    # In the chain's plane: a outboard from the lane, b down from the root.
    a = s * target[1] - dims['tip_lane_y']
    wa = a - tool * math.sin(phi_tool)
    out = []
    for branch in (-1.0, 1.0):
        theta = -math.atan2(dz, dx) + branch * math.acos(cx / rho)
        b = dims['chain_up'] - branch * math.sqrt(rho * rho - cx * cx)
        wb = b - tool * math.cos(phi_tool)
        c3 = (wa * wa + wb * wb - a1 * a1 - a2 * a2) / (2 * a1 * a2)
        if abs(c3) > 1.0:
            continue
        q1 = wrap(theta - dims['chain_pitch'])
        for q3 in (math.acos(c3), -math.acos(c3)):
            k1, k2 = a1 + a2 * math.cos(q3), a2 * math.sin(q3)
            q2 = wrap(math.atan2(wa, wb) - math.atan2(k2, k1))
            q4 = wrap(phi_tool - q2 - q3)
            out.append((q1, q2, q3, q4))
    return out


def _samples(p0, p1):
    n = max(1, int(math.ceil(math.dist(p0, p1) / SAMPLE_M)))
    return [tuple(a + (b - a) * i / n for a, b in zip(p0, p1)) for i in range(n + 1)]


def joint_torques_kgcm(q: tuple[float, float, float, float], side: str,
                       dims: dict[str, float],
                       arm_mass_kg: float = ARM_MASS_KG) -> tuple[float, float, float, float]:
    """Static gravity torque (kg.cm) on J1, shoulder, elbow and wrist pitch.

    The arm's mass is spread over upper arm, forearm and tool by length,
    each segment's share at its midpoint, every lever counted as positive
    (never cancelling): the same conservative choice as before 2026-12-10.
    """
    pts, _ = fk(q, side, dims)
    d, sh, el, wr, tip = pts
    segs = [(sh, el), (el, wr), (wr, tip)]
    total = sum(math.dist(a, b) for a, b in segs)
    if total <= 0.0:
        return (0.0, 0.0, 0.0, 0.0)
    theta = q[0] + dims['chain_pitch']
    axis = (math.cos(theta), 0.0, -math.sin(theta))  # the three chain axes
    out = []
    for k, (pivot, unit) in enumerate(((d, (0.0, 1.0, 0.0)), (sh, axis), (el, axis), (wr, axis))):
        tau = 0.0
        for a, b in segs[max(0, k - 1):]:
            mass = arm_mass_kg * math.dist(a, b) / total
            r = [(u + v) / 2 - p for u, v, p in zip(a, b, pivot)]
            # (r x -z) . unit: the lever of a weight about this axis
            tau += mass * abs(-r[1] * unit[0] + r[0] * unit[1])
        out.append(tau * 100.0)
    return tuple(out)


def estimate_base_torque_kgcm(q: tuple[float, float, float, float], side: str,
                              dims: dict[str, float],
                              arm_mass_kg: float = ARM_MASS_KG) -> float:
    """Static gravity torque (kg.cm) on J1 alone."""
    return joint_torques_kgcm(q, side, dims, arm_mass_kg)[0]


def pose_safety_fault(q: tuple[float, float, float, float],
                      side: str,
                      dims: dict[str, float],
                      min_z_m: float = MIN_CLEARANCE_Z_M,
                      max_torque_kgcm: float = MAX_JOINT_TORQUE_KGCM,
                      min_elbow_rad: float = ELBOW_CURL_FLOOR_RAD) -> str | None:
    """Return a human-readable safety fault for `q`, or None if safe."""
    if len(q) != 4 or not all(math.isfinite(v) for v in q):
        return 'non-finite joint angle'
    for joint, val in zip(JOINTS, q):
        spec = SERVO_MAP[f'{side}_arm_{joint}_joint']
        if not (spec.lower - 1e-9 <= val <= spec.upper + 1e-9):
            return f'{joint} ({val:.3f} rad) outside soft limits [{spec.lower:.3f}, {spec.upper:.3f}]'
    if q[2] < min_elbow_rad - 1e-9:
        return f'elbow ({q[2]:.3f} rad) curls past measured body clearance ({min_elbow_rad:.2f} rad)'
    pts, _ = fk(q, side, dims)
    labels = ('shoulder', 'elbow', 'wrist', 'fingertip')
    for label, (_, _, z) in zip(labels, pts[1:]):
        if z < min_z_m - 1e-9:
            return f'{label} height {z * 1000:.1f} mm below clearance floor ({min_z_m * 1000:.1f} mm)'
    s = side_sign(side)
    box_x = dims['mount_lx'] / 2 + LINK_HALF_X_M
    box_y = dims['mount_ly'] / 2 + LINK_HALF_Y_M
    box_lo = dims['mount_h'] - dims['mount_lz'] / 2 - LINK_HALF_Y_M
    for label, a, b in (('upper arm', pts[1], pts[2]), ('forearm', pts[2], pts[3]),
                        ('tool', pts[3], pts[4])):
        for x, y, z in _samples(a, b):
            if s * y < -CENTER_CLEAR_M - 1e-9:
                return (f'{label} at y {y * 1000:+.1f} mm crosses the center line '
                        f'toward the other arm')
            if label != 'upper arm' and abs(x) < box_x and abs(y) < box_y and z > box_lo:
                return (f'{label} at ({x * 1000:.0f}, {y * 1000:+.0f}, {z * 1000:.0f}) mm '
                        f'inside the central box zone')
    for joint, tau in zip(JOINTS, joint_torques_kgcm(q, side, dims)):
        if tau > max_torque_kgcm:
            return f'estimated {joint} torque {tau:.2f} kg.cm exceeds {max_torque_kgcm:.2f} kg.cm limit'
    return None


def check_trajectory_safety(q_start: tuple[float, float, float, float],
                            q_end: tuple[float, float, float, float],
                            side: str,
                            dims: dict[str, float],
                            min_z_m: float = MIN_CLEARANCE_Z_M,
                            max_torque_kgcm: float = MAX_JOINT_TORQUE_KGCM,
                            min_elbow_rad: float = ELBOW_CURL_FLOOR_RAD,
                            rate_hz: float = 50.0) -> str | None:
    """Verify every 50 Hz minimum-jerk ramp tick from q_start to q_end."""
    dt = 1.0 / rate_hz
    motions = []
    for joint, start, end in zip(JOINTS, q_start, q_end):
        spec = SERVO_MAP[f'{side}_arm_{joint}_joint']
        m = JointMotion(spec.clamp(start), spec.max_rate)
        m.set_target(spec.clamp(end))
        motions.append(m)

    # Worst-case settle time + 0.5 s safety margin in ticks.
    max_ticks = 0
    for joint, start, end in zip(JOINTS, q_start, q_end):
        spec = SERVO_MAP[f'{side}_arm_{joint}_joint']
        t_s = 1.875 * abs(end - start) / spec.max_rate
        max_ticks = max(max_ticks, int(math.ceil((t_s + 0.5) * rate_hz)))
    max_ticks = max(max_ticks, 10)

    for tick in range(1, max_ticks + 1):
        q_tick = tuple(m.step(dt) for m in motions)
        fault = pose_safety_fault(
            q_tick, side, dims,
            min_z_m=min_z_m,
            max_torque_kgcm=max_torque_kgcm,
            min_elbow_rad=min_elbow_rad,
        )
        if fault is not None:
            return f'tick {tick} ({tick * dt:.2f} s): {fault}'
    return None


def _inside(q: tuple[float, float, float, float],
            lim: dict[str, tuple[float, float]]) -> bool:
    return all(lim[j][0] <= v <= lim[j][1] for j, v in zip(JOINTS, q))


def solve_pose(target: tuple[float, float, float], side: str,
               dims: dict[str, float] | None = None,
               phi_tool: float = 0.0,
               wrist_roll: float = 0.0,
               finger: float = 0.0,
               margin: float = 0.1,
               min_z_m: float = MIN_CLEARANCE_Z_M,
               max_torque_kgcm: float = MAX_JOINT_TORQUE_KGCM,
               min_elbow_rad: float = ELBOW_CURL_FLOOR_RAD,
               near: tuple[float, float, float, float] | None = None,
               tool_scan_deg: float = 0.0,
               tool_step_deg: float = 1.0) -> dict[str, float] | None:
    """Solve IK with safety checks and return 6-joint targets, or None.

    With tool_scan_deg the tool may lean up to that many degrees either
    way from phi_tool inside the plane. Among the valid branches it keeps
    the smallest lean, then the least bent; given `near` (the previous
    step's angles) the closest to it, so a path drawn in small steps
    never hops between elbow branches.
    """
    if side not in SIDES:
        raise ValueError(f'unknown side {side!r}: expected one of {SIDES}')
    if not (len(target) == 3 and all(math.isfinite(v) for v in target)
            and all(math.isfinite(v) for v in (phi_tool, wrist_roll, finger, tool_scan_deg))):
        raise ValueError('solve_pose inputs must be finite, the target (x, y, z) in meters')
    if dims is None:
        dims = load_dimensions()

    lim = limits(side, margin)
    leans = [0.0]
    k = 1
    while k * tool_step_deg <= tool_scan_deg + 1e-9:
        leans += [k * tool_step_deg, -k * tool_step_deg]
        k += 1
    best, best_cost = None, None
    for lean in leans:
        for q in ik(target, phi_tool + math.radians(lean), side, dims):
            if not _inside(q, lim):
                continue
            if pose_safety_fault(q, side, dims, min_z_m=min_z_m, max_torque_kgcm=max_torque_kgcm,
                                 min_elbow_rad=min_elbow_rad) is not None:
                continue
            if near is None:
                cost = (abs(lean), sum(abs(v) for v in q))
            else:
                cost = (sum(abs(v - n) for v, n in zip(q, near)), abs(lean))
            if best is None or cost < best_cost:
                best, best_cost = q, cost
    if best is None:
        return None
    pose = {f'{side}_arm_{joint}_joint': float(val) for joint, val in zip(JOINTS, best)}
    pose[f'{side}_arm_wrist_roll_joint'] = SERVO_MAP[f'{side}_arm_wrist_roll_joint'].clamp(wrist_roll)
    pose[f'{side}_arm_finger_l_joint'] = SERVO_MAP[f'{side}_arm_finger_l_joint'].clamp(finger)
    return pose
