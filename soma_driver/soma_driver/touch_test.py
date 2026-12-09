"""Bench tool logic for v0.3: touch (x, z) points along an arm lane.

PURE module (no ROS): runs under pytest on any machine, no hardware needed.

Plans a sequence of planar IK targets along one arm's lane (y = +-81 mm),
verifies every transition and unwind path at 50 Hz against plate clearance,
elbow curl floor, soft limits, and estimated base torque before moving,
steps one ENTER at a time, logs measured (x_mm, z_mm) into CSV, and
always returns the arm home on q, Ctrl-C, EOF, or any error.
"""
import argparse
import csv
import math
from dataclasses import dataclass
from pathlib import Path

from .kinematics import (
    ELBOW_CURL_FLOOR_RAD,
    JOINTS,
    MAX_BASE_TORQUE_KGCM,
    MIN_CLEARANCE_Z_M,
    SIDES,
    check_trajectory_safety,
    fk,
    load_dimensions,
    solve_pose,
)
from .primitives import HOME, settle_time_s
from .servo_map import SERVO_MAP
from .trajectory import JointMotion

MIN_Z_MM = 10.0

# In front, where the column camera sees them (2026-12-09). From the mast
# the box, the eyes and the arms hide each lane behind about x = +55 mm, so
# a point there can only be taped by hand, which failed the same day. At
# z = 60 the planner passes x = 40 .. 100 on the left lane and 40 .. 85 on
# the right: these three fit both, with 5 mm to spare on the right.
CAMERA_VISIBLE_FROM_X_MM = 55.0
DEFAULT_POINTS_MM: tuple[tuple[float, float], ...] = (
    (60.0, 60.0),
    (70.0, 60.0),
    (80.0, 60.0),
)


@dataclass(frozen=True)
class TrialPlan:
    index: int
    x_mm: float
    z_mm: float
    phi_deg: float
    pose: dict[str, float]


@dataclass(frozen=True)
class TrialResult:
    trial: int
    side: str
    requested_x_mm: float
    requested_z_mm: float
    phi_deg: float
    reached_x_mm: float
    reached_z_mm: float
    dx_mm: float
    dz_mm: float
    error_mm: float


def arm_home(side: str) -> dict[str, float]:
    prefix = f'{side}_arm_'
    return {k: v for k, v in HOME.items() if k.startswith(prefix)}


def _q4(side: str, pose: dict[str, float]) -> tuple[float, float, float, float]:
    return tuple(pose[f'{side}_arm_{j}_joint'] for j in JOINTS)


def parse_points(raw: list[str] | None) -> list[tuple[float, float]]:
    """Parse 'x,z' strings in mm into finite [(x_mm, z_mm), ...]."""
    if not raw:
        return list(DEFAULT_POINTS_MM)
    points = []
    for item in raw:
        parts = item.split(',')
        if len(parts) != 2:
            raise ValueError(f'point {item!r} must be x,z in mm (e.g. -30,30)')
        x_mm, z_mm = float(parts[0]), float(parts[1])
        if not (math.isfinite(x_mm) and math.isfinite(z_mm)):
            raise ValueError(f'point {item!r} must be finite')
        points.append((x_mm, z_mm))
    return points


def parse_cli(argv: list[str]) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        prog='soma_touch_test',
        description=__doc__.split('\n')[0])
    ap.add_argument('--arm', choices=SIDES, default='left',
                    help='which arm lane to test (default: left)')
    ap.add_argument('--points', nargs='+', default=None,
                    help='target points as x,z in mm (default: 60,60 70,60 80,60, in the camera view)')
    ap.add_argument('--tilt', type=float, default=0.0,
                    help='tool tilt from vertical in degrees (default: 0)')
    ap.add_argument('--dwell', type=float, default=None,
                    help='override settle wait in seconds (default: auto from ramp)')
    ap.add_argument('--csv', type=Path, default=None,
                    help='output CSV path (default: calibration/touch_test_<stamp>_<arm>.csv)')
    ap.add_argument('--dab', type=float, nargs='+', default=None, metavar='X',
                    help='dab mode: x in mm of each dot to mark on the raised surface')
    ap.add_argument('--surface', type=float, default=None,
                    help='dab mode: top of the paper on the box, mm over the plate (from the camera)')
    ap.add_argument('--box-near', type=float, default=None,
                    help='dab mode: x in mm of the box edge facing the robot (from the camera)')
    ap.add_argument('--step', action='store_true',
                    help='dab mode: ENTER before every route step, with where the model puts the tip')
    ap.add_argument('--pen', type=float, default=0.0,
                    help='dab mode: mm a pen sticks out past the fingertips (default 0: inked fingertips)')
    known_flags = {'-h', '--help', '--arm', '--points', '--tilt', '--dwell', '--csv',
                   '--dab', '--surface', '--box-near', '--pen', '--step'}
    raw_points: list[str] = []
    filtered: list[str] = []
    i = 0
    while i < len(argv):
        tok = argv[i]
        if tok == '--points':
            i += 1
            while i < len(argv) and argv[i] not in known_flags:
                raw_points.append(argv[i])
                i += 1
            if not raw_points:
                ap.error('argument --points: expected at least one argument')
            continue
        filtered.append(tok)
        i += 1
    args = ap.parse_args(filtered)
    if args.points is None and raw_points:
        args.points = raw_points
    if not math.isfinite(args.tilt):
        ap.error('--tilt must be finite')
    if args.dwell is not None and (not math.isfinite(args.dwell) or args.dwell <= 0.0):
        ap.error('--dwell must be > 0')
    if args.dab is not None:
        if args.points is not None:
            ap.error('--dab and --points are two different tests: pick one')
        if args.surface is None or args.box_near is None:
            ap.error('--dab needs --surface and --box-near (both read by the camera)')
        for name in ('surface', 'box_near', 'pen'):
            if not math.isfinite(getattr(args, name)):
                ap.error(f'--{name.replace("_", "-")} must be finite')
    args.parsed_points = parse_points(args.points)
    return args


def plan_trials(side: str, points_mm: list[tuple[float, float]],
                dims: dict[str, float] | None = None,
                phi_deg: float = 0.0,
                margin: float = 0.1,
                min_z_mm: float = MIN_Z_MM,
                max_torque_kgcm: float = MAX_BASE_TORQUE_KGCM,
                min_elbow_rad: float = ELBOW_CURL_FLOOR_RAD) -> list[TrialPlan]:
    """Solve IK and verify 50 Hz trajectory safety for every step and unwind."""
    if not points_mm:
        raise ValueError('at least one target point is required')
    if not math.isfinite(phi_deg):
        raise ValueError('tilt must be finite')
    if dims is None:
        dims = load_dimensions()
    phi_rad = math.radians(phi_deg)
    min_z_m = min_z_mm / 1000.0
    trials: list[TrialPlan] = []
    bad: list[str] = []
    for idx, (x_mm, z_mm) in enumerate(points_mm, start=1):
        if not (math.isfinite(x_mm) and math.isfinite(z_mm)):
            bad.append(f'({x_mm}, {z_mm}): non-finite coordinate')
            continue
        if z_mm < min_z_mm:
            bad.append(f'({x_mm:g}, {z_mm:g}): below {min_z_mm:g} mm safety floor')
            continue
        pose = solve_pose(
            (x_mm / 1000.0, z_mm / 1000.0), side, dims,
            phi_tool=phi_rad, margin=margin,
            min_z_m=min_z_m, max_torque_kgcm=max_torque_kgcm,
            min_elbow_rad=min_elbow_rad,
        )
        if pose is None:
            bad.append(f'({x_mm:g}, {z_mm:g}): unreachable or unsafe')
        else:
            trials.append(TrialPlan(idx, x_mm, z_mm, phi_deg, pose))
    if bad:
        raise ValueError(f'unsafe or unreachable point(s) on {side} lane: ' + '; '.join(bad))

    # Verify every forward transition AND every abort-unwind path to home.
    home_q = _q4(side, arm_home(side))
    prev_q = home_q
    prev_label = 'home'
    for t in trials:
        curr_q = _q4(side, t.pose)
        label = f'trial {t.index} ({t.x_mm:g}, {t.z_mm:g})'
        fault = check_trajectory_safety(
            prev_q, curr_q, side, dims,
            min_z_m=min_z_m, max_torque_kgcm=max_torque_kgcm,
            min_elbow_rad=min_elbow_rad,
        )
        if fault is not None:
            raise ValueError(f'unsafe transition {prev_label} -> {label}: {fault}')
        unwind_fault = check_trajectory_safety(
            curr_q, home_q, side, dims,
            min_z_m=min_z_m, max_torque_kgcm=max_torque_kgcm,
            min_elbow_rad=min_elbow_rad,
        )
        if unwind_fault is not None:
            raise ValueError(f'unsafe unwind {label} -> home: {unwind_fault}')
        prev_q = curr_q
        prev_label = label
    return trials


def _parse_measurement(text: str) -> tuple[float, float] | str | None:
    s = text.strip().lower()
    if s in ('q', 'quit'):
        return 'quit'
    if s in ('s', 'skip'):
        return 'skip'
    parts = s.replace(',', ' ').split()
    if len(parts) != 2:
        return None
    try:
        x_mm, z_mm = float(parts[0]), float(parts[1])
    except ValueError:
        return None
    if not (math.isfinite(x_mm) and math.isfinite(z_mm)):
        return None
    return x_mm, z_mm


class UnwindInterrupted(KeyboardInterrupt):
    """A second interrupt stopped the walk home: the arm is NOT at home."""


def _unwind_home(home: dict[str, float], walked: list[dict[str, float]],
                 publish, sleep, out, dwell_override: float | None) -> None:
    if len(walked) <= 1:
        return
    current = walked[-1]
    try:
        for pose in reversed(walked[:-1]):
            wait = dwell_override if dwell_override is not None else max(
                1.0, settle_time_s(pose, current) + 0.3)
            publish(pose)
            sleep(wait)
            current = pose
    except (EOFError, KeyboardInterrupt):
        # A second Ctrl-C is the operator saying stop: honour it, and never
        # report home when the arm is not there (2026-12-03, mock rehearsal).
        out('\nunwind interrupted: the arm is NOT home, the driver holds the '
            'last pose sent. Bring it home with soma_primitives home.')
        raise UnwindInterrupted from None
    out('arm back at home.')


def run_trials(trials: list[TrialPlan], side: str, publish, sleep, ask, out,
               dwell: float | None = None) -> list[TrialResult]:
    """Step through planned trials, recording measured positions safely."""
    home = arm_home(side)
    walked: list[dict[str, float]] = [home]
    results: list[TrialResult] = []
    total = len(trials)
    try:
        for t in trials:
            ans = ask(f'[{t.index}/{total}] {side} -> ({t.x_mm:+.1f}, {t.z_mm:+.1f}) mm '
                      f'(tilt {t.phi_deg:g} deg). ENTER to move, q to abort: ')
            if ans.strip().lower() in ('q', 'quit'):
                break
            wait = dwell if dwell is not None else max(
                1.0, settle_time_s(t.pose, walked[-1]) + 0.3)
            # Record before publishing so an interrupt during publish/sleep
            # still triggers a full unwind back to home.
            walked.append(t.pose)
            publish(t.pose)
            sleep(wait)

            while True:
                raw = ask('  measured (x_mm z_mm), s to skip, q to abort: ')
                parsed = _parse_measurement(raw)
                if parsed == 'quit':
                    return results
                if parsed == 'skip':
                    break
                if parsed is not None:
                    rx, rz = parsed
                    dx = rx - t.x_mm
                    dz = rz - t.z_mm
                    err = math.hypot(dx, dz)
                    results.append(TrialResult(
                        trial=t.index,
                        side=side,
                        requested_x_mm=t.x_mm,
                        requested_z_mm=t.z_mm,
                        phi_deg=t.phi_deg,
                        reached_x_mm=rx,
                        reached_z_mm=rz,
                        dx_mm=dx,
                        dz_mm=dz,
                        error_mm=err,
                    ))
                    out(f'  error: {err:.2f} mm (dx={dx:+.2f}, dz={dz:+.2f})')
                    break
                out('  enter two finite numbers in mm (e.g. -28.5 31.0), s, or q')
    except (EOFError, KeyboardInterrupt):
        out('\ninterrupted, returning arm home...')
        raise
    finally:
        _unwind_home(home, walked, publish, sleep, out, dwell)
    return results


def write_csv(path: Path, results: list[TrialResult]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow([
            'trial', 'side', 'requested_x_mm', 'requested_z_mm', 'phi_deg',
            'reached_x_mm', 'reached_z_mm', 'dx_mm', 'dz_mm', 'error_mm',
        ])
        for r in results:
            w.writerow([
                r.trial, r.side, f'{r.requested_x_mm:.2f}', f'{r.requested_z_mm:.2f}',
                f'{r.phi_deg:.2f}', f'{r.reached_x_mm:.2f}', f'{r.reached_z_mm:.2f}',
                f'{r.dx_mm:.2f}', f'{r.dz_mm:.2f}', f'{r.error_mm:.2f}',
            ])


def summarize(results: list[TrialResult]) -> str:
    if not results:
        return 'no measurements recorded.'
    errors = [r.error_mm for r in results]
    mean_err = sum(errors) / len(errors)
    max_err = max(errors)
    lines = [
        f'{len(results)} measurement(s): mean error {mean_err:.2f} mm, max {max_err:.2f} mm',
    ]
    by_target: dict[tuple[float, float], list[TrialResult]] = {}
    for r in results:
        by_target.setdefault((r.requested_x_mm, r.requested_z_mm), []).append(r)
    repeats = []
    for (tx, tz), group in by_target.items():
        if len(group) < 2:
            continue
        spread = max(
            math.hypot(a.reached_x_mm - b.reached_x_mm, a.reached_z_mm - b.reached_z_mm)
            for i, a in enumerate(group) for b in group[i + 1:])
        repeats.append(f'({tx:g}, {tz:g}) mm: {spread:.2f} mm ({len(group)} trials)')
    if repeats:
        lines.append('repeatability max spread: ' + '; '.join(repeats))
    return '\n'.join(lines)


# ---------------------------------------------------------------- dab mode
#
# The camera cannot see the fingertip while it touches: the gripper hides it
# from above. So the tip leaves the measurement behind (2026-12-09, Andres's
# idea): inked fingertips, or a pen beside them, dab paper on a raised box in
# front of the robot, and one photo after the arm leaves measures every dot on
# the plane, where the deck calibration is at its best. x comes from the dot,
# z from whether it marked at all.
#
# The box is an obstacle the plain planner does not know, so every 50 Hz tick
# of every move, both ways (the unwind walks the moves backwards), is checked
# against it: off target, the pen tip, fingertip and wrist stay
# DAB_BOX_CLEAR_MM above the box top anywhere past its near edge; on the way
# down and up, the pen tip stays over its target and stops DAB_PRESS_MM into
# the surface. The press is never held (rule 3): the arm goes back up as soon
# as the ramp arrives.
DAB_HOVER_MM = 12.0
DAB_PRESS_MM = 2.0
DAB_BOX_CLEAR_MM = 8.0
DAB_BOX_MARGIN_X_MM = 10.0
DAB_TARGET_TOL_X_MM = 5.0
DAB_PEN_MAX_MM = 30.0


DAB_STEP_MM = 5.0
DAB_MAX_STEP_RAD = 0.35


@dataclass(frozen=True)
class DabPlan:
    index: int
    x_mm: float
    surface_z_mm: float
    approach: tuple[dict[str, float], ...]     # straight-line steps, the last one is the hover
    descent: tuple[dict[str, float], ...]      # straight down in steps, the last one is the touch

    @property
    def touch(self) -> dict[str, float]:
        return self.descent[-1]

    @property
    def hover(self) -> dict[str, float]:
        return self.approach[-1]


def pen_tip_mm(q: tuple[float, float, float, float], dims: dict[str, float],
               pen_mm: float) -> tuple[tuple[float, float], list[tuple[float, float]]]:
    """The marking point, pen_mm past the fingertip along the tool, in mm,
    and every joint point of the chain, in meters."""
    pts, phi = fk(q, dims)
    tx, tz = pts[-1]
    p = pen_mm / 1000.0
    return ((tx - p * math.sin(phi)) * 1000.0, (tz - p * math.cos(phi)) * 1000.0), pts


def _ticks(q_start, q_end, side: str, rate_hz: float = 50.0):
    """The 50 Hz minimum-jerk ticks the driver plays from q_start to q_end
    (the same sampling check_trajectory_safety uses)."""
    dt = 1.0 / rate_hz
    motions, max_ticks = [], 10
    for joint, start, end in zip(JOINTS, q_start, q_end):
        spec = SERVO_MAP[f'{side}_arm_{joint}_joint']
        m = JointMotion(spec.clamp(start), spec.max_rate)
        m.set_target(spec.clamp(end))
        motions.append(m)
        t_s = 1.875 * abs(end - start) / spec.max_rate
        max_ticks = max(max_ticks, int(math.ceil((t_s + 0.5) * rate_hz)))
    for _ in range(max_ticks):
        yield tuple(m.step(dt) for m in motions)


def dab_pose_fault(q, dims, pen_mm: float, surface_z_mm: float, box_near_x_mm: float,
                   target_x_mm: float | None = None) -> str | None:
    """The box and the pen against one pose, or None. target_x_mm is None
    while travelling, the dab's target while going down and up."""
    (px, pz), pts = pen_tip_mm(q, dims, pen_mm)
    if pz < MIN_CLEARANCE_Z_M * 1000.0 - 1e-6:
        return f'pen tip {pz:.1f} mm above the plate, under the {MIN_CLEARANCE_Z_M * 1000:.0f} mm floor'
    near = box_near_x_mm - DAB_BOX_MARGIN_X_MM
    body = [('wrist', pts[3]), ('fingertip', pts[4])]
    if target_x_mm is None:
        points = [('pen tip', (px / 1000.0, pz / 1000.0))] + body
        floor = surface_z_mm + DAB_BOX_CLEAR_MM
    else:
        if abs(px - target_x_mm) > DAB_TARGET_TOL_X_MM:
            return f'pen tip x {px:.1f} mm strays from the target {target_x_mm:g} on the way down'
        if pz < surface_z_mm - DAB_PRESS_MM - 0.5:
            return f'pen tip {pz:.1f} mm, deeper than {DAB_PRESS_MM:g} mm into the surface'
        points = body if pen_mm > 0 else []
        floor = surface_z_mm + 1.0
    for label, (x, z) in points:
        if x * 1000.0 >= near and z * 1000.0 < floor - 1e-6:
            return f'{label} at ({x * 1000:.1f}, {z * 1000:.1f}) mm inside the box zone'
    return None


def plan_dabs(side: str, xs_mm: list[float], surface_z_mm: float, pen_mm: float,
              box_near_x_mm: float, dims: dict[str, float] | None = None,
              phi_deg: float = 0.0, hover_mm: float = DAB_HOVER_MM,
              press_mm: float = DAB_PRESS_MM, margin: float = 0.1) -> list[DabPlan]:
    """The route of every dab, as straight lines in 5 mm steps, every move verified.

    A single joint-space move from home to over the box swings the tip
    forward before it rises (minimum-jerk per joint, each with its own
    duration), straight into the box's edge. So the route is drawn in the
    lane plane instead: straight up from the hanging tip to hover height,
    across over the box to each target, down to dab and back up. Each step
    is solved by IK and stays under DAB_MAX_STEP_RAD per joint, and every
    step is checked both ways at 50 Hz: the unwind walks it backwards.
    """
    values = [surface_z_mm, pen_mm, box_near_x_mm, phi_deg, hover_mm, press_mm, *xs_mm]
    if not xs_mm:
        raise ValueError('at least one dab x is required')
    if not all(math.isfinite(v) for v in values):
        raise ValueError('dab inputs must be finite')
    if not 0.0 <= pen_mm <= DAB_PEN_MAX_MM:
        raise ValueError(f'pen must stick out 0 .. {DAB_PEN_MAX_MM:g} mm past the fingertip')
    if surface_z_mm < MIN_Z_MM:
        raise ValueError(f'surface at {surface_z_mm:g} mm: below the {MIN_Z_MM:g} mm floor')
    if not 0.0 < press_mm <= DAB_PRESS_MM:
        raise ValueError(f'press must be 0 .. {DAB_PRESS_MM:g} mm')
    if hover_mm < DAB_BOX_CLEAR_MM:
        raise ValueError(f'hover must be at least {DAB_BOX_CLEAR_MM:g} mm')
    for x in xs_mm:
        if x < box_near_x_mm + 5.0:
            raise ValueError(f'dab at x {x:g} is not on the box (near edge {box_near_x_mm:g} mm)')
    if dims is None:
        dims = load_dimensions()
    phi = math.radians(phi_deg)

    last = [None]                                  # the previous step, for IK continuity

    def solve(x_mm, tip_z_mm):
        # the fingertip target that puts the pen tip at (x_mm, tip_z_mm)
        fx = x_mm + pen_mm * math.sin(phi)
        fz = tip_z_mm + pen_mm * math.cos(phi)
        pose = solve_pose((fx / 1000.0, fz / 1000.0), side, dims, phi_tool=phi, margin=margin,
                          near=last[0])
        if pose is None:
            raise ValueError(f'dab route unreachable or unsafe at ({x_mm:.1f}, {tip_z_mm:.1f}) mm')
        return pose

    def line(p0, p1):
        n = max(1, int(math.ceil(math.hypot(p1[0] - p0[0], p1[1] - p0[1]) / DAB_STEP_MM)))
        out = []
        for i in range(1, n + 1):
            pose = solve(p0[0] + (p1[0] - p0[0]) * i / n, p0[1] + (p1[1] - p0[1]) * i / n)
            last[0] = _q4(side, pose)
            out.append(pose)
        return out

    home_pose = arm_home(side)
    last[0] = _q4(side, home_pose)
    (hx, hz), _ = pen_tip_mm(_q4(side, home_pose), dims, pen_mm)
    hover_z = surface_z_mm + hover_mm
    # Up from the hanging tip, then forward and up to hover height just short
    # of the box zone, then across. Rising straight to hover height first is
    # worse: past z ~65 above the hanging tip the elbow must change branch.
    edge_x = box_near_x_mm - DAB_BOX_MARGIN_X_MM
    rise = (hx, hover_z - 5.0)
    plans = []
    here = None
    for idx, x in enumerate(xs_mm, start=1):
        if here is None:
            route = line((hx, hz), rise)
            if edge_x > hx:
                route += line(rise, (edge_x, hover_z))
                route += line((edge_x, hover_z), (x, hover_z))
            else:
                route += line(rise, (x, hover_z))
        else:
            route = line(here, (x, hover_z))
        descent = line((x, hover_z), (x, surface_z_mm - press_mm))
        last[0] = _q4(side, route[-1])            # the arm climbs back to the hover
        plans.append(DabPlan(idx, x, surface_z_mm, tuple(route), tuple(descent)))
        here = (x, hover_z)

    # every move, as the runner plays it and as the unwind plays it back
    moves = []
    prev = _q4(side, home_pose)
    for t in plans:
        for pose in t.approach:
            q = _q4(side, pose)
            moves.append((f'approach to dab {t.index}', prev, q, None))
            prev = q
        down = prev
        for pose in t.descent:
            q = _q4(side, pose)
            moves.append((f'dab {t.index}', down, q, t.x_mm))
            down = q
    for label, a, b, target in moves:
        jump = max(abs(u - v) for u, v in zip(a, b))
        if jump > DAB_MAX_STEP_RAD:
            raise ValueError(f'{label}: a joint jumps {jump:.2f} rad in one step (IK branch change)')
        for direction, q0, q1 in (('', a, b), (' (backwards)', b, a)):
            fault = check_trajectory_safety(q0, q1, side, dims)
            if fault is None:
                for tick, q in enumerate(_ticks(q0, q1, side), start=1):
                    fault = dab_pose_fault(q, dims, pen_mm, surface_z_mm, box_near_x_mm, target)
                    if fault is not None:
                        fault = f'tick {tick} ({tick / 50.0:.2f} s): {fault}'
                        break
            if fault is not None:
                raise ValueError(f'unsafe move, {label}{direction}: {fault}')
    return plans


def run_dabs(plans: list[DabPlan], side: str, publish, sleep, ask, out,
             dwell: float | None = None, step: bool = False,
             dims: dict[str, float] | None = None, pen_mm: float = 0.0) -> int:
    """Hover over each target, dab, come back up; home at the end or on abort.
    With step, every route step waits for ENTER and first prints where the
    model puts the tip, so the first step where the metal parts from the
    model is the one to stop at (2026-12-09: the left arm left the route).
    Returns how many dabs were made."""
    if step and dims is None:
        dims = load_dimensions()
    home = arm_home(side)
    walked: list[dict[str, float]] = [home]
    done = 0

    def go(pose, extra=0.3):
        wait = dwell if dwell is not None else max(0.5, settle_time_s(pose, walked[-1]) + extra)
        walked.append(pose)                        # before publishing: an interrupt still unwinds
        publish(pose)
        sleep(wait)

    try:
        total = len(plans)
        for t in plans:
            ans = ask(f'[{t.index}/{total}] {side}: hover over x {t.x_mm:+.1f} mm. ENTER to move, q to abort: ')
            if ans.strip().lower() in ('q', 'quit'):
                break
            for k, pose in enumerate(t.approach, start=1):
                if step:
                    (x, z), _ = pen_tip_mm(_q4(side, pose), dims, pen_mm)
                    q = _q4(side, pose)
                    a = ask(f'  step {k}/{len(t.approach)}: the model puts the tip at x {x:.0f}, '
                            f'z {z:.0f} mm (joints {", ".join(f"{v:+.2f}" for v in q)}). '
                            f'ENTER, q to abort: ').strip().lower()
                    if a in ('q', 'quit'):
                        return done
                go(pose, extra=0.1)
            ans = ask(f'  over the target. ENTER to dab ({DAB_PRESS_MM:g} mm in, straight back up), '
                      f's to skip, q to abort: ')
            a = ans.strip().lower()
            if a in ('q', 'quit'):
                break
            if a in ('s', 'skip'):
                continue
            for pose in t.descent[:-1]:
                go(pose, extra=0.05)
            go(t.touch, extra=0.15)                # the press is never held: straight back up
            for pose in list(reversed(t.descent[:-1])) + [t.hover]:
                go(pose, extra=0.05)
            del walked[-2 * len(t.descent):]       # back over the target: unwind from here
            done += 1
            out(f'  dab {t.index} done.')
    except (EOFError, KeyboardInterrupt):
        out('\ninterrupted, returning arm home...')
        raise
    finally:
        _unwind_home(home, walked, publish, sleep, out, dwell)
    return done
