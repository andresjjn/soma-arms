"""Bench tool logic for v0.3: touch (x, y, z) points in front of an arm.

PURE module (no ROS): runs under pytest on any machine, no hardware needed.

Plans a sequence of IK targets for one arm (a point given as x,z sits on
the arm's lane, y = +-81 mm, where it hangs), verifies every transition and
unwind path at 50 Hz against plate clearance, the box and the other arm,
elbow curl floor, soft limits, and estimated joint torques before moving,
steps one ENTER at a time, logs the measured point into CSV, and always
returns the arm home on q, Ctrl-C, EOF, or any error.

Since 2026-12-10 the targets are 3D: the camera found that the shoulder,
elbow and wrist pitch swing the arm sideways, so the arm is not confined
to its lane (kinematics.py). The tool may lean up to TOUCH_LEAN_DEG inside
its plane to reach a point: the right wrist bends only 0.40 rad outward,
too little to fold the right arm onto its own lane with a straight tool.
"""
import argparse
import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path

from .kinematics import (
    ELBOW_CURL_FLOOR_RAD,
    JOINTS,
    MAX_JOINT_TORQUE_KGCM,
    MIN_CLEARANCE_Z_M,
    SIDES,
    check_trajectory_safety,
    fk,
    lane_y,
    load_dimensions,
    solve_pose,
)
from .primitives import HOME, settle_time_s
from .servo_map import SERVO_MAP
from .trajectory import JointMotion

MIN_Z_MM = 10.0

# In front, where the column camera sees them (2026-12-09). From the mast
# the box, the eyes and the arms hide each lane behind about x = +55 mm, so
# a point there can only be taped by hand, which failed the same day. On
# the lane at z = 60 the planner passes x = 50 .. 100 on the left and
# -10 .. 100 on the right with the tool leaning (2026-12-10 model): these
# three fit both.
CAMERA_VISIBLE_FROM_X_MM = 55.0
DEFAULT_POINTS_MM: tuple[tuple[float, float], ...] = (
    (60.0, 60.0),
    (70.0, 60.0),
    (80.0, 60.0),
)
TOUCH_LEAN_DEG = 30.0


@dataclass(frozen=True)
class TrialPlan:
    index: int
    x_mm: float
    y_mm: float
    z_mm: float
    phi_deg: float                       # the tool's angle in its plane, as solved
    route: tuple[dict[str, float], ...]  # straight-line steps from the previous point

    @property
    def pose(self) -> dict[str, float]:
        return self.route[-1]


@dataclass(frozen=True)
class TrialResult:
    trial: int
    side: str
    requested_x_mm: float
    requested_y_mm: float
    requested_z_mm: float
    phi_deg: float
    reached_x_mm: float
    reached_y_mm: float | None           # None when only x and z were measured
    reached_z_mm: float
    dx_mm: float
    dy_mm: float | None
    dz_mm: float
    error_mm: float


def arm_home(side: str) -> dict[str, float]:
    prefix = f'{side}_arm_'
    return {k: v for k, v in HOME.items() if k.startswith(prefix)}


def _q4(side: str, pose: dict[str, float]) -> tuple[float, float, float, float]:
    return tuple(pose[f'{side}_arm_{j}_joint'] for j in JOINTS)


def parse_points(raw: list[str] | None) -> list[tuple[float, ...]]:
    """Parse 'x,z' (on the arm's lane) or 'x,y,z' strings in mm."""
    if not raw:
        return list(DEFAULT_POINTS_MM)
    points = []
    for item in raw:
        parts = item.split(',')
        if len(parts) not in (2, 3):
            raise ValueError(f'point {item!r} must be x,z or x,y,z in mm (e.g. 70,60 or 70,90,60)')
        values = tuple(float(v) for v in parts)
        if not all(math.isfinite(v) for v in values):
            raise ValueError(f'point {item!r} must be finite')
        points.append(values)
    return points


def point_3d(point: tuple[float, ...], side: str, dims: dict[str, float]) -> tuple[float, float, float]:
    """(x, z) on the arm's lane, or (x, y, z), as (x, y, z) in mm."""
    if len(point) == 2:
        return (point[0], lane_y(side, dims) * 1000.0, point[1])
    return tuple(point)


def parse_cli(argv: list[str]) -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        prog='soma_touch_test',
        description=__doc__.split('\n')[0])
    ap.add_argument('--arm', choices=SIDES, default='left',
                    help='which arm lane to test (default: left)')
    ap.add_argument('--points', nargs='+', default=None,
                    help='target points as x,z on the lane or x,y,z, in mm '
                         '(default: 60,60 70,60 80,60, in the camera view)')
    ap.add_argument('--tilt', type=float, default=0.0,
                    help='tool angle in its plane, degrees, outboard positive (default: 0, '
                         f'leaning up to {TOUCH_LEAN_DEG:g} either way when needed)')
    ap.add_argument('--lean', type=float, default=TOUCH_LEAN_DEG,
                    help='how far the tool may lean from --tilt in its plane, degrees; 0 holds it '
                         f'(default {TOUCH_LEAN_DEG:g})')
    ap.add_argument('--dwell', type=float, default=None,
                    help='override settle wait in seconds (default: auto from ramp)')
    ap.add_argument('--no-camera', action='store_true',
                    help='type every measurement, even if the camera watcher is running')
    ap.add_argument('--csv', type=Path, default=None,
                    help='output CSV path (default: calibration/touch_test_<stamp>_<arm>.csv)')
    ap.add_argument('--dab', type=float, nargs='+', default=None, metavar='X',
                    help='dab mode: x in mm of each dot to mark on the raised surface')
    ap.add_argument('--y', type=float, default=None,
                    help='dab mode: y in mm of the dots (default: the arm\'s lane)')
    ap.add_argument('--surface', type=float, default=None,
                    help='dab mode: top of the paper on the box, mm over the plate (from the camera)')
    ap.add_argument('--box-near', type=float, default=None,
                    help='dab mode: x in mm of the box edge facing the robot (from the camera)')
    ap.add_argument('--step', action='store_true',
                    help='dab mode: ENTER before every route step, with where the model puts the tip')
    ap.add_argument('--pen', type=float, default=0.0,
                    help='dab mode: mm a pen sticks out past the fingertips (default 0: inked fingertips)')
    ap.add_argument('--handoff', action='store_true',
                    help='hand-off: take an object at --take, let it go at --drop (soma_driver.handoff)')
    ap.add_argument('--take', default=None, metavar='X,Y,Z',
                    help='hand-off: where the object is handed over, mm (default 110,+-81,100)')
    ap.add_argument('--drop', default=None, metavar='X,Y,Z',
                    help='hand-off: where it is let go, mm (default 140,+-130,140)')
    known_flags = {'-h', '--help', '--arm', '--points', '--tilt', '--lean', '--dwell', '--csv', '--no-camera',
                   '--dab', '--y', '--surface', '--box-near', '--pen', '--step',
                   '--handoff', '--take', '--drop'}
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
    if not 0.0 <= args.lean <= TOUCH_LEAN_DEG:
        ap.error(f'--lean must be between 0 and {TOUCH_LEAN_DEG:g} degrees')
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
        if args.y is not None and not math.isfinite(args.y):
            ap.error('--y must be finite')
    if args.handoff and (args.points is not None or args.dab is not None):
        ap.error('--handoff, --dab and --points are different tests: pick one')
    for name in ('take', 'drop'):
        raw = getattr(args, name)
        if raw is not None:
            if not args.handoff:
                ap.error(f'--{name} belongs to --handoff')
            try:
                pt = parse_points([raw])[0]
            except ValueError as exc:
                ap.error(f'--{name}: {exc}')
            if len(pt) != 3:
                ap.error(f'--{name} needs x,y,z in mm')
            setattr(args, name, pt)
    args.parsed_points = parse_points(args.points)
    return args


# Every move is published in small steps. One joint-space move does not
# do: each joint ramps on its own clock, so on 2026-12-10 the planner
# caught the left arm coming home from (60, 81, 60) with its shoulder and
# wrist already back and its elbow still bent in, the tool swung 20 mm
# past the center line toward the other arm. Two kinds of step:
#   - in joint space, every joint in proportion, at most JOINT_STEP_RAD:
#     the folded arm unfolds evenly. Out of the hanging pose this is the
#     only way: the chain hangs fully stretched, and bringing the tip a few
#     millimeters toward the shoulder folds it by tenths of a radian (a
#     singularity), which a straight line in space cannot step through;
#   - along a straight line in space every ROUTE_STEP_MM, the previous
#     step seeding the IK: where the path itself matters (over the box,
#     down onto the paper).
# Every step is checked at 50 Hz both ways: the unwind walks them back.
ROUTE_STEP_MM = 5.0
ROUTE_MAX_STEP_RAD = 0.35
JOINT_STEP_RAD = 0.05


class _Route:
    """Straight lines in space for one arm, as poses, each step seeded by the last."""

    def __init__(self, side: str, dims: dict[str, float], phi_rad: float, lean_deg: float,
                 margin: float, pen_mm: float = 0.0, **checks) -> None:
        self.side, self.dims, self.phi, self.lean = side, dims, phi_rad, lean_deg
        self.margin, self.pen, self.checks = margin, pen_mm, checks
        self.last = _q4(side, arm_home(side))

    def solve(self, p_mm: tuple[float, float, float]) -> dict[str, float]:
        # The fingertip target that puts the pen tip at p_mm: the pen runs
        # along the tool, whose direction depends on the solution, so a few
        # rounds settle it (the tool turns little between them).
        # The tool's lean is chosen once, on the first round, and then held:
        # left free, it can flip from one side to the other between rounds.
        tip, phi, scan = p_mm, self.phi, self.lean
        for _ in range(8):
            pose = solve_pose(tuple(v / 1000.0 for v in tip), self.side, self.dims,
                              phi_tool=phi, margin=self.margin, near=self.last,
                              tool_scan_deg=scan, **self.checks)
            if pose is None:
                raise ValueError('unreachable or unsafe at '
                                 f'({p_mm[0]:.1f}, {p_mm[1]:.1f}, {p_mm[2]:.1f}) mm')
            if self.pen == 0.0:
                return pose
            q = _q4(self.side, pose)
            phi, scan = q[1] + q[2] + q[3], 0.0
            pen, _ = pen_tip_mm(q, self.side, self.dims, self.pen)
            miss = [a - b for a, b in zip(p_mm, pen)]
            if math.sqrt(sum(m * m for m in miss)) < 0.05:
                return pose
            tip = tuple(t + m for t, m in zip(tip, miss))
        raise ValueError(f'the pen tip does not settle at {p_mm} mm')

    def line(self, p0, p1) -> list[dict[str, float]]:
        """A straight line in space from p0 to p1 (mm), as poses."""
        n = max(1, int(math.ceil(math.dist(p0, p1) / ROUTE_STEP_MM)))
        out = []
        for i in range(1, n + 1):
            pose = self.solve(tuple(a + (b - a) * i / n for a, b in zip(p0, p1)))
            self.last = _q4(self.side, pose)
            out.append(pose)
        return out

    def joints_to(self, p_mm) -> list[dict[str, float]]:
        """From the last pose to the one that reaches p_mm, every joint in
        proportion, JOINT_STEP_RAD at most per step."""
        end = self.solve(p_mm)
        q0, q1 = self.last, _q4(self.side, end)
        n = max(1, int(math.ceil(max(abs(b - a) for a, b in zip(q0, q1)) / JOINT_STEP_RAD)))
        out = []
        for i in range(1, n + 1):
            pose = dict(end)
            for joint, a, b in zip(JOINTS, q0, q1):
                pose[f'{self.side}_arm_{joint}_joint'] = a + (b - a) * i / n
            out.append(pose)
        self.last = q1
        return out


def _check_moves(moves, side: str, dims: dict[str, float], checks: dict,
                 pose_fault=None) -> None:
    """Every move as the runner plays it and as the unwind plays it back:
    no joint jumps more than ROUTE_MAX_STEP_RAD, every 50 Hz tick passes
    the arm's checks and, if given, pose_fault(q, target)."""
    for label, a, b, target in moves:
        jump = max(abs(u - v) for u, v in zip(a, b))
        if jump > ROUTE_MAX_STEP_RAD:
            raise ValueError(f'{label}: a joint jumps {jump:.2f} rad in one step (IK branch change)')
        for direction, q0, q1 in (('', a, b), (' (backwards)', b, a)):
            fault = check_trajectory_safety(q0, q1, side, dims, **checks)
            if fault is None and pose_fault is not None:
                for tick, q in enumerate(_ticks(q0, q1, side), start=1):
                    fault = pose_fault(q, target)
                    if fault is not None:
                        fault = f'tick {tick} ({tick / 50.0:.2f} s): {fault}'
                        break
            if fault is not None:
                raise ValueError(f'unsafe move, {label}{direction}: {fault}')


def plan_trials(side: str, points_mm: list[tuple[float, ...]],
                dims: dict[str, float] | None = None,
                phi_deg: float = 0.0,
                margin: float = 0.1,
                min_z_mm: float = MIN_Z_MM,
                max_torque_kgcm: float = MAX_JOINT_TORQUE_KGCM,
                min_elbow_rad: float = ELBOW_CURL_FLOOR_RAD,
                lean_deg: float = TOUCH_LEAN_DEG) -> list[TrialPlan]:
    """Solve every point and the straight route to it, then verify every
    step at 50 Hz both ways (the unwind walks the routes backwards)."""
    if not points_mm:
        raise ValueError('at least one target point is required')
    if not math.isfinite(phi_deg):
        raise ValueError('tilt must be finite')
    if dims is None:
        dims = load_dimensions()
    phi_rad = math.radians(phi_deg)
    checks = dict(min_z_m=min_z_mm / 1000.0, max_torque_kgcm=max_torque_kgcm,
                  min_elbow_rad=min_elbow_rad)
    targets: list[tuple[int, tuple[float, float, float]]] = []
    bad: list[str] = []
    for idx, point in enumerate(points_mm, start=1):
        if not all(math.isfinite(v) for v in point):
            bad.append(f'{point}: non-finite coordinate')
            continue
        x_mm, y_mm, z_mm = point_3d(point, side, dims)
        label = f'({x_mm:g}, {y_mm:g}, {z_mm:g})'
        if z_mm < min_z_mm:
            bad.append(f'{label}: below {min_z_mm:g} mm safety floor')
            continue
        if solve_pose((x_mm / 1000.0, y_mm / 1000.0, z_mm / 1000.0), side, dims,
                      phi_tool=phi_rad, margin=margin, tool_scan_deg=lean_deg, **checks) is None:
            bad.append(f'{label}: unreachable or unsafe')
            continue
        targets.append((idx, (x_mm, y_mm, z_mm)))
    if bad:
        raise ValueError(f'unsafe or unreachable point(s) for the {side} arm: ' + '; '.join(bad))

    router = _Route(side, dims, phi_rad, lean_deg, margin, **checks)
    trials: list[TrialPlan] = []
    moves = []
    prev_q = router.last
    for idx, target in targets:
        label = f'trial {idx} ({target[0]:g}, {target[1]:g}, {target[2]:g})'
        try:
            route = router.joints_to(target)
        except ValueError as exc:
            raise ValueError(f'no safe route to {label}: {exc}') from None
        for k, pose in enumerate(route, start=1):
            q = _q4(side, pose)
            moves.append((f'{label}, step {k}/{len(route)}', prev_q, q, None))
            prev_q = q
        trials.append(TrialPlan(idx, *target, math.degrees(sum(prev_q[1:])), tuple(route)))
    _check_moves(moves, side, dims, checks)
    return trials


def _parse_measurement(text: str) -> tuple[float, float | None, float] | str | None:
    """'x z' or 'x y z' in mm, as (x, y or None, z)."""
    s = text.strip().lower()
    if s in ('q', 'quit'):
        return 'quit'
    if s in ('s', 'skip'):
        return 'skip'
    parts = s.replace(',', ' ').split()
    if len(parts) not in (2, 3):
        return None
    try:
        values = [float(v) for v in parts]
    except ValueError:
        return None
    if not all(math.isfinite(v) for v in values):
        return None
    if len(values) == 2:
        return values[0], None, values[1]
    return values[0], values[1], values[2]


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


# ---------------------------------------------------------------- the camera
#
# Since 2026-12-10 the column camera measures, not a ruler. On the host,
# scripts/marker_pose.py --watch keeps its newest usable reading of the
# card on the gripper in CAMERA_LATEST (atomic replace, epoch seconds),
# with the fingertip once the card's offset was saved at the hang
# (--save-rest). jetson_driver.sh mounts the repo's .soma_cam here, read-only, in the
# driver's container, where this runs. Epoch seconds are the same in the
# container (UTC) and on the host (UTC-5): only the display differs.
CAMERA_LATEST = '/tmp/soma_cam/marker_latest.json'
# The watcher gives one reading every 3 to 4 s on the Jetson (1080p RGB,
# depth, pose and the depth referee): measured on the first camera touch
# test, 2026-12-10, where waiting for three readings in 8 s never ended.
CAMERA_FRESH_S = 10.0      # a reading older than this: the watcher is not running
CAMERA_SETTLE_S = 0.5      # only readings this long after the arm arrived
CAMERA_READINGS = 2        # averaged, once they agree within CAMERA_SPREAD_MM
CAMERA_SPREAD_MM = 2.0
CAMERA_TIMEOUT_S = 20.0


def read_camera(path: str = CAMERA_LATEST) -> dict | None:
    """The watcher's newest reading with a fingertip, or None."""
    try:
        with open(path) as f:
            d = json.load(f)
        tip = tuple(float(v) for v in d['tip_mm'])
        t = float(d['time'])
    except (OSError, ValueError, KeyError, TypeError):
        return None
    if len(tip) != 3 or not all(math.isfinite(v) for v in tip + (t,)):
        return None
    return {'time': t, 'tip': tip}


def camera_tip(read, sleep, clock, since: float,
               timeout_s: float = CAMERA_TIMEOUT_S) -> tuple[float, float, float] | None:
    """The fingertip the camera sees once the arm is still: the mean of
    CAMERA_READINGS readings taken after `since` + CAMERA_SETTLE_S that
    agree within CAMERA_SPREAD_MM, or None by the timeout."""
    seen: list[dict] = []
    end = clock() + timeout_s
    while clock() < end:
        r = read()
        if r and r['time'] > since + CAMERA_SETTLE_S and (not seen or r['time'] > seen[-1]['time']):
            seen.append(r)
            last = seen[-CAMERA_READINGS:]
            if len(last) == CAMERA_READINGS and max(
                    math.dist(a['tip'], b['tip']) for a in last for b in last) <= CAMERA_SPREAD_MM:
                return tuple(sum(x['tip'][i] for x in last) / len(last) for i in range(3))
        sleep(0.2)
    return None


def camera_is_live(read, clock) -> bool:
    r = read()
    return r is not None and clock() - r['time'] < CAMERA_FRESH_S


def _result(t: TrialPlan, side: str, rx: float, ry: float | None, rz: float) -> TrialResult:
    dx = rx - t.x_mm
    dy = None if ry is None else ry - t.y_mm
    dz = rz - t.z_mm
    return TrialResult(trial=t.index, side=side, requested_x_mm=t.x_mm, requested_y_mm=t.y_mm,
                       requested_z_mm=t.z_mm, phi_deg=t.phi_deg, reached_x_mm=rx,
                       reached_y_mm=ry, reached_z_mm=rz, dx_mm=dx, dy_mm=dy, dz_mm=dz,
                       error_mm=math.sqrt(dx * dx + dz * dz + (dy or 0.0) ** 2))


def _say_error(r: TrialResult, out) -> None:
    dy_txt = 'not measured' if r.dy_mm is None else f'{r.dy_mm:+.2f}'
    out(f'  error: {r.error_mm:.2f} mm (dx={r.dx_mm:+.2f}, dy={dy_txt}, dz={r.dz_mm:+.2f})')


def run_trials(trials: list[TrialPlan], side: str, publish, sleep, ask, out,
               dwell: float | None = None, camera=None) -> list[TrialResult]:
    """Step through planned trials, recording measured positions safely.

    camera: None, or a callable returning the fingertip (x, y, z) mm the
    camera sees now that the arm stands still (or None); with it no
    measurement is typed unless the camera fails to give one."""
    home = arm_home(side)
    walked: list[dict[str, float]] = [home]
    results: list[TrialResult] = []
    total = len(trials)
    try:
        for t in trials:
            ans = ask(f'[{t.index}/{total}] {side} -> ({t.x_mm:+.1f}, {t.y_mm:+.1f}, {t.z_mm:+.1f}) mm '
                      f'(tool {t.phi_deg:+.0f} deg in its plane). ENTER to move, q to abort: ')
            if ans.strip().lower() in ('q', 'quit'):
                break
            for k, pose in enumerate(t.route, start=1):
                arrive = k == len(t.route)
                wait = dwell if dwell is not None else max(
                    1.0 if arrive else 0.3,
                    settle_time_s(pose, walked[-1]) + (0.3 if arrive else 0.05))
                # Record before publishing so an interrupt during publish/sleep
                # still triggers a full unwind back to home.
                walked.append(pose)
                publish(pose)
                sleep(wait)

            seen = camera() if camera is not None else None
            if seen is not None:
                r = _result(t, side, *seen)
                results.append(r)
                out(f'  camera: fingertip at ({seen[0]:+.1f}, {seen[1]:+.1f}, {seen[2]:+.1f}) mm')
                _say_error(r, out)
                continue
            if camera is not None:
                out('  the camera gave no steady fingertip: type it, or s to skip')
            while True:
                raw = ask('  measured (x z, or x y z, in mm), s to skip, q to abort: ')
                parsed = _parse_measurement(raw)
                if parsed == 'quit':
                    return results
                if parsed == 'skip':
                    break
                if parsed is not None:
                    r = _result(t, side, *parsed)
                    results.append(r)
                    _say_error(r, out)
                    break
                out('  enter two or three finite numbers in mm (e.g. 61.5 59.0, or 61.5 80.0 59.0), s, or q')
    except (EOFError, KeyboardInterrupt):
        out('\ninterrupted, returning arm home...')
        raise
    finally:
        _unwind_home(home, walked, publish, sleep, out, dwell)
    return results


def results_dir() -> Path:
    """The repo's calibration folder. In the driver's container the working
    directory is not the repo, and a CSV written there died with the
    container (2026-12-10)."""
    repo = Path(__file__).resolve().parents[2]
    return (repo if (repo / 'calibration').is_dir() else Path.cwd()) / 'calibration'


def write_csv(path: Path, results: list[TrialResult]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow([
            'trial', 'side', 'requested_x_mm', 'requested_y_mm', 'requested_z_mm', 'phi_deg',
            'reached_x_mm', 'reached_y_mm', 'reached_z_mm', 'dx_mm', 'dy_mm', 'dz_mm', 'error_mm',
        ])

        def opt(v):
            return '' if v is None else f'{v:.2f}'

        for r in results:
            w.writerow([
                r.trial, r.side, f'{r.requested_x_mm:.2f}', f'{r.requested_y_mm:.2f}',
                f'{r.requested_z_mm:.2f}', f'{r.phi_deg:.2f}', f'{r.reached_x_mm:.2f}',
                opt(r.reached_y_mm), f'{r.reached_z_mm:.2f}', f'{r.dx_mm:.2f}', opt(r.dy_mm),
                f'{r.dz_mm:.2f}', f'{r.error_mm:.2f}',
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
    by_target: dict[tuple[float, float, float], list[TrialResult]] = {}
    for r in results:
        by_target.setdefault((r.requested_x_mm, r.requested_y_mm, r.requested_z_mm), []).append(r)
    repeats = []

    def gap(a, b):
        dy = 0.0 if a.reached_y_mm is None or b.reached_y_mm is None else a.reached_y_mm - b.reached_y_mm
        return math.sqrt((a.reached_x_mm - b.reached_x_mm) ** 2 + dy * dy
                         + (a.reached_z_mm - b.reached_z_mm) ** 2)

    for (tx, ty, tz), group in by_target.items():
        if len(group) < 2:
            continue
        spread = max(gap(a, b) for i, a in enumerate(group) for b in group[i + 1:])
        repeats.append(f'({tx:g}, {ty:g}, {tz:g}) mm: {spread:.2f} mm ({len(group)} trials)')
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


DAB_STEP_MM = ROUTE_STEP_MM
DAB_MAX_STEP_RAD = ROUTE_MAX_STEP_RAD


@dataclass(frozen=True)
class DabPlan:
    index: int
    x_mm: float
    y_mm: float
    surface_z_mm: float
    approach: tuple[dict[str, float], ...]     # straight-line steps, the last one is the hover
    descent: tuple[dict[str, float], ...]      # straight down in steps, the last one is the touch

    @property
    def touch(self) -> dict[str, float]:
        return self.descent[-1]

    @property
    def hover(self) -> dict[str, float]:
        return self.approach[-1]


def pen_tip_mm(q: tuple[float, float, float, float], side: str, dims: dict[str, float],
               pen_mm: float) -> tuple[tuple[float, float, float], list[tuple[float, float, float]]]:
    """The marking point, pen_mm past the fingertip along the tool, in mm,
    and every joint point of the chain, in meters."""
    pts, tool = fk(q, side, dims)
    p = pen_mm / 1000.0
    return tuple((t + p * u) * 1000.0 for t, u in zip(pts[-1], tool)), pts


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


def dab_pose_fault(q, side: str, dims, pen_mm: float, surface_z_mm: float, box_near_x_mm: float,
                   target_mm: tuple[float, float] | None = None) -> str | None:
    """The box and the pen against one pose, or None. target_mm is None
    while travelling, the dab's (x, y) while going down and up. The box is
    taken as spanning every y: only x and z decide."""
    (px, py, pz), pts = pen_tip_mm(q, side, dims, pen_mm)
    if pz < MIN_CLEARANCE_Z_M * 1000.0 - 1e-6:
        return f'pen tip {pz:.1f} mm above the plate, under the {MIN_CLEARANCE_Z_M * 1000:.0f} mm floor'
    near = box_near_x_mm - DAB_BOX_MARGIN_X_MM
    body = [('wrist', pts[3]), ('fingertip', pts[4])]
    if target_mm is None:
        points = [('pen tip', (px / 1000.0, py / 1000.0, pz / 1000.0))] + body
        floor = surface_z_mm + DAB_BOX_CLEAR_MM
    else:
        stray = math.hypot(px - target_mm[0], py - target_mm[1])
        if stray > DAB_TARGET_TOL_X_MM:
            return (f'pen tip ({px:.1f}, {py:.1f}) mm strays {stray:.1f} mm from the target '
                    f'({target_mm[0]:g}, {target_mm[1]:g}) on the way down')
        if pz < surface_z_mm - DAB_PRESS_MM - 0.5:
            return f'pen tip {pz:.1f} mm, deeper than {DAB_PRESS_MM:g} mm into the surface'
        points = body if pen_mm > 0 else []
        floor = surface_z_mm + 1.0
    for label, (x, _, z) in points:
        if x * 1000.0 >= near and z * 1000.0 < floor - 1e-6:
            return f'{label} at ({x * 1000:.1f}, {z * 1000:.1f}) mm inside the box zone'
    return None


def plan_dabs(side: str, xs_mm: list[float], surface_z_mm: float, pen_mm: float,
              box_near_x_mm: float, dims: dict[str, float] | None = None,
              phi_deg: float = 0.0, hover_mm: float = DAB_HOVER_MM,
              press_mm: float = DAB_PRESS_MM, margin: float = 0.1,
              y_mm: float | None = None, lean_deg: float = TOUCH_LEAN_DEG) -> list[DabPlan]:
    """The route of every dab, as straight lines in 5 mm steps, every move verified.

    A single joint-space move from home to over the box swings the tip
    forward before it rises (minimum-jerk per joint, each with its own
    duration), straight into the box's edge. So the route is drawn in
    space instead: straight up from the hanging tip to hover height,
    across over the box to each target (on the arm's lane unless y_mm is
    given), down to dab and back up. Each step is solved by IK and stays
    under DAB_MAX_STEP_RAD per joint, and every step is checked both ways
    at 50 Hz: the unwind walks it backwards.
    """
    values = [surface_z_mm, pen_mm, box_near_x_mm, phi_deg, hover_mm, press_mm, *xs_mm]
    if y_mm is not None:
        values.append(y_mm)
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
    y_dot = lane_y(side, dims) * 1000.0 if y_mm is None else y_mm

    router = _Route(side, dims, phi, lean_deg, margin, pen_mm=pen_mm)
    line = router.line
    home_pose = arm_home(side)
    (hx, hy, hz), _ = pen_tip_mm(_q4(side, home_pose), side, dims, pen_mm)
    hover_z = surface_z_mm + hover_mm
    # Out of the hanging pose in joint space to hover height just short of
    # the box zone, then across in a straight line, then straight down.
    edge_x = box_near_x_mm - DAB_BOX_MARGIN_X_MM
    plans = []
    here = None
    for idx, x in enumerate(xs_mm, start=1):
        over = (x, y_dot, hover_z)
        if here is None:
            if edge_x > hx:
                route = router.joints_to((edge_x, y_dot, hover_z))
                route += line((edge_x, y_dot, hover_z), over)
            else:
                route = router.joints_to(over)
        else:
            route = line(here, over)
        descent = line(over, (x, y_dot, surface_z_mm - press_mm))
        router.last = _q4(side, route[-1])        # the arm climbs back to the hover
        plans.append(DabPlan(idx, x, y_dot, surface_z_mm, tuple(route), tuple(descent)))
        here = over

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
            moves.append((f'dab {t.index}', down, q, (t.x_mm, t.y_mm)))
            down = q
    _check_moves(moves, side, dims, {},
                 lambda q, target: dab_pose_fault(q, side, dims, pen_mm, surface_z_mm,
                                                  box_near_x_mm, target))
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
            ans = ask(f'[{t.index}/{total}] {side}: hover over x {t.x_mm:+.1f}, y {t.y_mm:+.1f} mm. '
                      f'ENTER to move, q to abort: ')
            if ans.strip().lower() in ('q', 'quit'):
                break
            for k, pose in enumerate(t.approach, start=1):
                if step:
                    (x, y, z), _ = pen_tip_mm(_q4(side, pose), side, dims, pen_mm)
                    q = _q4(side, pose)
                    a = ask(f'  step {k}/{len(t.approach)}: the model puts the tip at x {x:.0f}, '
                            f'y {y:.0f}, z {z:.0f} mm (joints {", ".join(f"{v:+.2f}" for v in q)}). '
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
