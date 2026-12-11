#!/usr/bin/env python3
"""Where is the gripper? The column camera alone answers, from an ArUco on it.

Run on the Jetson host with its system Python, outside the driver's
container. It only reads the camera: no driver, no gate, no servo. Stop
scripts/aim_view.py first (one process per camera).

    python3 scripts/marker_pose.py --marker-id 7                       # where is the marker
    python3 scripts/marker_pose.py --marker-id 7 --above-tip 103 --tip-back 55   # and the fingertip

The marker (2026-12-09): one face cut from the 10 cm ArUco cube of the
Alpha 1S project, DICT_4X4_50, a 70 mm black square (the size the camera
confirmed on the cube: 0.82 px of corner residual at 70 mm, 2.86 at 72),
on flat card, horizontal and face up on top of the gripper. Its four
corners give its full pose by solvePnP through the factory lens model;
the deck calibration (calibration/deck_*.json) carries it into the robot
frame. x and y come from where it is seen, z from how big it is seen: a
1 % error in the marker's size is about 1 % of the 750 mm to the camera,
some 7 mm of z, so the size is the one number to get right.

--above-tip is the distance from the closed fingertips up to the marker's
face, along the tool. The marker's own tilt says which way "down the
tool" is, so a gripper that leans does not drag the tip estimate with it.

Each reading is appended to marker_poses.csv in the repo's .soma_cam
folder (not /tmp: a reboot wiped the rest reference on 2026-12-11).

The fingertip, camera only (2026-12-10): with the arm hanging, save the
card's offset once, from where the model anchors the hanging tip (plumb
x, the lane, the ruler's z), e.g. for the left arm

    python3 scripts/marker_pose.py --marker-id 7 --save-rest 23,81,40

and every later reading carries the fingertip too. The watch also keeps
its newest usable reading in LATEST (replaced atomically, epoch time),
which the touch test reads to measure each point by itself: no ruler.
Save the rest again whenever the card is moved or re-stuck.

The pure helpers sit at module level without numpy or OpenCV imports at
the top, so the tests import this file anywhere.
"""
import argparse
import csv
import glob
import json
import math
import os
import sys
import time
import warnings

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LIVE = os.path.join(REPO, '.soma_cam')             # survives a reboot, git ignores it
LOG = os.path.join(LIVE, 'marker_poses.csv')       # since 2026-12-10: rotation and depth columns
REST = os.path.join(LIVE, 'marker_rest.json')
LATEST = os.path.join(LIVE, 'marker_latest.json')  # read by the touch test (jetson_driver.sh mounts it)


# ---------------------------------------------------------------- pure

def marker_object_points(side_mm):
    """The marker's corners in its own frame, in ArUco's order (top left,
    top right, bottom right, bottom left), z out of the face."""
    if not side_mm > 0:
        raise ValueError('the marker side must be positive')
    h = side_mm / 2.0
    return [(-h, h, 0.0), (h, h, 0.0), (h, -h, 0.0), (-h, -h, 0.0)]


def tip_below(center, normal_up, above_tip_mm, back_mm=0.0, left_mm=0.0):
    """The fingertip from the marker's center and face normal.

    The marker cannot sit on the tool axis (the arm itself is above the
    gripper), so it rides on a card off to one side. The offset is three
    lengths on one rigid part, measured once with the tool vertical: the
    tip is above_tip_mm below the marker's face, back_mm toward the robot
    (-x) and left_mm toward +y from the marker's center. When the tool
    leans, that vector leans with it: it turns by the rotation that takes
    the vertical to the marker's normal. Turns about the vertical (wrist
    roll) are not followed; the touch test keeps the roll fixed.
    """
    n = math.sqrt(sum(v * v for v in normal_up))
    if n < 1e-9:
        raise ValueError('degenerate normal')
    nx, ny, nz = (v / n for v in normal_up)
    vx, vy, vz = -back_mm, left_mm, -above_tip_mm
    s = math.hypot(nx, ny)                       # sin of the lean, axis k = z x n / s
    if s < 1e-12:
        rx, ry, rz = vx, vy, vz
    else:
        kx, ky, c = -ny / s, nx / s, nz
        kv = kx * vx + ky * vy                   # k . v (k has no z)
        cx, cy, cz = ky * vz, -kx * vz, kx * vy - ky * vx   # k x v
        rx = vx * c + cx * s + kx * kv * (1 - c)
        ry = vy * c + cy * s + ky * kv * (1 - c)
        rz = vz * c + cz * s
    return (center[0] + rx, center[1] + ry, center[2] + rz)


def tilt_components_deg(normal_up):
    """How far the face normal leans from the vertical: (forward, left),
    degrees, positive when the top of the tool leans toward +x or +y."""
    nx, ny, nz = normal_up
    if nz <= 0:
        raise ValueError('the marker faces down: it cannot be seen from above')
    return math.degrees(math.atan2(nx, nz)), math.degrees(math.atan2(ny, nz))


def offset_in_marker(r_rest, c_rest, tip_rest):
    """The fingertip in the marker's own frame, from one pose where both are
    known: d = R_rest^T (tip_rest - c_rest). Rigid, so it holds at every pose."""
    v = [t - c for t, c in zip(tip_rest, c_rest)]
    return tuple(sum(r_rest[i][j] * v[i] for i in range(3)) for j in range(3))


def tip_from_offset(r_now, c_now, d):
    """The fingertip at a new pose: c_now + R_now d."""
    return tuple(c_now[i] + sum(r_now[i][j] * d[j] for j in range(3)) for i in range(3))


def parse_rest(text, center):
    """--save-rest 'X,Y,Z' (mm), or the older 'X,Z' with y taken from the
    card, into the fingertip at rest."""
    vals = [float(v) for v in text.split(',')]
    if len(vals) == 2:
        vals = [vals[0], center[1], vals[1]]
    if len(vals) != 3 or not all(math.isfinite(v) for v in vals):
        raise ValueError('--save-rest takes X,Y,Z (or X,Z) in mm, e.g. 23,81,40')
    return tuple(vals)


def latest_record(epoch, marker_id, center, rot, tip, reproj):
    """What LATEST holds: the newest usable reading, for other processes."""
    return {'time': epoch, 'id': marker_id, 'center_mm': list(center),
            'rotvec': list(rotvec(rot)), 'tip_mm': list(tip) if tip else None,
            'reproj_px': reproj}


def write_latest(record, path=None) -> None:
    """Replace LATEST atomically: a reader never sees half a file."""
    path = path or LATEST
    os.makedirs(os.path.dirname(path), exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        json.dump(record, f)
    os.replace(tmp, path)


def rest_offset(marker_id, path=None):
    """The fingertip in the marker frame saved by --save-rest, and when, or
    (None, None) if there is none for this marker."""
    try:
        with open(path or REST) as f:
            rest = json.load(f)
    except (OSError, ValueError):
        return None, None
    if rest.get('marker_id') != marker_id:
        return None, None
    return tuple(rest['tip_in_marker_mm']), rest.get('time')


# ---------------------------------------------------------- camera side
#
# Depth, 2026-12-10. The OAK-D Lite's stereo (OV7251 pair, 75 mm apart,
# about 440 px of focal length at 480P) gives Z = f B / disparity, so a
# disparity error of 1/8 px (3-bit subpixel) is about 3 mm at 0.9 m in
# the ideal case; Luxonis measures under 2 % below 3 m, so 5 to 18 mm here.
# The marker's own size gives its distance to about 1 mm, so depth is not
# the measurement: it is the referee. A square seen from one camera has
# two poses that fit its corners (IPPE's two solutions, a flip about the
# line of sight), and the wrong one was picked on 2026-12-10 at 1.2 to
# 1.9 px with the card 20 deg off. The depth points on the card give its
# plane on their own; the solution whose face agrees with that plane wins.

def depth_plane(corners_px, depth, lens, shrink=0.8, most=1500):
    """The card's plane from the depth inside its corners, camera frame:
    (unit normal toward the camera, centroid mm, rms mm, points) or None."""
    import cv2
    import numpy as np
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from deck_calibrate import normalized_upright
    poly = np.array(corners_px, dtype=np.float64)
    c = poly.mean(axis=0)
    mask = np.zeros(depth.shape[:2], np.uint8)
    cv2.fillPoly(mask, [np.round(c + shrink * (poly - c)).astype(np.int32)], 1)
    vs, us = np.nonzero((mask > 0) & (depth > 0))
    if len(us) < 50:
        return None
    k = max(1, len(us) // most)
    us, vs = us[::k], vs[::k]
    z = depth[vs, us].astype(np.float64)
    rays = np.array(normalized_upright(list(zip(us.tolist(), vs.tolist())), lens), dtype=np.float64)
    pts = np.column_stack([rays[:, 0] * z, rays[:, 1] * z, z])
    keep = np.ones(len(pts), bool)
    for _ in range(3):                           # refit without the outliers
        m = pts[keep].mean(axis=0)
        _, _, vt = np.linalg.svd(pts[keep] - m)
        n = vt[2]
        dist = (pts - m) @ n
        rms = float(np.sqrt(np.mean(dist[keep] ** 2)))
        keep = np.abs(dist) < max(3.0 * rms, 2.0)
    if n[2] > 0:                                 # toward the camera: -z in the camera frame
        n = -n
    return n, m, rms, int(keep.sum())


# The two poses of a square both fit its corners only when the card is seen
# nearly face on or small; otherwise the wrong one misses by pixels. Depth
# decides only between two that fit within this much of each other: on
# 2026-12-10 the depth inside the card was spoiled by the arm in the
# stereo pair's view when the shoulder and elbow swung it inward, and
# readings the corners alone settled (0.2 against 2.4 px) were thrown away.
AMBIGUOUS_PX = 0.6


def pick_solution(normals_cam, depth_normal):
    """Index of the pose whose face normal is closest to the depth plane's."""
    scores = [abs(sum(a * b for a, b in zip(n, depth_normal))) for n in normals_cam]
    return max(range(len(scores)), key=scores.__getitem__)


def marker_in_robot(corners_px, side_mm, cal, lens, depth=None):
    """(center, normal_up, reprojection px, rotation, extra) of one marker,
    robot frame. rotation is the 3x3 matrix whose columns are the marker's
    axes. extra: which of the two solutions was taken and why, and how far
    the depth plane sits from the marker's center along the line of sight."""
    import cv2
    import numpy as np
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from deck_calibrate import normalized_upright
    rays = np.array(normalized_upright(corners_px, lens), dtype=np.float64)
    obj = np.array(marker_object_points(side_mm), dtype=np.float64)
    n, rvs, tvs, _ = cv2.solvePnPGeneric(obj, rays, np.eye(3), None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not n:
        raise RuntimeError('solvePnP failed on the marker')
    sols = []
    for rv, tv in zip(rvs, tvs):
        proj, _ = cv2.projectPoints(obj, rv, tv, np.eye(3), None)
        err = lens[0][0] * float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - rays) ** 2, axis=1))))
        sols.append((cv2.Rodrigues(rv)[0], tv.ravel(), err))
    sols.sort(key=lambda s: s[2])
    pick, extra = 0, {'solution': 'lowest reprojection', 'depth_dz_mm': None, 'depth_angle_deg': None,
                      'ambiguous': False, 'other_reproj_px': sols[1][2] if len(sols) > 1 else None}
    ambiguous = len(sols) > 1 and sols[1][2] - sols[0][2] < AMBIGUOUS_PX
    plane = depth_plane(corners_px, depth, lens) if depth is not None else None
    if plane is not None:
        dn, dm, drms, dpts = plane
        if ambiguous:                            # the corners cannot tell: the depth does
            pick = pick_solution([s[0][:, 2] for s in sols], dn)
            extra['solution'] = f'depth plane ({dpts} points, rms {drms:.1f} mm), the corners fit both'
        rm, tv, _ = sols[pick]
        cos = abs(float(rm[:, 2] @ dn))
        ray = tv / np.linalg.norm(tv)            # line of sight to the marker's center
        along = float(dm @ dn) / float(ray @ dn) # where that line meets the depth plane
        extra.update(depth_dz_mm=along - float(np.linalg.norm(tv)),
                     depth_angle_deg=math.degrees(math.acos(min(1.0, cos))), ambiguous=ambiguous)
        extra['other_reproj_px'] = sols[1 - pick][2] if len(sols) > 1 else None
    elif ambiguous:
        extra.update(solution='lowest reprojection, the corners fit both and no depth', ambiguous=True)
    rm, tv, reproj = sols[pick]
    r = np.array(cal['pose']['R'])
    t = np.array(cal['pose']['t_mm'])
    center = r.T @ (tv - t)                      # camera frame back to the robot frame
    normal = r.T @ rm[:, 2]                      # ArUco z points out of the face, at the camera
    if normal[2] < 0:
        normal = -normal
    rot = (r.T @ rm).tolist()
    return tuple(float(v) for v in center), tuple(float(v) for v in normal), reproj, rot, extra


class Rig:
    """The OAK opened once: the 1080p RGB the calibration was made on, plus
    stereo depth aligned to it (subpixel, left-right check, HIGH_ACCURACY).
    One process per camera: stop aim_view and the rest first."""

    def __init__(self, depth: bool = True, fps: int = 10) -> None:
        import cv2
        import depthai as dai
        self.cv2, self.depth_on = cv2, depth
        p = dai.Pipeline()
        rgb = p.create(dai.node.ColorCamera)
        rgb.setBoardSocket(dai.CameraBoardSocket.CAM_A)
        rgb.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
        rgb.setFps(fps)
        outs = [('rgb', rgb.isp)]
        if depth:
            left, right = p.create(dai.node.MonoCamera), p.create(dai.node.MonoCamera)
            for mono, socket in ((left, dai.CameraBoardSocket.CAM_B), (right, dai.CameraBoardSocket.CAM_C)):
                mono.setResolution(dai.MonoCameraProperties.SensorResolution.THE_480_P)
                mono.setBoardSocket(socket)
                mono.setFps(fps)
            stereo = p.create(dai.node.StereoDepth)
            stereo.setDefaultProfilePreset(dai.node.StereoDepth.PresetMode.HIGH_DETAIL)
            stereo.setLeftRightCheck(True)
            stereo.setSubpixel(True)
            stereo.setSubpixelFractionalBits(5)
            stereo.setDepthAlign(dai.CameraBoardSocket.CAM_A)
            left.out.link(stereo.left)
            right.out.link(stereo.right)
            outs.append(('depth', stereo.depth))
        for name, out in outs:
            x = p.create(dai.node.XLinkOut)
            x.setStreamName(name)
            out.link(x.input)
        self.device = dai.Device(p)
        self.q = {name: self.device.getOutputQueue(name, 4, False) for name, _ in outs}
        time.sleep(1.5)                          # auto exposure settles

    def read(self, seconds: float = 0.5):
        """(upright RGB median, upright depth median in mm or None) of fresh frames."""
        import numpy as np
        cv2 = self.cv2
        for q in self.q.values():                # drop stale frames
            while q.tryGet() is not None:
                pass
        got = {name: [] for name in self.q}
        end = time.time() + seconds
        while time.time() < end or any(len(v) < 3 for v in got.values()):
            if time.time() > end + 5.0:
                raise RuntimeError(f'no frames for 5 s: {[(k, len(v)) for k, v in got.items()]}')
            for name, q in self.q.items():
                m = q.tryGet()
                if m is not None:
                    got[name].append(m.getCvFrame() if name == 'rgb' else m.getFrame())
            time.sleep(0.005)
        turn = cv2.ROTATE_90_COUNTERCLOCKWISE
        rgb = cv2.rotate(np.median(np.stack(got['rgb'][-5:]), axis=0).astype(np.uint8), turn)
        if not self.depth_on:
            return rgb, None
        stack = np.stack(got['depth'][-5:]).astype(np.float32)
        stack[stack == 0] = np.nan                # invalid pixels do not vote
        with warnings.catch_warnings():          # pixels never valid stay 0
            warnings.simplefilter('ignore', RuntimeWarning)
            depth = np.nan_to_num(np.nanmedian(stack, axis=0), nan=0.0)
        raw_h, raw_w = rgb.shape[1], rgb.shape[0]  # the RGB before the turn
        if depth.shape != (raw_h, raw_w):
            depth = cv2.resize(depth, (raw_w, raw_h), interpolation=cv2.INTER_NEAREST)
        return rgb, cv2.rotate(depth, turn)

    def close(self) -> None:
        self.device.close()


def depth_on_wood(cal, lens, depth):
    """Depth against the calibrated wood plane at the calibration's own dot
    pixels: [(deck x, deck y, predicted Z, measured Z)], mm, camera frame."""
    import numpy as np
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from deck_calibrate import normalized_upright
    r, t = np.array(cal['pose']['R']), np.array(cal['pose']['t_mm'])
    wood = -float(cal['inputs']['plate'])         # the wood, under the plate top
    out = []
    for dot in cal['dots']:
        u, v = dot['px']
        ray = np.array([*normalized_upright([(u, v)], lens)[0], 1.0])
        # the ray in the robot frame: p = r.T (s ray - t), and p_z = wood
        a, b = r.T @ ray, r.T @ t
        s = (wood + b[2]) / a[2]
        win = depth[int(v) - 4:int(v) + 5, int(u) - 4:int(u) + 5]
        good = win[win > 0]
        if good.size:
            out.append((dot['deck_mm'][0], dot['deck_mm'][1], float(s), float(np.median(good))))
    return out


# 2026-12-10: still readings of the same card came out at 0.17 to 0.25 px
# and z about 150 mm, or at 1.15 to 1.50 px, 20 deg of tilt and z 90 mm
# lower: the planar marker's two pose solutions, the wrong one chosen.
MAX_WATCH_REPROJ_PX = 0.8


def steady_new_pose(prev, now, last_logged, moved: bool = False,
                    still_mm: float = 1.5, new_mm: float = 5.0) -> bool:
    """Watch mode: True when the marker held still between two readings
    (an arm that oscillates is not read) and either sits at a place not
    logged yet or has been away since the last line (a return to rest)."""
    if prev is None or math.dist(prev, now) > still_mm:
        return False
    return last_logged is None or moved or math.dist(last_logged, now) > new_mm


def rotvec(rot):
    """Rotation vector (axis times angle, rad) of a 3x3 rotation matrix."""
    tr = rot[0][0] + rot[1][1] + rot[2][2]
    ang = math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0)))
    v = (rot[2][1] - rot[1][2], rot[0][2] - rot[2][0], rot[1][0] - rot[0][1])
    s = math.sqrt(sum(a * a for a in v))
    if s < 1e-12:
        return (0.0, 0.0, 0.0)
    return tuple(a / s * ang for a in v)


def relative_turn(rot0, rot1):
    """(degrees, unit axis) of the turn taking pose 0 to pose 1, robot frame: R1 R0^T."""
    q = [[sum(rot1[i][k] * rot0[j][k] for k in range(3)) for j in range(3)] for i in range(3)]
    v = rotvec(q)
    a = math.sqrt(sum(c * c for c in v))
    return math.degrees(a), tuple(c / a for c in v) if a > 1e-12 else (0.0, 0.0, 0.0)


COLUMNS = ['time', 'id', 'x', 'y', 'z', 'rx', 'ry', 'rz', 'tilt_fwd_deg', 'tilt_left_deg',
           'tip_x', 'tip_y', 'tip_z', 'reproj_px', 'other_reproj_px', 'depth_dz_mm',
           'depth_angle_deg', 'calibration']


def log_row(marker_id, center, rot, fwd, left, tip, reproj, extra, path) -> None:
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    new = not os.path.exists(LOG)
    fmt = lambda v, f='.2f': '' if v is None else format(v, f)   # noqa: E731
    with open(LOG, 'a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(COLUMNS)
        w.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), marker_id,
                    *(f'{v:.2f}' for v in center), *(f'{v:.5f}' for v in rotvec(rot)),
                    f'{fwd:.2f}', f'{left:.2f}',
                    *((f'{v:.1f}' for v in tip) if tip else ('', '', '')),
                    f'{reproj:.2f}', fmt(extra.get('other_reproj_px')), fmt(extra.get('depth_dz_mm'), '.1f'),
                    fmt(extra.get('depth_angle_deg'), '.1f'), os.path.basename(path)])


# A reading is kept only if its corners fit (MAX_WATCH_REPROJ_PX) and, when
# depth saw the card, its face agrees with the depth plane within this.
MAX_DEPTH_ANGLE_DEG = 20.0


def usable(reproj, extra):
    """None if the reading can be trusted, else why not."""
    if reproj > MAX_WATCH_REPROJ_PX:
        return f'reprojection {reproj:.2f} px'
    a = extra.get('depth_angle_deg')
    if extra.get('ambiguous') and a is not None and a > MAX_DEPTH_ANGLE_DEG:
        return f'the corners fit two poses and neither agrees with the depth (face {a:.0f} deg off)'
    return None


ERRORS = os.path.join(LIVE, 'watch_errors.log')


def watch(args, cal, lens, path, open_rig, detect_markers) -> int:
    """Read the marker over and over; log it once each time it settles at a
    new place. Only Ctrl-C stops it: a failed reading is reported, written
    to ERRORS, and the camera is reopened (2026-12-10: the first watch of
    the session ended by itself after the yaw walk, its message lost)."""
    prev = last = first = first_rot = None
    moved = False
    n = 0
    d_rest, when = (None, None) if args.above_tip is not None else rest_offset(args.marker_id)
    rig = open_rig()
    print(f'watching marker {args.marker_id}: one line per new still pose, Ctrl-C to stop')
    if args.above_tip is not None:
        print(f'  fingertip: {args.above_tip:g} mm down the tool from the card')
    elif d_rest is not None:
        print(f'  fingertip: from the rest reference of {when}')
    else:
        print('  no fingertip: card only (save the rest at the hang: --save-rest X,Y,Z)')
    try:
        while True:
            try:
                frame, depth = rig.read(0.5)
            except Exception as exc:                # noqa: BLE001  the camera dropped: reopen it
                note_error('camera', exc)
                prev = None
                try:
                    rig.close()
                except Exception:                   # noqa: BLE001
                    pass
                time.sleep(2.0)
                rig = open_rig()
                continue
            now = time.strftime('%H:%M:%S')
            try:
                found = detect_markers(frame)
            except Exception as exc:                # noqa: BLE001
                note_error('detection', exc)
                continue
            if args.marker_id not in found:
                print(f'{now}   marker {args.marker_id} not in view', flush=True)
                prev = None
                continue
            try:
                center, normal, reproj, rot, extra = marker_in_robot(
                    found[args.marker_id], args.marker_mm, cal, lens, depth)
                why = usable(reproj, extra)
                if not why:
                    fwd, left = tilt_components_deg(normal)
            except Exception as exc:                # noqa: BLE001
                note_error('pose', exc)
                prev = None
                continue
            if why:
                print(f'{now}   reading discarded: {why}', flush=True)
                prev = None
                continue
            tip = None
            if args.above_tip is not None:
                tip = tip_below(center, normal, args.above_tip, args.tip_back, args.tip_left)
            elif d_rest is not None:
                tip = tip_from_offset(rot, center, d_rest)
            try:
                write_latest(latest_record(time.time(), args.marker_id, center, rot, tip, reproj))
            except OSError as exc:
                note_error('latest', exc)
            if last is not None and math.dist(last, center) > 5.0:
                moved = True
            if steady_new_pose(prev, center, last, moved):
                log_row(args.marker_id, center, rot, fwd, left, tip, reproj, extra, path)
                if first is None:
                    first, first_rot = center, rot
                d = [a - b for a, b in zip(center, first)]
                ang, axis = relative_turn(first_rot, rot)
                dz = extra.get('depth_dz_mm')
                print(f'{now} POSE {n}: x {center[0]:+.1f}  y {center[1]:+.1f}  z {center[2]:+.1f} mm  '
                      f'(from pose 0: dx {d[0]:+.1f}  dy {d[1]:+.1f}  dz {d[2]:+.1f}, '
                      f'turned {ang:.1f} deg about ({axis[0]:+.2f}, {axis[1]:+.2f}, {axis[2]:+.2f}))'
                      f'  reproj {reproj:.2f} px' + (f', depth {dz:+.0f} mm' if dz is not None else '')
                      + (f'\n{now}         fingertip x {tip[0]:+.1f}  y {tip[1]:+.1f}  z {tip[2]:+.1f} mm'
                         if tip else ''),
                      flush=True)
                last, n, moved = center, n + 1, False
            prev = center
    except KeyboardInterrupt:
        print(f'\n{n} pose(s) logged: {LOG}')
    finally:
        try:
            rig.close()
        except Exception:                           # noqa: BLE001
            pass
    return 0


def note_error(where, exc) -> None:
    """Print a failed reading and keep it in ERRORS with its traceback."""
    import traceback
    now = time.strftime('%H:%M:%S')
    print(f'{now}   {where} failed: {exc!r} (the watch goes on; details in {ERRORS})', flush=True)
    os.makedirs(os.path.dirname(ERRORS), exist_ok=True)
    with open(ERRORS, 'a') as f:
        f.write(f'--- {time.strftime("%Y-%m-%d %H:%M:%S")} {where}\n{traceback.format_exc()}\n')


def depth_check(cal, lens, rig) -> int:
    """How far the depth is from the wood the calibration knows, mm."""
    _, depth = rig.read(2.0)
    rows = depth_on_wood(cal, lens, depth)
    if not rows:
        print('no depth on the calibration dots: is the sheet area clear and lit?')
        return 1
    for x, y, p, m in rows:
        note = '  blocked: something stands on the wood here' if m - p < -BLOCKED_MM else ''
        print(f'  deck ({x:+6.1f}, {y:+6.1f}): plane says {p:6.1f} mm, depth reads {m:6.1f} ({m - p:+5.1f}){note}')
    clear = [(p, m) for _, _, p, m in rows if m - p >= -BLOCKED_MM]
    if not clear:
        return 1
    err = [m - p for p, m in clear]
    mean = sum(err) / len(err)
    sd = math.sqrt(sum((e - mean) ** 2 for e in err) / len(err))
    print(f'{len(clear)} clear points: depth minus plane {mean:+.1f} mm mean, {sd:.1f} mm spread '
          f'({100 * mean / (sum(p for p, _ in clear) / len(clear)):+.2f} % of the range)')
    return 0


BLOCKED_MM = 50.0     # depth this much nearer than the wood: the arm or a part is in the way


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--marker-id', type=int, default=None, help='the id printed under the marker')
    # 69.65: the size the camera itself gives the cut cube face (id 7) lying
    # flat on the wood, whose height it knows from the deck calibration
    # (2026-12-09). The ruler said 70 and z came out 5 mm low; z moves about
    # 1.5 mm per 0.1 mm of side, so the size is set by the camera, not a rule.
    ap.add_argument('--marker-mm', type=float, default=69.65, help='black square side, mm')
    ap.add_argument('--above-tip', type=float, default=None,
                    help='mm from the closed fingertips up to the marker face, along the tool')
    ap.add_argument('--tip-back', type=float, default=0.0,
                    help='mm from the marker center back toward the robot to the fingers, tool vertical')
    ap.add_argument('--tip-left', type=float, default=0.0,
                    help='mm from the marker center toward +y (robot left) to the fingers, tool vertical')
    ap.add_argument('--save-rest', default=None, metavar='X,Y,Z',
                    help='arm hanging: the fingertip now, mm (plumb x, the lane, the ruler z; '
                         'left arm 23,81,40); stores the tip in the marker frame for every later reading')
    ap.add_argument('--seconds', type=float, default=None, help='frames averaged over (default 1, 3 with --save-rest)')
    ap.add_argument('--calibration', default=None, help='default: the newest calibration/deck_*.json')
    ap.add_argument('--watch', action='store_true',
                    help='keep reading; log one line each time the marker settles at a new place')
    ap.add_argument('--no-depth', action='store_true', help='RGB only (no referee for the flip)')
    ap.add_argument('--depth-check', action='store_true',
                    help='no marker: the depth against the wood plane of the calibration')
    args = ap.parse_args(argv)
    if args.marker_id is None and not args.depth_check:
        ap.error('--marker-id is required (or --depth-check)')

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from deck_calibrate import detect_markers

    path = args.calibration or sorted(glob.glob(os.path.join(REPO, 'calibration', 'deck_*.json')))[-1]
    with open(path) as f:
        cal = json.load(f)
    lens = (tuple(cal['lens_raw_1080p']['fxfycxcy']), cal['lens_raw_1080p']['dist'])

    if args.watch:
        return watch(args, cal, lens, path, lambda: Rig(depth=not args.no_depth), detect_markers)
    rig = Rig(depth=not args.no_depth)
    try:
        if args.depth_check:
            return depth_check(cal, lens, rig)
        frame, depth = rig.read(args.seconds or (3.0 if args.save_rest else 1.0))
    finally:
        rig.close()
    found = detect_markers(frame)
    if args.marker_id not in found:
        print(f'marker {args.marker_id} not in view (seen: {sorted(found) or "none"})')
        return 1
    corners = found[args.marker_id]
    center, normal, reproj, rot, extra = marker_in_robot(corners, args.marker_mm, cal, lens, depth)
    fwd, left = tilt_components_deg(normal)
    side_px = sum(math.dist(corners[i], corners[(i + 1) % 4]) for i in range(4)) / 4.0
    print(f'marker {args.marker_id}: x {center[0]:+.1f}  y {center[1]:+.1f}  z {center[2]:+.1f} mm '
          f'(z over the plate; {side_px:.0f} px across, reprojection {reproj:.2f} px)')
    print(f'face tilt: {fwd:+.1f} deg forward, {left:+.1f} deg left')
    other = extra.get('other_reproj_px')
    print(f'pose chosen by: {extra["solution"]}'
          + (f'; the other solution fits at {other:.2f} px' if other is not None else ''))
    if extra.get('depth_dz_mm') is not None:
        print(f'depth: the card plane is {extra["depth_dz_mm"]:+.1f} mm from the marker along the line '
              f'of sight, faces {extra["depth_angle_deg"]:.1f} deg apart')
    why = usable(reproj, extra)
    if why:
        print(f'WARNING, do not trust this reading: {why}')
    tip = None
    if args.save_rest:
        rest_tip = parse_rest(args.save_rest, center)
        d = offset_in_marker(rot, center, rest_tip)
        os.makedirs(os.path.dirname(REST), exist_ok=True)
        with open(REST, 'w') as f:
            json.dump({'marker_id': args.marker_id, 'tip_in_marker_mm': d, 'rest_center_mm': center,
                       'rest_tip_mm': list(rest_tip), 'reproj_px': reproj,
                       'time': time.strftime('%Y-%m-%d %H:%M:%S')}, f, indent=1)
        print(f'rest saved: tip at ({rest_tip[0]:+.1f}, {rest_tip[1]:+.1f}, {rest_tip[2]:+.1f}); '
              f'in the marker frame ({d[0]:+.1f}, {d[1]:+.1f}, {d[2]:+.1f}) mm -> {REST}')
    elif args.above_tip is None and os.path.exists(REST):
        with open(REST) as f:
            rest = json.load(f)
        if rest['marker_id'] == args.marker_id:
            tip = tip_from_offset(rot, center, rest['tip_in_marker_mm'])
            print(f'fingertip (rest reference of {rest["time"]}): '
                  f'x {tip[0]:+.1f}  y {tip[1]:+.1f}  z {tip[2]:+.1f} mm')
            print(f'type into the touch test:  {tip[0]:.1f} {tip[1]:.1f} {tip[2]:.1f}')
    if args.above_tip is not None:
        tip = tip_below(center, normal, args.above_tip, args.tip_back, args.tip_left)
        print(f'fingertip: x {tip[0]:+.1f}  y {tip[1]:+.1f}  z {tip[2]:+.1f} mm')
        print(f'type into the touch test:  {tip[0]:.1f} {tip[1]:.1f} {tip[2]:.1f}')

    log_row(args.marker_id, center, rot, fwd, left, tip, reproj, extra, path)
    print(f'logged: {LOG}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
