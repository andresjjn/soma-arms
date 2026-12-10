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

Each reading is appended to /tmp/soma_cam/marker_pose.csv.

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

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG = '/tmp/soma_cam/marker_pose.csv'
REST = '/tmp/soma_cam/marker_rest.json'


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


# ---------------------------------------------------------- camera side

def marker_in_robot(corners_px, side_mm, cal, lens):
    """(center, normal_up, reprojection px, rotation) of one marker, robot frame.
    rotation is the 3x3 matrix whose columns are the marker's axes."""
    import cv2
    import numpy as np
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from deck_calibrate import normalized_upright
    rays = np.array(normalized_upright(corners_px, lens), dtype=np.float64)
    obj = np.array(marker_object_points(side_mm), dtype=np.float64)
    ok, rv, tv = cv2.solvePnP(obj, rays, np.eye(3), None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
    if not ok:
        raise RuntimeError('solvePnP failed on the marker')
    rm, _ = cv2.Rodrigues(rv)
    proj, _ = cv2.projectPoints(obj, rv, tv, np.eye(3), None)
    reproj = lens[0][0] * float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - rays) ** 2, axis=1))))
    r = np.array(cal['pose']['R'])
    t = np.array(cal['pose']['t_mm'])
    center = r.T @ (tv.ravel() - t)              # camera frame back to the robot frame
    normal = r.T @ rm[:, 2]                      # ArUco z points out of the face, at the camera
    if normal[2] < 0:
        normal = -normal
    rot = (r.T @ rm).tolist()
    return tuple(float(v) for v in center), tuple(float(v) for v in normal), reproj, rot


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


def log_row(marker_id, center, fwd, left, tip, reproj, path) -> None:
    os.makedirs(os.path.dirname(LOG), exist_ok=True)
    new = not os.path.exists(LOG)
    with open(LOG, 'a', newline='') as f:
        w = csv.writer(f)
        if new:
            w.writerow(['time', 'id', 'x', 'y', 'z', 'tilt_fwd_deg', 'tilt_left_deg',
                        'tip_x', 'tip_y', 'tip_z', 'reproj_px', 'calibration'])
        w.writerow([time.strftime('%Y-%m-%d %H:%M:%S'), marker_id,
                    *(f'{v:.1f}' for v in center), f'{fwd:.2f}', f'{left:.2f}',
                    *((f'{v:.1f}' for v in tip) if tip else ('', '', '')),
                    f'{reproj:.2f}', os.path.basename(path)])


def watch(args, cal, lens, path, capture, detect_markers) -> int:
    """Read the marker over and over; log it once each time it settles at a new place."""
    prev = last = first = None
    moved = False
    n = 0
    print(f'watching marker {args.marker_id}: one line per new still pose, Ctrl-C to stop')
    try:
        while True:
            frame, _, _ = capture(seconds=0.5)
            found = detect_markers(frame)
            if args.marker_id not in found:
                print(f'{time.strftime("%H:%M:%S")}   marker {args.marker_id} not in view', flush=True)
                prev = None
                continue
            center, normal, reproj, _ = marker_in_robot(found[args.marker_id], args.marker_mm, cal, lens)
            if reproj > MAX_WATCH_REPROJ_PX:      # a flipped pose solution: z off by 50 to 100 mm
                print(f'{time.strftime("%H:%M:%S")}   reading discarded, reprojection {reproj:.2f} px', flush=True)
                prev = None
                continue
            if last is not None and math.dist(last, center) > 5.0:
                moved = True
            if steady_new_pose(prev, center, last, moved):
                fwd, left = tilt_components_deg(normal)
                log_row(args.marker_id, center, fwd, left, None, reproj, path)
                first = first or center
                d = [a - b for a, b in zip(center, first)]
                print(f'{time.strftime("%H:%M:%S")} POSE {n}: x {center[0]:+.1f}  y {center[1]:+.1f}  z {center[2]:+.1f} mm  '
                      f'(from pose 0: dx {d[0]:+.1f}  dy {d[1]:+.1f}  dz {d[2]:+.1f})', flush=True)
                last, n, moved = center, n + 1, False
            prev = center
    except KeyboardInterrupt:
        print(f'\n{n} pose(s) logged: {LOG}')
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--marker-id', type=int, required=True, help='the id printed under the marker')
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
    ap.add_argument('--save-rest', default=None, metavar='X,Z',
                    help='arm hanging, disarmed: the fingertip x (plumb) and z over the plate now; '
                         'stores the tip in the marker frame for every later reading')
    ap.add_argument('--frames', type=int, default=None, help='frames averaged (default 1, 3 with --save-rest)')
    ap.add_argument('--calibration', default=None, help='default: the newest calibration/deck_*.json')
    ap.add_argument('--watch', action='store_true',
                    help='keep reading; log one line each time the marker settles at a new place')
    args = ap.parse_args(argv)
    frames = args.frames or (3 if args.save_rest else 1)

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from deck_calibrate import capture, detect_markers

    path = args.calibration or sorted(glob.glob(os.path.join(REPO, 'calibration', 'deck_*.json')))[-1]
    with open(path) as f:
        cal = json.load(f)
    lens = (tuple(cal['lens_raw_1080p']['fxfycxcy']), cal['lens_raw_1080p']['dist'])

    if args.watch:
        return watch(args, cal, lens, path, capture, detect_markers)

    seen = []
    for _ in range(frames):
        frame, _, _ = capture(seconds=1.0)
        found = detect_markers(frame)
        if args.marker_id not in found:
            print(f'marker {args.marker_id} not in view (seen: {sorted(found) or "none"})')
            return 1
        seen.append(found[args.marker_id])
    corners = [tuple(sum(c[k][a] for c in seen) / len(seen) for a in range(2)) for k in range(4)]
    center, normal, reproj, rot = marker_in_robot(corners, args.marker_mm, cal, lens)
    fwd, left = tilt_components_deg(normal)
    side_px = sum(math.dist(corners[i], corners[(i + 1) % 4]) for i in range(4)) / 4.0
    print(f'marker {args.marker_id}: x {center[0]:+.1f}  y {center[1]:+.1f}  z {center[2]:+.1f} mm '
          f'(z over the plate; {side_px:.0f} px across, reprojection {reproj:.2f} px)')
    print(f'face tilt: {fwd:+.1f} deg forward, {left:+.1f} deg left')
    tip = None
    if args.save_rest:
        tx, tz = (float(v) for v in args.save_rest.split(','))
        d = offset_in_marker(rot, center, (tx, center[1], tz))   # y: the card is over the fingers
        os.makedirs(os.path.dirname(REST), exist_ok=True)
        with open(REST, 'w') as f:
            json.dump({'marker_id': args.marker_id, 'tip_in_marker_mm': d, 'rest_center_mm': center,
                       'rest_tip_mm': [tx, center[1], tz], 'reproj_px': reproj,
                       'time': time.strftime('%Y-%m-%d %H:%M:%S')}, f, indent=1)
        print(f'rest saved: tip at x {tx:+.1f} z {tz:+.1f}; in the marker frame '
              f'({d[0]:+.1f}, {d[1]:+.1f}, {d[2]:+.1f}) mm -> {REST}')
    elif args.above_tip is None and os.path.exists(REST):
        with open(REST) as f:
            rest = json.load(f)
        if rest['marker_id'] == args.marker_id:
            tip = tip_from_offset(rot, center, rest['tip_in_marker_mm'])
            print(f'fingertip (rest reference of {rest["time"]}): '
                  f'x {tip[0]:+.1f}  y {tip[1]:+.1f}  z {tip[2]:+.1f} mm')
            print(f'type into the touch test:  {tip[0]:.1f} {tip[2]:.1f}')
    if args.above_tip is not None:
        tip = tip_below(center, normal, args.above_tip, args.tip_back, args.tip_left)
        print(f'fingertip: x {tip[0]:+.1f}  y {tip[1]:+.1f}  z {tip[2]:+.1f} mm')
        print(f'type into the touch test:  {tip[0]:.1f} {tip[2]:.1f}')

    log_row(args.marker_id, center, fwd, left, tip, reproj, path)
    print(f'logged: {LOG}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
