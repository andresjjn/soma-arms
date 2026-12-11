#!/usr/bin/env python3
"""The dab test, read by the column camera: the box first, the dots after.

Run on the Jetson host with its system Python, outside the driver's
container. It only reads the camera: no driver, no gate, no servo.

    python3 scripts/dot_locate.py --box 7                  # ArUco 7 flat on the box, flush with its near edge
    python3 scripts/dot_locate.py --before                 # marker off, arm home: the clean paper
    python3 scripts/dot_locate.py --surface 55.2 --targets 65 75 85 --arm left

The first call reads the box: the marker lying on the paper gives the
surface height over the plate (z from how big it is seen, checked against
the wood at 1 mm on 2026-12-09) and, with its card's edge flush with the
box's edge facing the robot, where that edge is. It prints the touch test
command with both numbers in it.

The second call, after the dabs and with the arm back home, finds every
ink dot on the paper and carries it to the robot frame by its ray cut at
the surface height, where the deck calibration is at its best: a 1 mm
error in the surface height moves a dot by about 0.15 mm. Each target is
matched to the nearest dot within --radius mm of where it should be.

The pure helpers sit at module level with no numpy or OpenCV import at
the top, so the tests import this file anywhere.
"""
import argparse
import glob
import json
import math
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
HERE = os.path.dirname(os.path.abspath(__file__))
LANE_Y_MM = 81.0          # soma_description/config/dimensions.yaml tip_lane_y
CUBE_FACE_MARGIN_MM = 17.5  # the cube face: 105 mm of card around a 70 mm marker


# ---------------------------------------------------------------- pure

def box_from_marker(center, rot, side_mm, margin_mm):
    """(surface z, near edge x) from a marker lying flush with the box's
    near edge: the lowest-x corner of its black square, less the card's
    white margin."""
    h = side_mm / 2.0
    xs = []
    for a, b in ((-h, -h), (h, -h), (h, h), (-h, h)):
        xs.append(center[0] + rot[0][0] * a + rot[0][1] * b)
    return center[2], min(xs) - margin_mm


def match_dots(dots_xy, targets_x, lane_y, radius_mm):
    """For each target x, the nearest dot within radius_mm of (x, lane_y),
    or None. A dot answers one target at most."""
    free = list(dots_xy)
    out = []
    for tx in targets_x:
        best, best_d = None, None
        for d in free:
            dist = math.hypot(d[0] - tx, d[1] - lane_y)
            if dist <= radius_mm and (best_d is None or dist < best_d):
                best, best_d = d, dist
        if best is not None:
            free.remove(best)
        out.append(best)
    return out


def lane_y_mm(arm):
    return LANE_Y_MM if arm == 'left' else -LANE_Y_MM


# ---------------------------------------------------------- camera side

def load_calibration(path=None):
    path = path or sorted(glob.glob(os.path.join(REPO, 'calibration', 'deck_*.json')))[-1]
    with open(path) as f:
        cal = json.load(f)
    lens = (tuple(cal['lens_raw_1080p']['fxfycxcy']), cal['lens_raw_1080p']['dist'])
    return path, cal, lens


BEFORE = '/tmp/soma_cam/deck/dab_before.png'


def find_ink(frame, before=None, min_area=12, max_area=4000):
    """(u, v, area) of every blob of ink on bright paper: darker than the
    paper around it, or coloured but not green (the gripper's tape). With
    a frame from before the dabs, only what is new counts: the arm is home
    in both, so the dots are the difference. The robot frame filter comes
    after."""
    import cv2
    import numpy as np
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    hue = hsv[:, :, 0].astype(np.int16)
    sat, val = hsv[:, :, 1].astype(np.int16), hsv[:, :, 2].astype(np.int16)
    paper = cv2.medianBlur(hsv[:, :, 2], 31).astype(np.int16)        # the local paper brightness
    green = (hue >= 35) & (hue <= 90)
    ink = ((val < paper - 45) | ((sat > 90) & ~green)) & (paper > 120)
    if before is not None:
        g0 = cv2.GaussianBlur(cv2.cvtColor(before, cv2.COLOR_BGR2GRAY), (5, 5), 0)
        g1 = cv2.GaussianBlur(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), (5, 5), 0)
        ink &= cv2.absdiff(g0, g1) > 30
    ink = cv2.morphologyEx(ink.astype(np.uint8) * 255, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    n, _, stats, cents = cv2.connectedComponentsWithStats(ink)
    return [(float(cents[i][0]), float(cents[i][1]), int(stats[i][4]))
            for i in range(1, n) if min_area <= stats[i][4] <= max_area]


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--box', type=int, default=None, metavar='ID',
                    help='read the box from this ArUco lying on it, flush with its near edge')
    ap.add_argument('--marker-mm', type=float, default=69.65, help='black square side (marker_pose.py)')
    ap.add_argument('--margin', type=float, default=CUBE_FACE_MARGIN_MM,
                    help='card white margin around the black square, mm')
    ap.add_argument('--before', action='store_true',
                    help='save the paper before the dabs (arm home), so only new marks count after')
    ap.add_argument('--surface', type=float, default=None, help='paper height over the plate, mm (from --box)')
    ap.add_argument('--targets', type=float, nargs='+', default=[65.0, 75.0, 85.0])
    ap.add_argument('--arm', choices=('left', 'right'), default='left')
    ap.add_argument('--y', type=float, default=None,
                    help='y the dots were asked at, mm (the touch test --y; default the arm lane)')
    ap.add_argument('--radius', type=float, default=25.0, help='how far from a target a dot may be, mm')
    ap.add_argument('--calibration', default=None)
    args = ap.parse_args(argv)

    sys.path.insert(0, HERE)
    import cv2
    from deck_calibrate import capture, detect_markers, normalized_upright, ray_to_plane
    path, cal, lens = load_calibration(args.calibration)
    frame, _, _ = capture(seconds=1.0)
    os.makedirs('/tmp/soma_cam/deck', exist_ok=True)

    if args.box is not None:
        from marker_pose import marker_in_robot
        found = detect_markers(frame)
        if args.box not in found:
            print(f'marker {args.box} not in view (seen: {sorted(found) or "none"})')
            return 1
        center, normal, reproj, rot, _ = marker_in_robot(found[args.box], args.marker_mm, cal, lens)
        tilt = math.degrees(math.acos(max(-1.0, min(1.0, normal[2]))))
        surface, near = box_from_marker(center, rot, args.marker_mm, args.margin)
        print(f'box: paper {surface:.1f} mm over the plate, near edge at x {near:.1f} mm '
              f'(marker tilt {tilt:.1f} deg, reprojection {reproj:.2f} px)')
        if tilt > 3.0 or reproj > 1.0:
            print('  the marker is not lying flat: press it down on the box and read again')
        xs = ' '.join(f'{x:g}' for x in args.targets)
        print('touch test (inside the driver container, after arming):')
        print(f'  soma ros2 run soma_driver soma_touch_test --arm {args.arm} --dab {xs} '
              f'--surface {surface:.1f} --box-near {near:.1f}')
        print('take the marker off the box, then the paper before the dabs (arm home):')
        print('  python3 scripts/dot_locate.py --before')
        print('then the dots, here, with the arm back home:')
        print(f'  python3 scripts/dot_locate.py --surface {surface:.1f} --targets {xs} --arm {args.arm}')
        return 0

    if args.before:
        cv2.imwrite(BEFORE, frame)
        print(f'paper before the dabs saved: {BEFORE}')
        return 0
    if args.surface is None:
        print('--surface is needed (read it with --box first)')
        return 2
    before = cv2.imread(BEFORE) if os.path.exists(BEFORE) else None
    if before is None:
        print('no frame from before the dabs (--before): anything dark near a target will count')
    lane = lane_y_mm(args.arm) if args.y is None else args.y
    dots = []
    for u, v, area in find_ink(frame, before):
        (xn, yn), = normalized_upright([(u, v)], lens)
        x, y = ray_to_plane(cal['pose']['R'], cal['pose']['t_mm'], xn, yn, args.surface)
        if any(math.hypot(x - tx, y - lane) <= args.radius for tx in args.targets):
            dots.append((x, y, u, v, area))
    matched = match_dots([(d[0], d[1]) for d in dots], args.targets, lane, args.radius)
    print(f'{args.arm} arm, paper at {args.surface:.1f} mm over the plate, dots asked at y {lane:+.0f} mm')
    print(' target x |  dot x    dot y |   dx     dy')
    errs = []
    for tx, m in zip(args.targets, matched):
        if m is None:
            print(f' {tx:7.1f}  |  no dot within {args.radius:g} mm (no contact, or off target)')
            continue
        dx, dy = m[0] - tx, m[1] - lane
        errs.append(abs(dx))
        print(f' {tx:7.1f}  | {m[0]:6.1f}  {m[1]:+7.1f} | {dx:+5.1f}  {dy:+5.1f}')
    if errs:
        print(f'x error: mean |dx| {sum(errs) / len(errs):.1f} mm, max {max(errs):.1f} mm '
              f'({len(errs)} of {len(args.targets)} dots)')
    shown = frame.copy()
    for x, y, u, v, area in dots:
        cv2.circle(shown, (int(round(u)), int(round(v))), 14, (0, 0, 255), 2)
    cv2.imwrite('/tmp/soma_cam/deck/dots.jpg', shown)
    print(f'frame: /tmp/soma_cam/deck/dots.jpg  (calibration {os.path.basename(path)})')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
