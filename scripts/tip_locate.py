#!/usr/bin/env python3
"""Where is the fingertip? The column camera answers x and y, the ruler z.

Run on the Jetson host with its system Python, outside the driver's
container, while the touch test holds the arm at a point (it waits at
"measured (x_mm z_mm)"). It only reads the camera: no driver, no gate, no
servo. Stop scripts/aim_view.py first (one process per camera).

    python3 scripts/tip_locate.py --z 52
    python3 scripts/tip_locate.py --z 52 --color blue
    python3 scripts/tip_locate.py --z 52 --pixel 612,1104     # no marker: a pixel read off the view

A small piece of colored tape on the gripper is the marker. The camera
pins the ray through it; the height OF THE MARKER measured with the ruler
(mm above the plate top, the easy measurement) says where along that ray
it is. Cut the ray at the tip's height instead and the answer slides by
the ray's slope times the difference: the rays to the lanes lean 0.12 to
0.15 from the vertical on this mount (2026-12-09), so a marker 50 mm above
the tip read at the tip's height is 6 to 7 mm off. --marker-above-tip
turns the marker's height into the tip's, for a vertical tool only. The pose comes from the deck calibration (scripts/deck_calibrate.py,
through the factory lens model). A height wrong by 10 mm moves the answer
by 1.2 to 1.5 mm.

It prints x and y in the robot frame (x forward of the disc axis, y left
of the center line) and saves the frame with the marker ringed at
/tmp/soma_cam/deck/tip.jpg (whole frame: not for the repo without review).
"""
import argparse
import glob
import json
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = '/tmp/soma_cam/deck/tip.jpg'
# HSV ranges (OpenCV: H 0..180). The deck is orange wood, the plate black,
# the servo wires red, orange and brown: green and blue stand out.
COLORS = {
    'green': ((35, 40, 40), (90, 255, 255)),   # pale green tape reads saturation ~50 (2026-12-09)
    'blue': ((95, 100, 60), (125, 255, 255)),
}


def latest_calibration() -> str:
    found = sorted(glob.glob(os.path.join(REPO, 'calibration', 'deck_*.json')))
    if not found:
        raise SystemExit('no calibration/deck_*.json: run scripts/deck_calibrate.py --save first')
    return found[-1]


def find_blobs(frame, color: str, min_area: int = 15):
    """Centroids and areas of every blob of the color, largest first."""
    import cv2
    import numpy as np
    lo, hi = COLORS[color]
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (5, 5), 0), cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, lo, hi)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, _, stats, cents = cv2.connectedComponentsWithStats(mask)
    blobs = [(float(cents[i][0]), float(cents[i][1]), int(stats[i][4]))
             for i in range(1, n) if stats[i][4] >= min_area]
    return sorted(blobs, key=lambda b: -b[2])


# Where a fingertip marker can be: the lanes and a margin, robot frame, mm.
# Anything green elsewhere in the room is not it.
WORK_X_MM = (-60.0, 200.0)
WORK_Y_ABS_MM = 150.0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--z', type=float, required=True,
                    help='height of the MARKER over the plate top, mm (ruler)')
    ap.add_argument('--marker-above-tip', type=float, default=0.0,
                    help='mm from the fingertip up to the marker along a VERTICAL tool')
    ap.add_argument('--color', choices=sorted(COLORS), default='green')
    ap.add_argument('--pixel', default=None, help='u,v of the tip in the upright frame, instead of a marker')
    ap.add_argument('--calibration', default=None, help='default: the newest calibration/deck_*.json')
    args = ap.parse_args(argv)

    import cv2
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from deck_calibrate import capture, normalized_upright, ray_to_plane

    path = args.calibration or latest_calibration()
    with open(path) as f:
        cal = json.load(f)
    if 'pose' not in cal:
        raise SystemExit(f'{path} has no camera pose: rerun deck_calibrate.py --save')

    frame, _, lens = capture(seconds=1.0)
    if args.pixel:
        u, v = (float(t) for t in args.pixel.split(','))
        how = 'pixel given'
    else:
        found = None
        for bu, bv, area in find_blobs(frame, args.color):
            (bxn, byn), = normalized_upright([(bu, bv)], lens)
            bx, by = ray_to_plane(cal['pose']['R'], cal['pose']['t_mm'], bxn, byn, args.z)
            if WORK_X_MM[0] <= bx <= WORK_X_MM[1] and abs(by) <= WORK_Y_ABS_MM:
                found = (bu, bv, area)
                break
        if found is None:
            print(f'no {args.color} marker in the work zone: is the tape on top of the tip, and the tip '
                  f'visible? (or pass --pixel u,v)')
            return 1
        u, v, area = found
        how = f'{args.color} marker, {area} px'
    (xn, yn), = normalized_upright([(u, v)], lens)
    x, y = ray_to_plane(cal['pose']['R'], cal['pose']['t_mm'], xn, yn, args.z)
    print(f'tip at pixel ({u:.0f}, {v:.0f}) [{how}]')
    tip_z = args.z - args.marker_above_tip
    print(f'marker in the robot frame at z {args.z:g} mm: x {x:+.1f} mm, y {y:+.1f} mm')
    print(f'type into the touch test (tip, vertical tool):  {x:.1f} {tip_z:g}')

    view = frame.copy()
    cv2.circle(view, (round(u), round(v)), 14, (0, 0, 255), 2)
    cv2.putText(view, f'x {x:+.0f} y {y:+.0f}', (round(u) + 16, round(v)),
                cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    cv2.imwrite(OUT, view)
    print(f'frame: {OUT}  (calibration {os.path.basename(path)})')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
