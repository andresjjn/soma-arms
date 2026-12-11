#!/usr/bin/env python3
"""Where is a joint's axis? Fitted from the marker's poses while that joint alone turns.

Run on the Jetson host after a walk of the joint probe with
`marker_pose.py --watch` reading the card on the gripper (2026-12-10). It
only reads the watch log: no camera, no driver.

    python3 scripts/axis_fit.py --from 18:21:00 --to 18:22:10
    python3 scripts/axis_fit.py --from 18:21:00 --to 18:22:10 --commanded 0 -0.1 -0.2 -0.3 -0.4 0 \\
        --save right_yaw
    python3 scripts/axis_fit.py --compare right_yaw right_shoulder

Every still pose of one walk is the first one turned about the same line:

    R_i = Q_i R_0,    c_i = Q_i (c_0 - p) + p

Q_i a turn by theta_i about the unit axis u through the point p (robot
frame, mm, z over the plate top). The card's own rotation gives u and
each theta_i (the rotation vectors of R_i R_0^T, weighted by their
angle); then p comes from the positions by least squares, as the point of
the axis nearest the card. The residual is how far each measured center
is from where that axis puts it: it says whether one fixed axis explains
the walk at all. With --commanded the measured angles are compared to
the commanded ones (the joint's real angle per radian).

--save writes the fit to calibration/axes/<name>.json; --compare reads
two of them and gives the angle between the axes and the length of their
common perpendicular (the offset between the joints).
"""
import argparse
import csv
import json
import math
import os
import sys

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
LOG = os.path.join(REPO, '.soma_cam', 'marker_poses.csv')   # marker_pose.py's
AXES = os.path.join(REPO, 'calibration', 'axes')


# ---------------------------------------------------------------- pure

def rotation_from_vector(v):
    """3x3 rotation matrix of a rotation vector (Rodrigues), numpy."""
    import numpy as np
    v = np.asarray(v, dtype=float)
    a = float(np.linalg.norm(v))
    if a < 1e-12:
        return np.eye(3)
    k = v / a
    kx = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + math.sin(a) * kx + (1 - math.cos(a)) * kx @ kx


def vector_from_rotation(r):
    import numpy as np
    tr = float(np.trace(r))
    a = math.acos(max(-1.0, min(1.0, (tr - 1.0) / 2.0)))
    v = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    s = float(np.linalg.norm(v))
    return np.zeros(3) if s < 1e-12 else v / s * a


SIGMA_MM, SIGMA_DEG = 0.5, 0.5      # the watch log's noise on a center and on a card's turn


def refine_angles(u, theta, cs, iterations=20):
    """The angles again, now from the positions too.

    In the plane across u the centers lie on an arc around the axis. The
    card's turns know the DIFFERENCES between the angles to about half a
    degree, but all of them share the error of pose 0's orientation; the
    positions know each angle through the arc, to 0.5 mm over a lever of
    some 200 mm (0.15 deg), and fix the shared error. Weighted Gauss-Newton
    on: arc center (2), radius, start angle, a shared offset of the
    measured angles, and every angle but the first (which is 0)."""
    import numpy as np
    u = np.asarray(u, dtype=float)
    a = np.cross(u, [1.0, 0.0, 0.0] if abs(u[0]) < 0.9 else [0.0, 1.0, 0.0])
    a /= np.linalg.norm(a)
    b = np.cross(u, a)
    pts = np.array([[c @ a, c @ b] for c in cs])
    n = len(pts)
    meas = np.array(theta)
    # start: the chord's perpendicular bisector at the measured angles
    span = int(np.argmax(np.abs(meas)))
    if abs(meas[span]) < 1e-6:
        return list(theta)
    chord = pts[span] - pts[0]
    r0 = float(np.linalg.norm(chord)) / (2.0 * math.sin(abs(meas[span]) / 2.0))
    mid = (pts[span] + pts[0]) / 2.0
    perp = np.array([-chord[1], chord[0]]) / float(np.linalg.norm(chord))
    h = math.sqrt(max(r0 * r0 - float(chord @ chord) / 4.0, 0.0))
    best = None
    for side in (1.0, -1.0):                      # the center is on one side of the chord
        ctr = mid + side * h * perp
        phi0 = math.atan2(*(pts[0] - ctr)[::-1])
        x = np.concatenate([ctr, [r0, phi0, 0.0], meas[1:]])

        def res(x):
            c, r, f0, off = x[:2], x[2], x[3], x[4]
            th = np.concatenate([[0.0], x[5:]])
            pred = c + r * np.column_stack([np.cos(f0 + th), np.sin(f0 + th)])
            return np.concatenate([((pts - pred) / SIGMA_MM).ravel(),
                                   (th + off - meas) / math.radians(SIGMA_DEG)])
        for _ in range(iterations):
            r = res(x)
            jac = np.empty((len(r), len(x)))
            for k in range(len(x)):
                dx = np.zeros(len(x))
                dx[k] = 1e-6
                jac[:, k] = (res(x + dx) - r) / 1e-6
            step = np.linalg.lstsq(jac, -r, rcond=None)[0]
            x = x + step
            if float(np.max(np.abs(step))) < 1e-9:
                break
        cost = float(res(x) @ res(x))
        if best is None or cost < best[0]:
            best = (cost, x)
    x = best[1]
    return [0.0] + [float(v) for v in x[5:]] if n > 1 else list(theta)


def fit_axis(rots, centers):
    """Fit one fixed axis to poses (3x3 rotations, centers mm), the first
    being the reference. Returns a dict: u, p (the axis point nearest
    centers[0]), theta (rad per pose, about u), residual (mm per pose),
    rms, lever (distance from centers[0] to the axis)."""
    import numpy as np
    rots = [np.asarray(r, dtype=float) for r in rots]
    cs = [np.asarray(c, dtype=float) for c in centers]
    if len(rots) < 2:
        raise ValueError('at least two poses: the rest and one turned')
    vecs = np.array([vector_from_rotation(r @ rots[0].T) for r in rots])
    if max(float(np.linalg.norm(v)) for v in vecs) < math.radians(2.0):
        raise ValueError('the card turned less than 2 deg: no axis to fit')
    # Relative to pose 0 every vector is theta_i u, plus pose 0's own error,
    # the same in all of them. Read as points, they lie on a line along u
    # offset by that common error: the line's direction (the principal
    # component) is u, and the error of the reference drops out of it.
    centered = vecs - vecs.mean(axis=0)
    u = np.linalg.svd(centered)[2][0]
    far = vecs[int(np.argmax(np.linalg.norm(vecs, axis=1)))]
    if float(u @ far) < 0:
        u = -u
    theta = [float((v - vecs[0]) @ u) for v in vecs]
    theta = refine_angles(u, theta, cs)
    # positions: (I - Q_i) p = c_i - Q_i c_0, plus u . p = u . c_0
    rows, rhs = [], []
    for th, c in zip(theta, cs):
        q = rotation_from_vector(u * th)
        rows.append(np.eye(3) - q)
        rhs.append(c - q @ cs[0])
    a = np.vstack(rows + [u.reshape(1, 3)])
    b = np.concatenate(rhs + [np.array([float(u @ cs[0])])])
    p = np.linalg.lstsq(a, b, rcond=None)[0]
    residual = [float(np.linalg.norm(rotation_from_vector(u * th) @ (cs[0] - p) + p - c))
                for th, c in zip(theta, cs)]
    lever = float(np.linalg.norm(np.cross(cs[0] - p, u)))
    rms = math.sqrt(sum(e * e for e in residual) / len(residual))
    return {'u': u.tolist(), 'p': p.tolist(), 'theta': theta, 'residual': residual,
            'rms': rms, 'lever': lever}


# Two joints meant to be parallel come out a fraction of a degree apart;
# their "closest points" would then lie meters away along the lines. Below
# this angle the distance is taken across from the first axis' own point.
NEAR_PARALLEL_DEG = 5.0


def compare_axes(a, b):
    """(angle between the lines, deg 0..90; common perpendicular, mm;
    the closest points on each line)."""
    import numpy as np
    u1, p1 = np.array(a['u']), np.array(a['p'])
    u2, p2 = np.array(b['u']), np.array(b['p'])
    ang = math.degrees(math.acos(min(1.0, abs(float(u1 @ u2)))))
    n = np.cross(u1, u2)
    if ang < NEAR_PARALLEL_DEG:                # parallel joints: their distance near the arm
        d = p2 - p1
        q2 = p2 - (d @ u1) * u2 / float(u1 @ u2)   # the point of line 2 across from p1
        return ang, float(np.linalg.norm(q2 - p1)), p1.tolist(), q2.tolist()
    # closest points: p1 + s u1 and p2 + t u2
    m = np.array([[u1 @ u1, -(u1 @ u2)], [u1 @ u2, -(u2 @ u2)]])
    s, t = np.linalg.solve(m, np.array([(p2 - p1) @ u1, (p2 - p1) @ u2]))
    q1, q2 = p1 + s * u1, p2 + t * u2
    return ang, float(np.linalg.norm(q2 - q1)), q1.tolist(), q2.tolist()


def describe(u):
    """The axis in words: the deck direction it is closest to and its angles."""
    names = (('x', 'forward'), ('y', 'robot left'), ('z', 'up'))
    k = max(range(3), key=lambda i: abs(u[i]))
    sign = '+' if u[k] > 0 else '-'
    off = math.degrees(math.acos(min(1.0, abs(u[k]))))
    return f'along {sign}{names[k][0]} ({names[k][1]}), {off:.1f} deg off it'


def read_rows(path, start, end):
    """Watch rows between two HH:MM:SS clock times (inclusive)."""
    out = []
    with open(path) as f:
        for row in csv.DictReader(f):
            clock = row['time'].split(' ')[-1]
            if start <= clock <= end and row.get('rx'):
                out.append(row)
    return out


# ---------------------------------------------------------------- CLI

def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--from', dest='start', help='HH:MM:SS, the rest pose before the walk')
    ap.add_argument('--to', dest='end', help='HH:MM:SS, after the last pose of the walk')
    ap.add_argument('--csv', default=LOG)
    ap.add_argument('--commanded', type=float, nargs='+', default=None,
                    help='the joint angles commanded at each logged pose, rad, in order')
    ap.add_argument('--save', default=None, help='name for calibration/axes/<name>.json')
    ap.add_argument('--compare', nargs=2, default=None, metavar=('A', 'B'))
    args = ap.parse_args(argv)

    if args.compare:
        fits = []
        for name in args.compare:
            with open(os.path.join(AXES, f'{name}.json')) as f:
                fits.append(json.load(f))
        ang, dist, q1, q2 = compare_axes(*fits)
        print(f'{args.compare[0]} vs {args.compare[1]}: {ang:.1f} deg apart, '
              f'common perpendicular {dist:.1f} mm')
        print(f'  closest points: ({q1[0]:+.1f}, {q1[1]:+.1f}, {q1[2]:+.1f}) and '
              f'({q2[0]:+.1f}, {q2[1]:+.1f}, {q2[2]:+.1f}) mm')
        return 0
    if not (args.start and args.end):
        ap.error('--from and --to are required (or --compare)')

    rows = read_rows(args.csv, args.start, args.end)
    if len(rows) < 2:
        print(f'{len(rows)} pose(s) between {args.start} and {args.end} in {args.csv}: need 2 or more')
        return 1
    rots = [rotation_from_vector([float(r['rx']), float(r['ry']), float(r['rz'])]) for r in rows]
    centers = [[float(r['x']), float(r['y']), float(r['z'])] for r in rows]
    fit = fit_axis(rots, centers)
    u, p = fit['u'], fit['p']
    print(f'{len(rows)} poses, {rows[0]["time"]} to {rows[-1]["time"]}')
    print(f'axis direction ({u[0]:+.3f}, {u[1]:+.3f}, {u[2]:+.3f}): {describe(u)}')
    print(f'axis passes through ({p[0]:+.1f}, {p[1]:+.1f}, {p[2]:+.1f}) mm '
          f'(the point nearest the card at rest; the card is {fit["lever"]:.1f} mm from the axis)')
    cmd = args.commanded
    if cmd is not None and len(cmd) != len(rows):
        print(f'--commanded has {len(cmd)} values for {len(rows)} poses: ignored')
        cmd = None
    for i, (row, th, e) in enumerate(zip(rows, fit['theta'], fit['residual'])):
        line = (f'  {row["time"].split(" ")[-1]}  pose {i}: turned {math.degrees(th):+6.2f} deg, '
                f'center off the fitted turn by {e:.1f} mm')
        if cmd is not None and abs(cmd[i]) > 1e-6:
            line += f'; commanded {math.degrees(cmd[i]):+6.2f} deg, ratio {th / cmd[i]:.3f}'
        print(line)
    print(f'rms {fit["rms"]:.2f} mm: one fixed axis {"explains" if fit["rms"] < 2.0 else "does NOT explain"} the walk')
    if cmd is not None:
        pairs = [(c, th) for c, th in zip(cmd, fit['theta']) if abs(c) > 1e-6]
        if pairs:
            # the real angle per commanded radian through the origin, least squares
            scale = sum(c * th for c, th in pairs) / sum(c * c for c, _ in pairs)
            print(f'real angle per commanded radian: {scale:.3f} (sign + means the turn follows the command '
                  f'about the axis as printed)')
            fit['scale'] = scale
    if args.save:
        os.makedirs(AXES, exist_ok=True)
        fit.update(name=args.save, poses=len(rows), first=rows[0]['time'], last=rows[-1]['time'],
                   commanded=cmd, csv=os.path.basename(args.csv))
        with open(os.path.join(AXES, f'{args.save}.json'), 'w') as f:
            json.dump(fit, f, indent=1)
        print(f'saved: calibration/axes/{args.save}.json')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
