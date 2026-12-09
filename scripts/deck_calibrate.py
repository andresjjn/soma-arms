#!/usr/bin/env python3
"""Calibrate the column camera against a dot grid on the deck.

Run on the Jetson host with its system Python (depthai 2.32, OpenCV,
numpy), outside the driver's container. It only reads the camera and its
IMU: no driver, no gate, no servo. Stop scripts/aim_view.py first (one
process per camera).

    python3 scripts/deck_calibrate.py --spacing 40 \\
        --fwd-left BL --fwd-right BR --plate D --lens-height E [--save]
    python3 scripts/deck_calibrate.py --check calibration/deck_2026-12-09.json

The grid (2026-12-09): a notebook sheet on the wood in front of the
plate, black dots on the grid crossings every --spacing mm, rows parallel
to the robot's front, the grid's center on the robot's center line (marked
at the bench). Not every crossing needs a dot; the row nearest the robot
is "row 0". Its forward position comes from its two END dots, each
measured forward from the line joining the two disc-axis marks on the
plate (--fwd-left, --fwd-right; robot's own left, which is the picture's
left on this mount). Equal numbers mean the sheet is square to the robot.

Robot frame (homography.py): x forward from the disc axis, y left from
the robot's center line, both in mm, on the WOOD, which sits --plate mm
under the plate top (the plane the arm's z counts from).

What it reports and saves (calibration/deck_<date>.json, and an annotated
crop of the sheet only, so no person or screen lands in the repo):

  - the homography, with each dot's leave-one-out error in mm: fitted
    without that dot, then asked where that dot is. That is the honest
    number; the in-fit residual of an overdetermined grid flatters;
  - the camera's pose from cv2.solvePnP with the OAK's factory
    intrinsics: its height over the wood against --lens-height, and its
    position in the robot frame;
  - pitch and roll from the IMU, to put the camera back if it is knocked.

The pure helpers sit at module level without numpy or OpenCV imports at
the top, so the tests import this file anywhere.
"""
import argparse
import json
import math
import os
import sys
import time

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT_DIR = '/tmp/soma_cam/deck'
DECK_Z_MM = 50.0      # default touch height above the plate (touch_test.py)


# ---------------------------------------------------------------- pure

def intrinsics_1080p(fx, fy, cx, cy, width, height):
    """The IMX214's 1080p ISP frame from its full-sensor calibration.

    The OAK-D Lite makes 1080p as the centered 3840x2160 crop of the
    4208x3120 sensor, halved. depthai's getCameraIntrinsics(CAM_A, 1920,
    1080) scales by 1920/4208 instead, a focal length 9 % short: the camera
    came out 836 mm over the wood where the stereo depth read 927 along the
    axis (2026-12-09). Halving the crop is what the stereo depth agrees with."""
    if (width, height) != (4208, 3120):
        raise ValueError(f'expected the IMX214 calibration at 4208x3120, got {width}x{height}')
    ox, oy = (width - 3840) / 2.0, (height - 2160) / 2.0
    return fx / 2.0, fy / 2.0, (cx - ox) / 2.0, (cy - oy) / 2.0


def upright_to_raw(u, v, width=1920):
    """Inverse of cv2.ROTATE_90_COUNTERCLOCKWISE: an upright pixel back to
    the raw width-wide frame, where the factory lens model lives."""
    return width - 1 - v, u


def raw_norm_to_upright(xn, yn):
    """A normalized (undistorted) ray of the raw frame in the upright one:
    raw (u, v) lands at (v, W-1-u), so x' = yn and y' = -xn."""
    return yn, -xn


def ray_to_plane(rot, tvec, xn, yn, z_mm):
    """Where the ray through normalized upright (xn, yn) meets the robot-frame
    plane z = z_mm (from the plate top). rot and tvec take robot points
    into the camera frame (solvePnP's convention)."""
    rt = [[rot[j][i] for j in range(3)] for i in range(3)]          # R transposed
    c = [-sum(rt[i][j] * tvec[j] for j in range(3)) for i in range(3)]
    d = [rt[i][0] * xn + rt[i][1] * yn + rt[i][2] for i in range(3)]
    if abs(d[2]) < 1e-9:
        raise ValueError('the ray runs parallel to the plane')
    s = (z_mm - c[2]) / d[2]
    if s <= 0:
        raise ValueError('the plane is behind the camera along this ray')
    return c[0] + s * d[0], c[1] + s * d[1]


def grid_angle(points) -> float:
    """The grid's row direction in the image, radians in [-pi/4, pi/4):
    the median over each dot's nearest neighbour, folded to a quarter turn."""
    folded = []
    for i, (x, y) in enumerate(points):
        best, d2 = None, None
        for j, (u, v) in enumerate(points):
            if i == j:
                continue
            dd = (u - x) ** 2 + (v - y) ** 2
            if d2 is None or dd < d2:
                best, d2 = (u - x, v - y), dd
        if best is None:
            continue
        a = math.atan2(best[1], best[0])
        folded.append((a + math.pi / 4) % (math.pi / 2) - math.pi / 4)
    if not folded:
        raise ValueError('need at least two dots')
    folded.sort()
    return folded[len(folded) // 2]


def index_grid(points):
    """Integer (column, row) for each image dot. Columns grow to the
    picture's right; row 0 is the lowest row in the picture (nearest the
    robot) and rows grow up the picture, away from the robot."""
    if len(points) < 4:
        raise ValueError(f'need at least 4 dots, found {len(points)}')
    a = grid_angle(points)
    c, s = math.cos(-a), math.sin(-a)
    rot = [(x * c - y * s, x * s + y * c) for x, y in points]
    gaps = []
    for i, (x, y) in enumerate(rot):
        d = min(math.hypot(u - x, v - y) for j, (u, v) in enumerate(rot) if j != i)
        gaps.append(d)
    gaps.sort()
    pitch = gaps[len(gaps) // 2]
    x0 = min(x for x, _ in rot)
    y1 = max(y for _, y in rot)
    out = []
    for x, y in rot:
        col = (x - x0) / pitch
        row = (y1 - y) / pitch
        if abs(col - round(col)) > 0.3 or abs(row - round(row)) > 0.3:
            raise ValueError('the dots do not sit on one grid: a stray mark, or perspective '
                             'too strong for this indexing')
        out.append((round(col), round(row)))
    if len(set(out)) != len(out):
        raise ValueError('two dots fell on the same grid crossing')
    return out


def deck_points(indices, spacing, fwd_left, fwd_right):
    """Robot-frame (x, y) mm of every indexed dot.

    The grid's center column sits on the robot's center line (marked at
    the bench, 2026-12-09). fwd_left and fwd_right are the forward
    distances from the line joining the two disc-axis marks to the left
    and right END dots of row 0; their difference over the span between
    those dots is how much the sheet is turned."""
    row0 = sorted(c for c, r in indices if r == 0)
    if len(row0) < 2:
        raise ValueError('row 0 needs at least two dots')
    c_l, c_r = row0[0], row0[-1]
    c_mid = (min(c for c, _ in indices) + max(c for c, _ in indices)) / 2.0
    span = spacing * (c_r - c_l)
    sin_t = (fwd_right - fwd_left) / span
    if abs(sin_t) > 0.2:
        raise ValueError(f'the sheet would be turned {math.degrees(math.asin(min(1.0, abs(sin_t)))):.0f} '
                         'deg: check the two forward measurements')
    cos_t = math.sqrt(1.0 - sin_t * sin_t)
    ux, uy = sin_t, -cos_t            # along the row, picture left to right = robot left to right
    fx, fy = cos_t, sin_t             # forward, a quarter turn from it
    # the center of row 0 (at c_mid) lies on y = 0, forward of the axis line by
    # the measured distance interpolated to that point
    x_c = fwd_left + (c_mid - c_l) * spacing * sin_t
    pts = []
    for c, r in indices:
        along, ahead = (c - c_mid) * spacing, r * spacing
        pts.append((x_c + along * ux + ahead * fx, along * uy + ahead * fy))
    return pts


def drift(saved_dots, indices, dots):
    """How far the dots moved against a saved calibration, matched by grid
    index: a list of (shift in px, the saved deck mm, the dot now). A dot
    missed on either side renumbers the grid, so the index offset is the
    one (within two columns and rows) that puts the dots closest to where
    they were."""
    saved = {tuple(d['grid']): d for d in saved_dots}
    now = dict(zip(indices, dots))
    best = None
    for dc_ in range(-2, 3):
        for dr in range(-2, 3):
            out = []
            for (c, r), (u, v) in now.items():
                d = saved.get((c + dc_, r + dr))
                if d is not None:
                    out.append((math.hypot(u - d['px'][0], v - d['px'][1]),
                                tuple(d['deck_mm']), (u, v)))
            if len(out) < 4:
                continue
            score = sorted(m for m, _, _ in out)[len(out) // 2]
            if best is None or score < best[0]:
                best = (score, out)
    if best is None:
        raise ValueError('fewer than 4 dots match the saved grid')
    return best[1]


# The raised plane (2026-12-09): the 10 cm ArUco cube from the Alpha 1S
# project (cubo_armable_10cm_A4.pdf, DICT_4X4_50, ids 7 to 10 on four
# faces, markers about 70 mm), lying with a marker face up on the sheet.
# A planar target seen from almost straight above leaves the camera's
# horizontal position loose (18 mm sd here) and that error grows with
# height: 4.8 mm (95 %) at the marker's height on the gripper. Points at a
# second height break the ambiguity: simulated, two cube placements bring
# it to 0.3 mm placed exactly and 1.4 mm placed to 1 mm.
CUBE_IDS = (7, 8, 9, 10)
CUBE_CORNER_DOT = {'left': (2, 1), 'right': (3, 1)}   # grid index under the cube's inner corner


def cube_marker_corners(corner_xy, side, cube_mm, marker_mm):
    """Deck (x, y) of the up marker's four corners, for a cube whose inner
    corner (nearest the robot, toward the center line) sits on corner_xy,
    edges along the grid, the cube reaching forward and outboard."""
    if side not in CUBE_CORNER_DOT:
        raise ValueError(f'side must be left or right, got {side!r}')
    if not 0 < marker_mm < cube_mm:
        raise ValueError('the marker must be smaller than the cube face')
    out = 1.0 if side == 'left' else -1.0          # outboard is +y on the left
    cx, cy = corner_xy[0] + cube_mm / 2.0, corner_xy[1] + out * cube_mm / 2.0
    h = marker_mm / 2.0
    return [(cx - h, cy - h), (cx - h, cy + h), (cx + h, cy + h), (cx + h, cy - h)]


def turn_between(expected, observed):
    """Mean turn (rad) of observed's edges against expected's, the same
    corner order. The camera pins a turn about the vertical well even
    where it leaves its own horizontal position loose."""
    turns = []
    for i in range(len(expected)):
        j = (i + 1) % len(expected)
        a = math.atan2(expected[j][1] - expected[i][1], expected[j][0] - expected[i][0])
        b = math.atan2(observed[j][1] - observed[i][1], observed[j][0] - observed[i][0])
        turns.append((b - a + math.pi) % (2 * math.pi) - math.pi)
    return sum(turns) / len(turns)


def rotate_about(points, pivot, theta):
    c, s = math.cos(theta), math.sin(theta)
    return [(pivot[0] + c * (x - pivot[0]) - s * (y - pivot[1]),
             pivot[1] + s * (x - pivot[0]) + c * (y - pivot[1])) for x, y in points]


def match_corners(predicted_px, detected_px, max_px):
    """Pair each predicted corner with its nearest detected one; refuse a
    pairing farther than max_px or one that takes a corner twice."""
    pairs, used = [], set()
    for p in predicted_px:
        j = min(range(len(detected_px)), key=lambda k: math.dist(p, detected_px[k]))
        if j in used or math.dist(p, detected_px[j]) > max_px:
            raise ValueError(f'a marker corner is {math.dist(p, detected_px[j]):.0f} px from where '
                             f'the cube should put it: is the cube on the right dot, square to the grid?')
        used.add(j)
        pairs.append(detected_px[j])
    return pairs


def leave_one_out(image_pts, deck_pts, fit):
    """Each dot's error (mm) when the fit is made without it."""
    errors = []
    for i in range(len(image_pts)):
        cal = fit([p for j, p in enumerate(image_pts) if j != i],
                  [p for j, p in enumerate(deck_pts) if j != i])
        x, y = cal.pixel_to_deck(*image_pts[i])
        errors.append(math.hypot(x - deck_pts[i][0], y - deck_pts[i][1]))
    return errors


# ---------------------------------------------------------- camera side

def capture(seconds: float = 2.0):
    """Median of the last frames at 1080p turned upright, mean IMU accel,
    and the lens: (raw 1080p intrinsics (fx, fy, cx, cy), distortion)."""
    import cv2
    import depthai as dai
    import numpy as np
    p = dai.Pipeline()
    cam = p.create(dai.node.ColorCamera)
    cam.setBoardSocket(dai.CameraBoardSocket.CAM_A)
    cam.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
    cam.setFps(10)
    imu = p.create(dai.node.IMU)
    imu.enableIMUSensor(dai.IMUSensor.ACCELEROMETER_RAW, 50)
    imu.setBatchReportThreshold(1)
    imu.setMaxBatchReports(10)
    for name, out in (('rgb', cam.isp), ('imu', imu.out)):
        x = p.create(dai.node.XLinkOut)
        x.setStreamName(name)
        out.link(x.input)
    with dai.Device(p) as dev:
        m, cw, ch = dev.readCalibration().getDefaultIntrinsics(dai.CameraBoardSocket.CAM_A)
        k = intrinsics_1080p(m[0][0], m[1][1], m[0][2], m[1][2], cw, ch)
        dist = list(dev.readCalibration().getDistortionCoefficients(dai.CameraBoardSocket.CAM_A))
        q_rgb, q_imu = dev.getOutputQueue('rgb', 4, False), dev.getOutputQueue('imu', 50, False)
        frames, samples, end = [], [], time.time() + 1.5 + seconds
        while time.time() < end or len(frames) < 5 or not samples:
            m = q_imu.tryGet()
            if m is not None:
                samples += [(a.acceleroMeter.x, a.acceleroMeter.y, a.acceleroMeter.z)
                            for a in m.packets]
            f = q_rgb.tryGet()
            if f is not None and time.time() > end - seconds:
                frames.append(f.getCvFrame())
            time.sleep(0.005)
    frame = np.median(np.stack(frames[-7:]), axis=0).astype(np.uint8)
    frame = cv2.rotate(frame, cv2.ROTATE_90_COUNTERCLOCKWISE)
    accel = tuple(sum(s[i] for s in samples) / len(samples) for i in range(3))
    return frame, accel, (k, dist)


def find_sheet_and_dots(frame, min_dots: int = 8):
    """The sheet and the dark round blobs inside it, as subpixel centroids.

    The paper is bright and nearly colorless; the wood is bright too but
    orange, so the sheet is looked for by low saturation, not brightness.
    The laptop is also pale: every pale region is tried, largest first,
    and the sheet is the first whose dark blobs sit on one grid."""
    import cv2
    import numpy as np
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    hsv = cv2.cvtColor(cv2.GaussianBlur(frame, (9, 9), 0), cv2.COLOR_BGR2HSV)
    pale = cv2.inRange(hsv, (0, 0, 150), (180, 45, 255))
    # an opening wide enough to cut the sheet off any glare it touches
    pale = cv2.morphologyEx(pale, cv2.MORPH_OPEN, np.ones((25, 25), np.uint8))
    contours, _ = cv2.findContours(pale, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    min_area = 0.005 * frame.shape[0] * frame.shape[1]
    # Dark spots smaller than the kernel, against their own surroundings:
    # the black-hat ignores the slow light gradient across the sheet, and the
    # pale blue notebook lines stay under the threshold.
    kernel = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
    _, dark = cv2.threshold(cv2.morphologyEx(gray, cv2.MORPH_BLACKHAT, kernel),
                            45, 255, cv2.THRESH_BINARY)
    for sheet in sorted(contours, key=cv2.contourArea, reverse=True):
        if cv2.contourArea(sheet) < min_area:
            break
        mask = np.zeros_like(gray)
        cv2.drawContours(mask, [cv2.convexHull(sheet)], -1, 255, -1)
        mask = cv2.erode(mask, np.ones((15, 15), np.uint8))  # keep off the edge shadow
        n, _, stats, cents = cv2.connectedComponentsWithStats(cv2.bitwise_and(dark, mask))
        dots = []
        for i in range(1, n):
            x, y, w, h, area = stats[i]
            if 6 <= area <= 150 and w <= 3 * h and h <= 3 * w:
                dots.append((float(cents[i][0]), float(cents[i][1])))
        if len(dots) < min_dots:
            continue
        try:
            index_grid(dots)
        except ValueError:
            continue
        return cv2.boundingRect(sheet), dots
    raise RuntimeError('no pale sheet with a dot grid found: is it in view and lit?')


def normalized_upright(points, lens):
    """Upright pixels to undistorted normalized upright rays, through the
    factory lens model of the raw frame."""
    import cv2
    import numpy as np
    (fx, fy, cx, cy), dist = lens
    k = np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1]], dtype=np.float64)
    raw = np.array([upright_to_raw(u, v) for u, v in points], dtype=np.float64).reshape(-1, 1, 2)
    norm = cv2.undistortPoints(raw, k, np.array(dist, dtype=np.float64)).reshape(-1, 2)
    return [raw_norm_to_upright(float(x), float(y)) for x, y in norm]


def camera_pose(image_pts, deck_pts, plane_z_mm, lens):
    """solvePnP on undistorted rays. Returns the camera center in the robot
    frame (x, y, z mm, z from the plate top), the reprojection error in
    px, and (R, t) taking robot points into the camera frame."""
    import cv2
    import numpy as np
    rays = np.array(normalized_upright(image_pts, lens), dtype=np.float64)
    obj = np.array([(x, y, plane_z_mm) for x, y in deck_pts], dtype=np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, rays, np.eye(3), None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise RuntimeError('solvePnP failed')
    r, _ = cv2.Rodrigues(rvec)
    center = (-r.T @ tvec).ravel()
    proj, _ = cv2.projectPoints(obj, rvec, tvec, np.eye(3), None)
    f = lens[0][0]
    reproj = f * float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - rays) ** 2, axis=1))))
    return (tuple(float(v) for v in center), reproj,
            [[float(v) for v in row] for row in r], [float(v) for v in tvec.ravel()])


def detect_markers(frame):
    """{id: four (u, v) corners} of DICT_4X4_50 markers, subpixel."""
    import cv2
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    # A card on the gripper, near the edge of the raw frame, bends its edges
    # past the default 0.03 (lens distortion plus a card that is not quite
    # flat): 0.08 found it on 2026-12-09. Error correction stays at its
    # default; at 1.0 a false id 37 appeared on the same frame.
    params.polygonalApproxAccuracyRate = 0.08
    det = cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50), params)
    corners, ids, _ = det.detectMarkers(gray)
    if ids is None:
        return {}
    return {int(i): [(float(u), float(v)) for u, v in c.reshape(4, 2)] for i, c in zip(ids.ravel(), corners)}


def add_cube(args) -> int:
    import glob
    import cv2
    import numpy as np
    path = args.calibration or sorted(glob.glob(os.path.join(REPO, 'calibration', 'deck_*.json')))[-1]
    with open(path) as f:
        rec = json.load(f)
    plate = float(rec['inputs']['plate'])
    lens = (tuple(rec['lens_raw_1080p']['fxfycxcy']), rec['lens_raw_1080p']['dist'])
    frame, _, _ = capture()
    markers = {i: c for i, c in detect_markers(frame).items() if i in CUBE_IDS}
    if len(markers) != 1:
        print(f'cube markers in view: {sorted(markers)}; exactly one face up is needed')
        return 1
    (mid, detected), = markers.items()
    by_grid = {tuple(d['grid']): d['deck_mm'] for d in rec['dots']}
    deck4 = cube_marker_corners(by_grid[CUBE_CORNER_DOT[args.cube]], args.cube,
                                args.cube_size, args.marker_side)
    z = args.cube_height - plate
    r_old, t_old = np.array(rec['pose']['R']), np.array(rec['pose']['t_mm'])
    (fx, fy, cx, cy), _ = lens

    def to_px(p, r, t):
        c = r @ np.array(p, float) + t
        return fy * c[0] / c[2] + cy, fx * c[1] / c[2] + (1919 - cx)
    predicted = [to_px((x, y, z), r_old, t_old) for x, y in deck4]
    want = (sum(x for x, _ in deck4) / 4.0, sum(y for _, y in deck4) / 4.0)
    rays_now = normalized_upright(detected, lens)
    seen = [ray_to_plane(r_old.tolist(), t_old.tolist(), xn, yn, z) for xn, yn in rays_now]
    at = (sum(x for x, _ in seen) / 4.0, sum(y for _, y in seen) / 4.0)
    print(f'marker id {mid}: its center reads ({at[0]:.0f}, {at[1]:.0f}) mm at z {z:g}; '
          f'the {args.cube} placement puts it at ({want[0]:.0f}, {want[1]:.0f})')
    try:
        matched = match_corners(predicted, detected, max_px=40.0)
    except ValueError as e:
        print(f'not matched: {e}')
        return 1
    # The cube's turn on the sheet comes from the camera (2026-12-09: 3.1 deg
    # by hand, 4.5 px of corner residual until it was modelled); its position
    # does not, that is the corner on the dot. The turn is about that corner.
    corner = by_grid[CUBE_CORNER_DOT[args.cube]]
    on_plane = [ray_to_plane(r_old.tolist(), t_old.tolist(), xn, yn, z)
                for xn, yn in normalized_upright(matched, lens)]
    turn = turn_between(deck4, on_plane)
    print(f'cube turned {math.degrees(turn):+.1f} deg against the grid (modelled about the corner dot)')
    deck4 = rotate_about(deck4, corner, turn)
    rec['raised'] = [r for r in rec.get('raised', []) if r['side'] != args.cube] + [{
        'side': args.cube, 'id': mid, 'z_mm': z, 'px': [list(p) for p in matched],
        'deck_mm': [list(p) for p in deck4], 'cube_height_mm': args.cube_height,
        'marker_side_mm': args.marker_side, 'cube_size_mm': args.cube_size,
        'turn_deg': round(math.degrees(turn), 2)}]
    img = [tuple(d['px']) for d in rec['dots']]
    obj = [(d['deck_mm'][0], d['deck_mm'][1], -plate) for d in rec['dots']]
    for r in rec['raised']:
        img += [tuple(p) for p in r['px']]
        obj += [(x, y, r['z_mm']) for x, y in r['deck_mm']]
    rays = np.array(normalized_upright(img, lens), dtype=np.float64)
    ok, rv, tv = cv2.solvePnP(np.array(obj, dtype=np.float64), rays, np.eye(3), None)
    r_new, _ = cv2.Rodrigues(rv)
    t_new = tv.ravel()
    proj, _ = cv2.projectPoints(np.array(obj, dtype=np.float64), rv, tv, np.eye(3), None)
    resid = fx * np.hypot(*(proj.reshape(-1, 2) - rays).T)
    center = -r_new.T @ t_new
    print(f'marker id {mid} on the {args.cube} side, {len(rec["raised"])} raised placement(s) on record')
    print(f'reprojection: dots {resid[:len(rec["dots"])].mean():.2f} px, '
          f'cube corners {resid[len(rec["dots"]):].mean():.2f} px (max {resid[len(rec["dots"]):].max():.2f})')
    print(f'camera: x {center[0]:+.1f} y {center[1]:+.1f} mm, {center[2] + plate:.0f} mm over the wood '
          f'(was x {rec["camera_mm"]["x"]:+.1f} y {rec["camera_mm"]["y"]:+.1f})')
    for p in ((70.0, 85.0, 110.0), (70.0, -85.0, 110.0), (70.0, 85.0, 60.0)):
        c = r_old @ np.array(p) + t_old
        x, y = ray_to_plane(r_new.tolist(), t_new.tolist(), c[0] / c[2], c[1] / c[2], p[2])
        print(f'  the pixel that read {p[:2]} at z {p[2]:g} now reads ({x:.1f}, {y:.1f}): '
              f'{math.dist((x, y), p[:2]):.1f} mm of correction')
    cube_px = float(resid[len(rec['dots']):].mean())
    if cube_px > 1.5:
        print(f'NOT SAVED: the cube corners miss by {cube_px:.1f} px (over 1.5): the cube is off '
              f'its dot, or leaning, or a measurement is wrong')
        return 1
    if not args.save:
        print('not saved (add --save)')
        return 0
    rec['pose']['R'] = r_new.tolist()
    rec['pose']['t_mm'] = t_new.tolist()
    rec['camera_mm'] = {'x': round(float(center[0]), 1), 'y': round(float(center[1]), 1),
                        'over_wood': round(float(center[2] + plate), 1),
                        'reprojection_px': round(float(resid.mean()), 2)}
    rec['pose']['solved_with'] = 'wood dots plus raised cube markers'
    with open(path, 'w') as f:
        json.dump(rec, f, indent=1)
        f.write('\n')
    print(f'saved: {path}')
    return 0


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--check', metavar='JSON', default=None,
                    help='only compare the dots against this saved calibration: did the camera move?')
    ap.add_argument('--cube', choices=('left', 'right'), default=None,
                    help='add the ArUco cube on this side as a raised plane to the saved calibration')
    ap.add_argument('--cube-height', type=float, default=None, help='cube top over the wood, mm')
    ap.add_argument('--marker-side', type=float, default=None, help="the up marker's black square, mm")
    ap.add_argument('--cube-size', type=float, default=None,
                    help='edge of the cube top, mm: the marker center sits half of it from the corner')
    ap.add_argument('--calibration', default=None, help='for --cube: default the newest deck_*.json')
    ap.add_argument('--spacing', type=float, help='mm between dots')
    ap.add_argument('--fwd-left', type=float,
                    help='mm forward from the axis-mark line to the left end dot of row 0')
    ap.add_argument('--fwd-right', type=float,
                    help='mm forward from the axis-mark line to the right end dot of row 0')
    ap.add_argument('--plate', type=float, help='D: plate thickness, mm')
    ap.add_argument('--lens-height', type=float, default=None, help='E: lens over the wood, mm')
    ap.add_argument('--save', action='store_true', help='write calibration/deck_<date>.json')
    args = ap.parse_args(argv)
    if args.cube is not None:
        if None in (args.cube_height, args.marker_side, args.cube_size):
            ap.error('--cube needs --cube-height, --cube-size and --marker-side (all measured)')
        return add_cube(args)
    if args.check is None and None in (args.spacing, args.fwd_left, args.fwd_right, args.plate):
        ap.error('--spacing, --fwd-left, --fwd-right and --plate are needed to calibrate')

    import cv2
    sys.path.insert(0, os.path.join(REPO, 'soma_driver'))
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from soma_driver.homography import fit_homography
    from arm_side_view import IMU_TO_CAM, imu_to_camera
    from aim_view import tilt_deg

    frame, accel, lens = capture()
    h, w = frame.shape[:2]
    box, dots = find_sheet_and_dots(frame)
    indices = index_grid(dots)
    if args.check is not None:
        with open(args.check) as f:
            saved = json.load(f)
        moved = drift(saved['dots'], indices, dots)
        px = [m for m, _, _ in moved]
        from soma_driver.homography import HomographyCalibration
        cal = HomographyCalibration.from_dict(saved['homography'])
        mm = [math.dist(cal.pixel_to_deck(*now), deck) for _, deck, now in moved]
        pitch, roll = tilt_deg(imu_to_camera(accel, IMU_TO_CAM), 'ccw')
        print(f'{len(moved)} dots against {args.check}: shift mean {sum(px) / len(px):.1f} px, '
              f'max {max(px):.1f} px; on the deck mean {sum(mm) / len(mm):.2f} mm, max {max(mm):.2f} mm')
        print(f'IMU: pitch {pitch:.1f} deg, roll {roll:+.1f} deg (saved {saved["imu_deg"]["pitch"]}, '
              f'{saved["imu_deg"]["roll"]:+})')
        ok = max(mm) < 2.0
        print('UNMOVED: the calibration holds' if ok else
              'MOVED: recalibrate before trusting a pixel (or put the camera back)')
        return 0 if ok else 1
    deck = deck_points(indices, args.spacing, args.fwd_left, args.fwd_right)

    def fit(img, dk):
        return fit_homography(img, dk, image_size=(w, h), deck_z_mm=DECK_Z_MM,
                              date=time.strftime('%Y-%m-%d'),
                              source='scripts/deck_calibrate.py, notebook dot grid on the wood')
    cal = fit(dots, deck)
    loo = leave_one_out(dots, deck, fit)
    center, reproj_px, rot, tvec = camera_pose(dots, deck, -args.plate, lens)
    pitch, roll = tilt_deg(imu_to_camera(accel, IMU_TO_CAM), 'ccw')

    print(f'dots found: {len(dots)}  grid: {len({c for c, _ in indices})} columns x '
          f'{len({r for _, r in indices})} rows')
    print(f'homography: in-fit rms {cal.rms_error_mm:.2f} mm; leave-one-out mean '
          f'{sum(loo) / len(loo):.2f} mm, max {max(loo):.2f} mm')
    lens_over_wood = center[2] + args.plate
    line = (f'camera: x {center[0]:+.0f} mm, y {center[1]:+.0f} mm, {lens_over_wood:.0f} mm over '
            f'the wood (solvePnP, reprojection {reproj_px:.2f} px)')
    if args.lens_height is not None:
        line += f'; tape says {args.lens_height:.0f} ({lens_over_wood - args.lens_height:+.0f})'
    print(line)
    print(f'IMU: pitch {pitch:.1f} deg, roll {roll:+.1f} deg')

    os.makedirs(OUT_DIR, exist_ok=True)
    view = frame.copy()
    for (u, v), (c, r), e in zip(dots, indices, loo):
        color = (0, 200, 0) if e < 2 else (0, 200, 255) if e < 5 else (0, 0, 255)
        cv2.circle(view, (round(u), round(v)), 9, color, 2)
        cv2.putText(view, f'{c},{r}', (round(u) + 10, round(v) - 8),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, color, 1)
    x, y, bw, bh = box
    pad = 40
    crop = view[max(0, y - pad):y + bh + pad, max(0, x - pad):x + bw + pad]
    img_path = os.path.join(OUT_DIR, 'deck_grid.jpg')
    cv2.imwrite(img_path, crop)
    print(f'annotated sheet: {img_path} (green under 2 mm, orange under 5, red beyond)')

    record = {
        'date': time.strftime('%Y-%m-%d %H:%M'),
        'homography': cal.to_dict(),
        'image_size': [w, h],
        'frame': '1080p ISP turned 90 deg counterclockwise (1080x1920), median of 7 frames',
        'plane': f'the wood, {args.plate} mm under the plate top',
        'inputs': vars(args),
        'dots': [{'px': [round(u, 2), round(v, 2)], 'grid': [c, r],
                  'deck_mm': [round(dx, 1), round(dy, 1)], 'loo_error_mm': round(e, 2)}
                 for (u, v), (c, r), (dx, dy), e in zip(dots, indices, deck, loo)],
        'leave_one_out_mm': {'mean': round(sum(loo) / len(loo), 2), 'max': round(max(loo), 2)},
        'camera_mm': {'x': round(center[0], 1), 'y': round(center[1], 1),
                      'over_wood': round(lens_over_wood, 1), 'reprojection_px': round(reproj_px, 2)},
        'imu_deg': {'pitch': round(pitch, 1), 'roll': round(roll, 1)},
        'pose': {'R': rot, 't_mm': tvec, 'convention': 'robot point p (mm, z from the plate top) '
                 'to camera: R p + t, on undistorted normalized UPRIGHT rays'},
        'lens_raw_1080p': {'fxfycxcy': [round(v, 3) for v in lens[0]], 'dist': lens[1]},
    }
    out = os.path.join(OUT_DIR, 'deck.json')
    with open(out, 'w') as f:
        json.dump(record, f, indent=1)
    if args.save:
        out = os.path.join(REPO, 'calibration', f'deck_{time.strftime("%Y-%m-%d")}.json')
        with open(out, 'w') as f:
            json.dump(record, f, indent=1)
            f.write('\n')
    print(f'record: {out}')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
