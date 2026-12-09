#!/usr/bin/env python3
"""Live aiming view for the OAK-D Lite: a grid and the camera's tilt.

Run on the Jetson host with its system Python (depthai 2.32, OpenCV),
outside the driver's container. It only reads the camera and its IMU:
no driver, no gate, no servo.

    python3 scripts/aim_view.py                  # raw frames, as they come
    python3 scripts/aim_view.py --rotate cw      # turned for a rolled mount
    # on the Mac: ssh -N -L 8092:localhost:8092 jetson, then open http://localhost:8092

Made for the column mount of 2026-12-09: the camera rides on the robot's
own column, so once it is aimed and calibrated the pixel-to-deck
homography survives between sessions as long as the mount does not move.
The overlay is a thirds grid, the center cross, and two numbers from the
OAK's accelerometer:

  PITCH  how far the optical axis looks below the horizontal (90 = straight
         down). Steeper means more mm per pixel along the lanes and less
         of the arms hiding each other.
  ROLL   how far the picture's horizon is turned, after --rotate. 0 is
         level; it is what to zero while tightening the mount.

Write both numbers down when the mount is tight: they are how to put the
camera back if it is ever knocked. `q` + Enter quits.

Only the pure helpers sit at module level, so the tests import this file
without a camera, numpy or OpenCV.
"""
import argparse
import math
import os
import select
import sys
import time

PORT = 8092
ROTATIONS = ('none', 'cw', 'ccw', '180')


def turn_vector(dx: float, dy: float, rotate: str) -> tuple[float, float]:
    """A direction in raw image pixels (x right, y down) after the frame is
    turned like cv2.rotate does."""
    if rotate == 'none':
        return dx, dy
    if rotate == 'cw':
        return -dy, dx
    if rotate == 'ccw':
        return dy, -dx
    if rotate == '180':
        return -dx, -dy
    raise ValueError(f'unknown rotation {rotate!r}: expected one of {ROTATIONS}')


def tilt_deg(up_cam, rotate: str = 'none') -> tuple[float, float]:
    """(pitch, roll) in degrees from 'up' in the camera frame (x right,
    y down, z forward). Pitch is positive when the camera looks down; roll
    is the angle of the picture's up from straight up, positive clockwise
    on screen."""
    n = math.sqrt(sum(v * v for v in up_cam))
    if n < 1e-6:
        raise ValueError('no gravity reading')
    pitch = math.degrees(math.asin(max(-1.0, min(1.0, -up_cam[2] / n))))
    ux, uy = turn_vector(up_cam[0], up_cam[1], rotate)
    if math.hypot(ux, uy) < 1e-6 * n:
        return pitch, 0.0           # straight down: no horizon to level
    roll = math.degrees(math.atan2(ux, -uy))
    return pitch, roll


def open_camera(rotate: str):
    import cv2
    import depthai as dai
    p = dai.Pipeline()
    cam = p.create(dai.node.ColorCamera)
    cam.setBoardSocket(dai.CameraBoardSocket.CAM_A)
    cam.setResolution(dai.ColorCameraProperties.SensorResolution.THE_1080_P)
    cam.setIspScale(1, 2)
    cam.setFps(10)
    imu = p.create(dai.node.IMU)
    imu.enableIMUSensor(dai.IMUSensor.ACCELEROMETER_RAW, 50)
    imu.setBatchReportThreshold(1)
    imu.setMaxBatchReports(10)
    for name, out in (('rgb', cam.isp), ('imu', imu.out)):
        x = p.create(dai.node.XLinkOut)
        x.setStreamName(name)
        out.link(x.input)
    device = dai.Device(p)
    q_rgb = device.getOutputQueue('rgb', 2, False)
    q_imu = device.getOutputQueue('imu', 50, False)
    turn = {'cw': cv2.ROTATE_90_CLOCKWISE, 'ccw': cv2.ROTATE_90_COUNTERCLOCKWISE,
            '180': cv2.ROTATE_180}.get(rotate)

    def read():
        accel = []
        while True:
            m = q_imu.tryGet()
            if m is None:
                break
            accel += [(k.acceleroMeter.x, k.acceleroMeter.y, k.acceleroMeter.z)
                      for k in m.packets]
        f = q_rgb.tryGet()
        frame = None
        if f is not None:
            frame = f.getCvFrame()
            if turn is not None:
                frame = cv2.rotate(frame, turn)
        return frame, accel
    return device, read


def draw(frame, tilt):
    import cv2
    view = frame.copy()
    h, w = view.shape[:2]
    for i in (1, 2):
        cv2.line(view, (w * i // 3, 0), (w * i // 3, h), (200, 200, 200), 1)
        cv2.line(view, (0, h * i // 3), (w, h * i // 3), (200, 200, 200), 1)
    cv2.line(view, (w // 2 - 20, h // 2), (w // 2 + 20, h // 2), (0, 255, 255), 2)
    cv2.line(view, (w // 2, h // 2 - 20), (w // 2, h // 2 + 20), (0, 255, 255), 2)
    text = 'no IMU yet' if tilt is None else f'PITCH {tilt[0]:5.1f} deg   ROLL {tilt[1]:+5.1f} deg'
    for color, width in (((0, 0, 0), 4), ((255, 255, 255), 1)):
        cv2.putText(view, text, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, color, width + 1)
    return view


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--rotate', choices=ROTATIONS, default='none',
                    help='turn every frame like cv2.rotate (default: none)')
    ap.add_argument('--port', type=int, default=PORT)
    args = ap.parse_args(argv)

    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    from arm_side_view import IMU_TO_CAM, imu_to_camera
    from hand_gripper import _web_view
    publish = _web_view(args.port)
    print(f'view on localhost:{args.port}; from the Mac: '
          f'ssh -N -L {args.port}:localhost:{args.port} jetson. q + Enter quits.', flush=True)
    device, read = open_camera(args.rotate)
    recent, tilt, last_print = [], None, 0.0
    try:
        while True:
            frame, accel = read()
            recent = (recent + accel)[-50:]                # about one second
            if recent:
                mean = tuple(sum(s[i] for s in recent) / len(recent) for i in range(3))
                tilt = tilt_deg(imu_to_camera(mean, IMU_TO_CAM), args.rotate)
                if time.time() - last_print > 2.0:
                    print(f'pitch {tilt[0]:.1f} deg, roll {tilt[1]:+.1f} deg', flush=True)
                    last_print = time.time()
            if frame is not None:
                publish(draw(frame, tilt))
            if select.select([sys.stdin], [], [], 0)[0]:
                if sys.stdin.readline().strip().lower() in ('q', 'quit'):
                    return 0
            time.sleep(0.03)
    except KeyboardInterrupt:
        return 0
    finally:
        device.close()


if __name__ == '__main__':
    raise SystemExit(main())
