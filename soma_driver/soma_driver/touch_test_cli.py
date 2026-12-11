"""Bench CLI for v0.3: step through IK points and log error in mm.

    ros2 run soma_driver soma_touch_test --arm left
    ros2 run soma_driver soma_touch_test --arm left --points 60,60 70,90,60

A point is x,z on the arm's lane or x,y,z, in mm (robot frame).

This tool NEVER arms the driver. It checks that /joint_states reads 0.0
on every joint of the selected arm before moving, steps one point per
ENTER, and returns the arm home on q, Ctrl-C, EOF, or any error.
"""
import signal
import sys
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import JointState

from .handoff import plan_handoff, run_handoff
from .kinematics import MODEL
from .player import fresh_input
from .sign_check import not_at_zero
from .touch_test import (CAMERA_LATEST, UnwindInterrupted, arm_home, camera_is_live, camera_tip,
                         parse_cli, plan_dabs, plan_trials, read_camera, results_dir, run_dabs,
                         run_trials, summarize, write_csv)

READY_TIMEOUT_S = 5.0


def _as_interrupt(signum, frame):
    raise KeyboardInterrupt


class TouchTestNode(Node):
    def __init__(self) -> None:
        super().__init__('soma_touch_test')
        self.pub = self.create_publisher(JointState, 'soma/command', 10)
        self.state: dict[str, float] | None = None
        self._sub = self.create_subscription(
            JointState, 'joint_states', self._on_state, 10)

    def _on_state(self, msg: JointState) -> None:
        self.state = dict(zip(msg.name, msg.position))

    def publish_pose(self, pose: dict[str, float]) -> None:
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = list(pose.keys())
        msg.position = [float(v) for v in pose.values()]
        self.pub.publish(msg)

    def wait_ready(self, timeout: float = READY_TIMEOUT_S) -> str | None:
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self.pub.get_subscription_count() > 0 and self.state is not None:
                self.destroy_subscription(self._sub)
                return None
        if self.pub.get_subscription_count() == 0:
            return 'nobody listens on /soma/command: is the driver running?'
        return f'no /joint_states within {timeout:g} s: is the driver running?'


def main() -> None:
    options = parse_cli(sys.argv[1:])
    print(f'kinematic model: {MODEL}')
    try:
        if options.handoff:
            trials = plan_handoff(options.arm, options.take, options.drop)
        elif options.dab is not None:
            trials = plan_dabs(options.arm, options.dab, options.surface, options.pen,
                               options.box_near, phi_deg=options.tilt, y_mm=options.y)
        else:
            trials = plan_trials(options.arm, options.parsed_points, phi_deg=options.tilt,
                                 lean_deg=options.lean)
    except ValueError as exc:
        print(f'REFUSED, nothing was commanded: {exc}')
        sys.exit(2)

    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, _as_interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = TouchTestNode()
    planned_joints = tuple(arm_home(options.arm).keys())
    walking = False
    results = []
    try:
        problem = node.wait_ready()
        if problem is None:
            off = not_at_zero(node.state, planned_joints)
            if off:
                problem = ('not at 0.0 on /joint_states: ' + ', '.join(off)
                           + '. Bring the arm home (soma_primitives home), '
                           'then run this again.')
        if problem is not None:
            print(f'REFUSED, nothing was commanded: {problem}')
            sys.exit(2)
        walking = True
        if options.handoff:
            done = run_handoff(trials, node.publish_pose, time.sleep, fresh_input, print,
                               dwell=options.dwell)
            print('\nhanded off and let go: arm back home.' if done else '\nno hand-off made.')
            return
        if options.dab is not None:
            dabs = run_dabs(trials, options.arm, node.publish_pose, time.sleep,
                            fresh_input, print, dwell=options.dwell, step=options.step,
                            pen_mm=options.pen)
            print(f'\n{dabs} dab(s) made. Now measure the dots: scripts/dot_locate.py on the host.')
            return
        camera = None
        if not options.no_camera:
            if camera_is_live(read_camera, time.time):
                print('measuring with the column camera (marker_pose.py --watch): nothing to type')
                camera = lambda: camera_tip(read_camera, time.sleep, time.time, time.time())  # noqa: E731
            else:
                print(f'no fresh fingertip in {CAMERA_LATEST}: start marker_pose.py --watch on the '
                      'host (with --save-rest done) to measure with the camera; you will type '
                      'the measurements')
        results = run_trials(
            trials, options.arm, node.publish_pose, time.sleep,
            fresh_input, print, dwell=options.dwell, camera=camera)
    except UnwindInterrupted:
        print('\ninterrupted twice: the arm is NOT home.')
        sys.exit(130)
    except KeyboardInterrupt:
        if walking:
            print('\ninterrupted: arm returned home.')
        else:
            print('\ninterrupted before the walk began: nothing was commanded.')
        sys.exit(130)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    print()
    print(summarize(results))
    if results:
        stamp = datetime.now().strftime('%Y-%m-%d_%H%M')
        out_path = options.csv or results_dir() / f'touch_test_{stamp}_{options.arm}.csv'
        write_csv(out_path, results)
        print(f'csv written to {out_path}')


if __name__ == '__main__':
    main()
