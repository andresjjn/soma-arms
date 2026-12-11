# Next session: the plan for 2026-12-11

The record is `docs/log.md`. Delete items here once done and logged.

## State

- `v0.2` tagged 2026-10-27. v0.3 (click a point, touch it within 5 mm,
  10 of 10, again after a power cycle) is open.
- Inverse kinematics: the math is done (10,000 random poses, both arms,
  none lost; FK and URDF agree). Accuracy is not: the left arm read 7.3,
  11.2 and 6.7 mm off by the card on 2026-12-10, at three points only;
  the right arm has not been tried at a combined pose.
- J1 is right (the card turned about y within 0.3 deg of the model). The
  error lives in the shoulder, elbow and wrist: the card leans 2.6 to
  3.9 deg more than the model says.
- Nothing connects a click to the arm yet: `homography.point_to_pose` has
  no caller.

## Today, in order

1. Fix what the Jetson's reboot showed: `/tmp/soma_cam` is wiped, so the
   container's mount goes dead and the rest reference is lost; the touch
   test's CSV is written inside the container and dies with it. Both move
   to a folder that persists.
2. Is the tip really high, or does the card read high? Arm at a point,
   the box slid under the fingertip by hand: the gap answers, with no
   ruler and no force. Nothing is corrected before this.
3. Left arm, 12 points over the reach, the camera measuring by itself.
   Fit the correction on 8, check it on the other 4. Pass: those 4 within
   5 mm. A constant shift first (on the three points of 2026-12-10 it
   leaves 1.7 to 3.8 mm, fitted on those same points); joint zeros only
   if the shift fails.
4. The same on the right arm.
5. The click: camera image to `point_to_pose` to the arm, behind both
   gates and an ENTER.

## After

- The deck: three pockets along a lane no longer fit (z 60: left x 43 to
  107, right -19 to 107). Lay them across; cardboard before laser.
- v0.3's acceptance run, then the tag. v0.4 does not start before it.
