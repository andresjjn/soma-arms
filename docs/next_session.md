# Next session: where 2026-12-10 left off

The record is `docs/log.md`. Delete items here once done and logged.

## State

- `v0.2` tagged 2026-10-27. v0.3 (touch a point within 5 mm) is open.
- The kinematic model was rebuilt on 2026-12-10 on the axes the column
  camera measured: J1 swings the arm forward, the shoulder, elbow and
  wrist pitch swing it sideways. Not yet checked on the metal at a pose
  that combines J1 with the others.
- Jetson: close gate 1 when no motion is planned
  (`bash scripts/jetson_driver.sh closed`).

## Pending, in order

1. Camera check of the model at the touch test's own poses: card on the
   gripper, `marker_pose.py --watch` running, the touch test walking the
   left arm to (60, 81, 60), (70, 81, 60), (80, 81, 60) in step mode;
   predicted against measured card position. Then the same on the right.
   This also decides the joint scales the camera read on 2026-12-10
   (shoulders 0.86 real radian per commanded radian): SERVO_MAP changes
   only if the error at these poses is over the 5 mm budget in the
   direction the scale predicts.
2. The touch test, then the dab test, on both arms.
3. Redraw the v0.3 deck from `scripts/workspace_map.py`: the three
   pockets along a lane at -70, 0, +70 no longer fit, an arm reaches an
   area around its lane.
4. Debts: the PCA9685 clock check (`scripts/pwm_clock_check.py`); gear
   play (about 7 mm at rest on the left arm), approach from a fixed side
   if the touch test needs it.
