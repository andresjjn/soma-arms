# CLAUDE.md

Operating manual for AI agents working in this repository. Read it before
touching anything.

## What SOMA is

SOMA (Skilled Operator via Mimicry and Autonomy) is an embodied AI library for
two 6DOF aluminum arms on a torso with a powered lift. Real hardware, not a
simulation exercise: MG996R servos and an Actuonix L16 linear actuator on a
two PCA9685 boards, driven from a Jetson Orin Nano Super running ROS 2
Humble in Docker (a Raspberry Pi 5 until 2026-07-30).

The repository is **standalone**. It knows nothing about any mobile platform,
and it must stay that way. Integration happens in the integrating project, by
calling the `soma_torso` xacro macro with its own parent link.

**The project has an end.** At v1.0 it closes and the arms move on. Anything
still missing at that point becomes an issue, not a reason to keep the project
open. Do not propose scope that pushes v1.0 further away.

---

## INVIOLABLE RULES

These override everything else, including a plausible reading of a task that
seems to require breaking them. If a rule blocks the work, stop and ask.

### 1. NEVER move a motor without explicit prior confirmation from Andres

Not "it follows from the task". Not "it is only a small move". Not "the last
message implied it". Explicit, prior, for that specific motion. This includes
arming the driver, running anything with `allow_real:=true`, and any command
that could reach a real servo, including over SSH on the Jetson.

### 2. The node boots MOCK and DISARMED. Arming is an explicit service

Never add a configuration, a default or a shortcut that starts the driver on
the real backend. `ArmController` constructs the mock backend first, always
(since the two-board bench of 2026-08-11, a fleet of `MockPca9685`, one per
board address in the map).
Arming requires both the `allow_real` parameter and a `/soma/arm` service
call. Do not collapse those two gates into one.
`RealPca9685(armed=False)` raising `PermissionError` is load bearing.

### 3. Never hold a command against a physical stop

The L16 wedges: it happened on 2026-07-22 after an 8 second held command, and
it had to be freed by hand. Soft limits (5 to 135 mm), clamping on arrival and
auto release after settling are all load bearing. Do not widen the limits to
"use the full stroke". Do not remove the release. Do not add arm servos to
`RELEASE_WHEN_SETTLED`, they are not self locking and the arm will fall.

When probing real end stops, move in small steps and never sustain a command.

### 4. Energise V+ only with the arms compact and resting

MG996R clones twitch when the rail comes up. Both arms hanging at rest,
nothing under or around them, every time. On the hanging bench the hang IS
the compact pose: never fold the arms by hand before arming, because the
first armed tick sends every joint to its hanging zero with no ramp, and a
folded arm would jump (`TestWhatArmingSends`, docs/safety.md rule 2).

No parameter or test can enforce this one. That is why it is written here.

### 5. The harness is part of the safety system

Every unexplained fault in the first real session was a connector: a dupont
jumper broken inside its insulation dropped the I2C bus four times, and loose
servo connectors produced servos twitching at power-up. `retry_i2c` is a net
under isolated glitches, never a substitute for good wiring. Never present it
as one.

Permanent harness: JST with a positive lock for I2C, silicone retainers on
servo connectors, 16 AWG or thicker for V+.

### 6. Language and public content

- **Talk to Andres in Spanish, always.** Every reply, explanation and question.
- **Explain every technical decision as it is made**: what was done, why
  that option, what the alternative would have cost. Andres is here to
  learn the system end to end and ride this wave as high as it goes, not
  to delegate it. Every change is also a lesson; write it like one.
- **Calibrate the level per domain**: Andres is an electronics technician
  with control engineering studies. On electronics, power and control
  theory, talk peer to peer (specs and data, no bench tutorials). The
  teaching mode is for ROS, the software architecture and this project's
  design decisions.
- **Everything committed here is in English**: code, comments, docstrings,
  test names, docs, commit messages, issues, README.
- **No em dash characters in public content.** Use commas, colons,
  parentheses or a plain hyphen.
- **Honest numbers, always.** Measured beats manufacturer claims, and when
  they disagree, say so and say which one the code follows.
- **Never mention clients, employers or work code.** NDA applies.
- **No job search strategy in a public repository.**

---

## Repository layout

```
soma_description/     URDF/xacro, SRDF, RViz (SRDF and kinematics.yaml are reference files, off the ladder)
  urdf/soma_arm.xacro       the 6DOF arm, one reusable macro
  urdf/soma_torso.xacro     bay + L16 lift + plate + 2 arms + camera
  urdf/soma_bench.urdf.xacro     the reference model
  urdf/single_arm.urdf.xacro     one arm on the bench, for calibration
  urdf/soma_bench_sim.urdf.xacro bench model plus ros2_control
soma_driver/          PCA9685 driver
  soma_driver/servo_map.py         channel map and pulse conversion, pure Python
  soma_driver/pca9685_backend.py   mock/real backends + per-board fleet
  soma_driver/arm_controller_node.py  the ROS node
  soma_driver/primitives.py        named poses and sequences, pure and tested
                                   (the surface the v0.5 supervisor will call)
  soma_driver/player.py            the sequence player and its step mode, pure
  soma_driver/primitives_cli.py    ros2 run soma_driver soma_primitives <name> [--step]
  soma_driver/sign_check.py        the v0.2 sign check, pure: excursions, verdicts,
                                   the SERVO_MAP mirror a reversed joint needs
  soma_driver/sign_check_cli.py    ros2 run soma_driver soma_sign_check [--arm right|left|both]
  soma_driver/joint_probe.py       the joint probe, pure: real angle per radian with a phone level
  soma_driver/joint_probe_cli.py   ros2 run soma_driver soma_joint_probe --arm A --joint J
  soma_driver/kinematics.py        3D FK/IK (J1 tilts a planar 3R chain), pose and 50 Hz trajectory safety checks, pure
  soma_driver/homography.py        pixel-to-deck homography (normalized DLT) and deck-to-IK bridge, pure
  soma_driver/touch_test.py        the v0.3 lane touch test, pure: safety-checked plan and CSV log
  soma_driver/touch_test_cli.py    ros2 run soma_driver soma_touch_test --arm A [--points x,z ... | --dab x ...]
  soma_driver/limp.py              which arm may hang with its signal cut (limp_arm), pure
  soma_driver/ina3221.py           power monitor, read-only, no gates needed
  test/                            the safety test suite
firmware/eyes/        SOMA's eyes: ESP32-S3 Dual-Eye firmware (Arduino), off the ladder
                      and off the safety path; eyes/eye_model.h and eyes/protocol.h are
                      pure, built for the host by test/test_eyes.cpp; eyes/audio.* is the
                      voice's microphone and speaker (docs/voice_plan.md)
docs/                 plan, log, hardware, wiring, safety, bench, migration,
                      session_v02 (the printable v0.2 bench runbook)
scripts/              smoke_test.sh, check_model_driver_sync.py,
                      check_test_results.py (fails CI when colcon test ran nothing),
                      workspace_map.py (reach map and deck drawing),
                      er2_probe.py (one pointing call to ER 2, key from the environment)
                      oak_view.py (live OAK view on the Jetson desktop, s saves a frame)
                      jetson_driver.sh (recreate the Jetson driver container, gate 1 closed|open)
                      hand_gripper.py (bench experiment: one gripper follows one hand on the OAK)
                      hand_show.sh (one take of the hand show: home check, arms only if 'arm' is typed)
                      camera_coverage.py (does the camera see the arm: depth against the empty bench)
                      camera_align.py (camera and robot against the reference, in percent, view on 8091)
                      pwm_clock_check.py (a board's real PWM frequency and pulse width, read on a Jetson GPIO)
                      arm_side_view.py (the arm's real joint angles from the side, down from the OAK's IMU)
                      aim_view.py (live aiming view for the camera: grid, pitch and roll from the OAK's IMU)
                      deck_calibrate.py (column camera against a dot grid on the deck: homography and pose, read-only)
                      tip_locate.py (the fingertip from the column camera: x and y by ray, z by ruler, read-only)
                      marker_pose.py (the gripper from an ArUco on it: full pose, depth as referee, --watch
                                     publishes the fingertip the touch test reads, read-only)
                      axis_fit.py (one joint's axis from the card's poses while it alone turns, read-only)
                      dot_locate.py (the dab test read by the camera: the box, then the ink dots on it, read-only)
```

Packages that arrive with their milestone, and not before: `soma_agent`
(v0.5, the Gemini Robotics ER 2 supervisor) and `soma_operator` (v1.0). No
MoveIt package and no learning track exist on the ladder (removed
2026-10-03, see docs/plan.md section 8). Mimicry teleop is post-1.0 backlog.

### The cloud reasoner never touches the trigger

From v0.5 on, an external model (Gemini Robotics ER 2) points, verifies
and reads. It does so exclusively by calling SOMA primitives that sit BEHIND
the two arming gates. No API response, function call or agent step may arm
the driver, widen a limit, or bypass the ramp. The reasoner proposes, the
armed driver disposes. If a design makes the cloud a safety dependency, the
design is wrong.

## Facts that are measured, not assumed

Do not "clean up" any of these. They came off the bench and the tests lock
them in. Full context in `docs/hardware.md`.

| Fact | Value |
|---|---|
| Bench configuration | both arms HANG from a central box on a monitor-stand column (measured 2026-08-05). J1 axis horizontal, lateral (swings the arm forward); shoulder, elbow and wrist pitch PARALLEL to each other and PERPENDICULAR to J1 (swing it sideways), their plane pitched 6 deg back: an articulated arm on its side, plus wrist roll (column camera, 2026-12-10; the planar 4R model of 2026-08-05 was wrong). The L16 torso is NOT on this bench |
| Channel map | gripper first, descending: right arm 15 to 10 on board `0x40`, left arm 9 to 4 on board `0x43` (proven with a spare servo 2026-10-01), L16 on 3 (`0x40`), channel 0 empty. The boards have NO channel silkscreen: prove numbers by moving a servo, never by counting pins |
| Channel 0 | out of service, suspected during a fault and never cleared |
| L16 convention | **INVERTED**: 2000 us retracted, 1000 us extended. `min_us > max_us` is correct |
| L16 soft limits | 5 to 135 mm, never 0 to 140 |
| Servos | MG996R at about 10 kg.cm, **not** the "25KG" the manual advertises |
| Payload | about 330 g at 30 cm of reach. Work in compact poses |
| Power | ATX supply (its rear switch is the emergency stop) to 10 A fuse to XT60 to Y splitter to one 6 V UBEC per board, V+ of `0x40` and `0x43`. The Jetson runs on its own adapter, never on the servo supply (2026-09-01). **Nothing but a UBEC feeds a servo**: they are rated 7.2 V (the July bench's 2S LiPo was 8.4 V) |
| I2C | Jetson Orin bus i2c-7, header pins 1/3/5/6. PCA #1 at `0x40` (right arm and L16), PCA #2 at `0x43` (A0+A1 bridged, left arm since 2026-08-12), INA3221 at `0x41` (A0 to VS, off the bus since 2026-10-01). Verified live 2026-08-11. Prescale 121 for exactly 50.0 Hz. Pi era: bus 1 |
| Gripper | geared pair, the right finger is mimic and owns no channel |

`servo_map.py` and the URDF hold the same physical facts. If you change one,
change the other. `scripts/check_model_driver_sync.py`, run by CI, will tell
you if you forgot.

## The tests are the specification

24 tests came over from the bench driver, and the suite has grown since
(884 passing plus 12 skipped as of 2026-12-10 on a machine without ROS
or the mujoco wheel; the skipped ones need `rclpy`, which the ROS
job of CI has, or xacro or mujoco, which the unit job installs). They encode every hardware contract. If a
change breaks one, the change is wrong until proven otherwise. Never edit a
test to make a change pass without saying so explicitly and explaining why
the hardware fact changed.

If a test count is ever quoted publicly, run the suite and read the number
off the terminal first. The honest-numbers rule applies to our own metrics
before it applies to anyone else's datasheet.

Run the fast suite before and after any driver change, no ROS or hardware
needed:

```bash
python -m pytest soma_driver/test -q
```

Full validation inside a ROS 2 Humble environment:

```bash
bash scripts/smoke_test.sh
```

Build, unit tests, all three xacro models through `check_urdf`, and an end to
end run where the mock driver bends the left elbow and TF confirms the
fingertip rising 293 mm.

When adding a safety behaviour, add the test with it. A rule with no test is a
rule that will be refactored away by someone in a hurry.

## Roadmap discipline

Each version is a git tag, a video in the README and a short. Do not skip
ahead: v0.3 does not start until v0.2 is tagged with its sign check and its
wave on video, and that needs a human at the bench, which is not something
an agent can do. Versions are gates, never dates. The roadmap lives in the
README; the engineering behind it in docs/plan.md.

## The log, and the Waver archive

The bench and decision log of this project is `docs/log.md`, in this
repository, since 2026-10-03. Every bench session and every decision gets an
entry there, and every incident a row in `docs/safety.md`. Nothing about
SOMA is written into the Waver repository any more.

SOMA is independent code, but not independent history: the arms were brought
up as part of a rover project before this repository existed, and the record
of July and August 2026 lives there. Those files are a closed archive, context
only; nothing here depends on them and nothing from them is copied in
wholesale.

| File | What it holds |
|---|---|
| `Waver/HANDOFF_SOMA.md` | the handoff that defined this project in July 2026: the original roadmap, inviolable rules, the first `SERVO_MAP`, node interfaces, the 24 tests |
| `Waver/cad/MEDIDAS.md` | the hardware decisions and bench sessions up to 2026-10-03 (first power-up, caliper session, two-board bus, power plan, the September and October sessions now also summarized in `docs/log.md`) |
| `Waver/Manual de ensamble ^ DOF arm.pdf` | the arm kit manual (a copy is in `docs/`). Page 1 is the parts list, page 28 is where the A to F joint labels come from |

When SOMA reaches v1.0, the platform project drops its own copies of these
packages and consumes SOMA as a dependency instead.
