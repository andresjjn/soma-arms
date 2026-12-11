#!/usr/bin/env bash
# End to end smoke test for SOMA. Runs inside a ROS 2 Humble environment
# (see docker/Dockerfile) and is the same script CI runs.
#
# It checks, in order:
#   1. the workspace builds
#   2. the driver test suite passes through colcon test, ROS node tests
#      included (channel map, safety rules, golden rule)
#   3. all three xacro models process and are valid URDF
#   4. end to end: the driver in MOCK mode bends the left elbow and TF
#      confirms the geometry measured on 2026-08-05
#
# Nothing here can move a motor: the driver boots on the mock backend and
# is never armed.
set -e
source /opt/ros/humble/setup.bash

WS="${WS:-/ros2_ws}"
OUT="${OUT:-/tmp}"

echo '=== 1/4 colcon build ==='
cd "$WS"
colcon build --symlink-install
source install/setup.bash

echo '=== 2/4 test suite through colcon test (servo map, safety rules, ROS node) ==='
# The same commands as the colcon step of CI. A pytest.xml left by an
# earlier run would satisfy the check, so it goes first.
rm -f build/soma_driver/pytest.xml
colcon test --packages-select soma_driver --event-handlers console_direct+
colcon test-result --verbose
python3 src/soma-arms/scripts/check_test_results.py build/soma_driver/pytest.xml

echo '=== 3/4 xacro and URDF validation of the three models ==='
xacro_run() {
  if command -v xacro >/dev/null; then
    xacro "$1"
  else
    python3 -c 'import sys, xacro; print(xacro.process_file(sys.argv[1]).toxml())' "$1"
  fi
}
SHARE="$(ros2 pkg prefix soma_description)/share/soma_description/urdf"
for m in single_arm soma_bench soma_bench_sim; do
  xacro_run "${SHARE}/${m}.urdf.xacro" > "${OUT}/${m}.urdf"
  if command -v check_urdf >/dev/null; then
    check_urdf "${OUT}/${m}.urdf" > /dev/null
    echo "  ${m}: $(grep -o '<joint' "${OUT}/${m}.urdf" | wc -l) joints, check_urdf OK"
  else
    echo "  ${m}: $(grep -o '<joint' "${OUT}/${m}.urdf" | wc -l) joints (check_urdf not installed)"
  fi
done

echo '=== 4/4 end to end: robot_state_publisher + soma_driver (mock) + TF ==='
# the URDF goes in through a params file: passing it with -p on the command
# line breaks the rcl parser
python3 - "${OUT}" <<'EOF'
import sys
import yaml
out = sys.argv[1]
urdf = open(f'{out}/soma_bench.urdf').read()
yaml.safe_dump(
    {'robot_state_publisher': {'ros__parameters': {'robot_description': urdf}}},
    open(f'{out}/rsp_params.yaml', 'w'))
EOF
ros2 run robot_state_publisher robot_state_publisher \
  --ros-args --params-file "${OUT}/rsp_params.yaml" &
RSP=$!
ros2 run soma_driver arm_controller &
DRV=$!
sleep 6

# Reads the Z of world -> left_arm_tool0. Returns empty instead of failing,
# so a missing transform produces a readable message rather than a bare
# exit code from set -e.
read_z() {
  local line
  line=$(timeout 20 ros2 run tf2_ros tf2_echo world left_arm_tool0 2>/dev/null \
         | grep -m1 'Translation' || true)
  echo "$line" | sed -n 's/.*, \(-\?[0-9.]*\)\].*/\1/p'
}

require_z() {
  if [ -z "$1" ]; then
    echo "FAILED: no transform world -> left_arm_tool0."
    echo "--- topics ---"; ros2 topic list || true
    echo "--- one /joint_states sample ---"
    timeout 10 ros2 topic echo /joint_states --once || true
    kill $RSP $DRV 2>/dev/null || true
    exit 1
  fi
}

echo '--- initial pose (both arms hanging at zero) ---'
Z0=$(read_z)
require_z "$Z0"
echo "  tool0 z initial = ${Z0} (expected ~0.041: the measured 40 mm, 2026-12-09)"

echo '--- command: left elbow to -2.5 rad, clamped to its -1.8850 soft limit ---'
# Three samples, not --once: --once exits 0.1 s after its only sample, and
# a driver that has not matched the publisher yet drops it (DDS discovery
# is not symmetric). The likely cause of the one end to end failure, run
# 37976433906. Every sample sets the same clamped target.
ros2 topic pub --times 3 /soma/command sensor_msgs/msg/JointState \
  "{name: [left_arm_elbow_joint], position: [-2.5]}"
sleep 5

Z1=$(read_z)
require_z "$Z1"
echo "  tool0 z final = ${Z1} (expected ~0.334)"

kill $RSP $DRV 2>/dev/null || true

python3 - "$Z0" "$Z1" <<'EOF'
import sys
z0, z1 = float(sys.argv[1]), float(sys.argv[2])
# Hanging chain below the elbow (caliper, 2026-10-27): fore 0.076 + wrist
# 0.0663 + gripper to tool0 0.0828 = L = 0.2251 m. The -2.5 rad command overshoots and must
# clamp at the measured limit (-1.8850 rad: the calibration of 2026-10-01
# in real radians, scale 0.96 from the joint probe of 2026-10-26), so the
# tool rises L * (1 - cos 1.8850) in the chain's plane, which hangs
# chain_pitch (0.105 rad, the camera of 2026-12-10) back of vertical:
# 0.293 m. The lift proves both the kinematic chain and the soft-limit clamp.
import math
lift = 0.2251 * (1 - math.cos(1.8850)) * math.cos(0.105)
assert abs(z0 - 0.0409) < 0.005, f'initial z {z0} != 0.0409'
assert abs(z1 - (0.0409 + lift)) < 0.005, f'final z {z1} != {0.0409 + lift:.4f}'
assert abs((z1 - z0) - lift) < 0.005, f'elbow bend did not lift the tool {1000*lift:.0f} mm'
print(f'\nSMOKE TEST OK: the left elbow lifted tool0 {1000*(z1-z0):.1f} mm, confirmed by TF')
EOF
