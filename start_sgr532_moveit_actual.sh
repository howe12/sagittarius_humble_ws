#!/usr/bin/env bash
# NXM SGR532 real-arm MoveIt startup entry.
# Verifies candidate driver a6c55b7 + MoveIt ABI-fix overlay + RViz plugin
# before launching; --check performs read-only preflight and exits.

set -eo pipefail

WS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODE="launch"
ALLOW_GESTURE_ACTIVE=0

for arg in "$@"; do
  case "$arg" in
    --check) MODE="check" ;;
    --allow-gesture-active) ALLOW_GESTURE_ACTIVE=1 ;;
    *) echo "Unknown argument: $arg" >&2; exit 2 ;;
  esac
done

export ROS_DOMAIN_ID=12
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_LOCALHOST_ONLY=0

source /opt/ros/humble/setup.bash
source "$WS/install/setup.bash"
source "$WS/install-nxm-abi-fix/setup.bash"

FAIL=0
fail() { echo "FAIL: $*" >&2; FAIL=1; }
ok() { echo "OK: $*"; }

echo "== NXM SGR532 MoveIt actual startup preflight =="
echo "workspace=$WS"
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID RMW_IMPLEMENTATION=$RMW_IMPLEMENTATION ROS_LOCALHOST_ONLY=$ROS_LOCALHOST_ONLY"

# 1. MoveIt packages must resolve to the isolated ABI-fix overlay.
for pkg in moveit_ros_planning moveit_ros_planning_interface moveit_ros_perception moveit_ros_visualization; do
  prefix="$(ros2 pkg prefix "$pkg" 2>/dev/null || true)"
  if [ "$prefix" = "$WS/install-nxm-abi-fix/$pkg" ]; then
    ok "overlay package $pkg -> $prefix"
  else
    fail "package $pkg resolves to '${prefix:-<missing>}', expected '$WS/install-nxm-abi-fix/$pkg'"
  fi
done

viz_lib="$WS/install-nxm-abi-fix/moveit_ros_visualization/lib/libmoveit_motion_planning_rviz_plugin_core.so.2.7.4"
if [ -f "$viz_lib" ]; then
  ok "rebuilt RViz plugin present: $viz_lib"
else
  fail "rebuilt RViz plugin missing: $viz_lib"
fi

# 2. Installed driver/gesture artifacts must be candidate a6c55b7.
check_hash() {
  local rel="$1" expected="$2" path actual
  path="$WS/install/$rel"
  if [ ! -f "$path" ]; then
    fail "missing installed file: $path"
    return
  fi
  actual="$(sha256sum "$path" | awk '{print $1}')"
  if [ "$actual" = "$expected" ]; then
    ok "candidate a6c55b7 hash: $rel"
  else
    fail "hash mismatch: $rel expected=$expected actual=$actual"
  fi
}

check_hash sgr_ros_control/lib/libsgr_ros_control.so 456cce19ee396265dc0c2d481f5135e7b28aecc7334c072c94801f0ecddc69ff
check_hash sdk_sagittarius_arm/lib/sdk_sagittarius_arm/sdk_sagittarius_arm_node 1eccfd3c90cdb254627a4dda4efa41a229351de2e0757fcefbe2ed4d52f8e733
check_hash gesture_bridge/lib/python3.10/site-packages/gesture_bridge/node.py e4ab9da2b3bdd6adf09c8ab5c1579c0bfb875f5367b3450c9661be6f05e03778
check_hash gesture_bridge/lib/python3.10/site-packages/gesture_bridge/policy.py 495ccc5afdfa0b1848126701d35d110f163ae8973f61809e5fca588cc0005ddf
check_hash sagittarius_robot_control/lib/python3.10/site-packages/sagittarius_robot_control/gesture_player.py 92b674bdda5d7d31103f3b92d35db47235be0c921ae1f73d5e86c6725577c191
check_hash sagittarius_descriptions/share/sagittarius_descriptions/urdf/control.urdf.xacro 9d35d06c36fc57ee616bd8fcb7945b4ec03220618499e268ab77e21726047807
check_hash sgr_ros_control/include/sgr_ros_control/sgr_hardware_interface.hpp d01095e4f16c5f552f12f03427e440e6ffa712a61f10d95f17e20cfef1ec4fe8
check_hash sgr_ros_control/include/sgr_ros_control/sgr_safety_utils.hpp fc056243e25b67e69edcebd8f7a3fc9fb81c3c07eb00b6ff74f6c1a7ec57546d

# 3. Arm serial mapping must be present and accessible.
if [ -L /dev/sagittarius_0 ] || [ -e /dev/sagittarius_0 ]; then
  target="$(readlink -f /dev/sagittarius_0 2>/dev/null || true)"
  case "$target" in
    /dev/ttyACM*|/dev/ttyUSB*)
      if [ -r /dev/sagittarius_0 ] && [ -w /dev/sagittarius_0 ]; then
        ok "/dev/sagittarius_0 -> $target (read/write)"
      else
        fail "/dev/sagittarius_0 -> $target is not read/write for $(id -un)"
      fi
      ;;
    *) fail "/dev/sagittarius_0 points to unexpected target: ${target:-<none>}" ;;
  esac
else
  fail "/dev/sagittarius_0 missing; connect/support arm and bind the serial device first"
fi

# 4. No competing robot/MoveIt process and no active gesture control source.
if pgrep -f 'move_group --ros-args' >/dev/null 2>&1 || \
   pgrep -f 'sdk_sagittarius_arm_node' >/dev/null 2>&1 || \
   pgrep -f 'ros2_control_node' >/dev/null 2>&1; then
  fail "existing MoveIt/SDK/ros2_control process is running; stop it before launching"
else
  ok "no existing MoveIt/SDK/ros2_control process"
fi

if pgrep -f 'gesture_bridge_node' >/dev/null 2>&1 || \
   pgrep -f 'sagittarius_robot_control.gesture_player' >/dev/null 2>&1; then
  if [ "$ALLOW_GESTURE_ACTIVE" -eq 1 ]; then
    echo "WARN: gesture services are active; allowed only by explicit operator decision" >&2
  else
    fail "gesture-bridge/gesture-player are active; isolate/stop gesture control before real motion"
  fi
else
  ok "gesture-bridge/gesture-player are not active"
fi

if [ "$FAIL" -ne 0 ]; then
  echo "PREFLIGHT_FAILED"
  exit 1
fi

echo "PREFLIGHT_OK"
if [ "$MODE" = "check" ]; then
  exit 0
fi

echo "Starting SGR532 real-arm MoveIt + RViz (ROS_DOMAIN_ID=12, rmw_cyclonedds_cpp)..."
exec ros2 launch sagittarius_moveit demo_true.launch.py \
  robot_model:=sgr532 device_type:=actual use_moveit_rviz:=true
