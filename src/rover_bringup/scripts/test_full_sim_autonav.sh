#!/usr/bin/env bash
set -euo pipefail

if [[ -z "${ROS_DISTRO:-}" ]]; then
  echo "[ERROR] ROS environment not sourced."
  exit 1
fi

echo "[INFO] Launching full system in sim mode"
ros2 launch rover_bringup full_system.launch.py \
  use_sim_time:=true \
  launch_zed_wrapper:=false \
  launch_wgs84_bridge:=false &
STACK_PID=$!

cleanup() {
  kill ${STACK_PID} >/dev/null 2>&1 || true
}
trap cleanup EXIT

sleep 15

echo "[INFO] Checking key nodes"
NODE_LIST="$(ros2 node list || true)"
for req in /mission_state_machine /swerve_controller; do
  if ! grep -q "^${req}$" <<< "${NODE_LIST}"; then
    echo "[ERROR] Required node missing: ${req}"
    exit 1
  fi
done

if grep -q "^/camera_detector$" <<< "${NODE_LIST}"; then
  echo "[INFO] camera_detector is active"
else
  echo "[WARN] camera_detector is not active (check perception dependencies/camera input)"
fi

echo "[INFO] Trigger mission start"
ros2 topic pub /start_mission std_msgs/msg/Bool "{data: true}" --once

echo "[INFO] Waiting for one mission status message"
if ! timeout 20 ros2 topic echo /mission_status --qos-reliability reliable --once; then
  echo "[WARN] No mission status message observed within timeout; checking publisher presence."
  INFO_OUT="$(ros2 topic info /mission_status 2>/dev/null || true)"
  if ! grep -Eq "Publisher count: [1-9][0-9]*" <<< "${INFO_OUT}"; then
    echo "[ERROR] mission_status has no active publishers"
    exit 1
  fi
fi

echo "[PASS] Full sim stack smoke test passed."
