#!/usr/bin/env bash
set -euo pipefail

if [[ -z "${ROS_DISTRO:-}" ]]; then
  echo "[ERROR] ROS environment not sourced."
  exit 1
fi

wait_for_status_contains() {
  local token="$1"
  local timeout_sec="$2"
  local start_ts
  start_ts=$(date +%s)

  while (( $(date +%s) - start_ts < timeout_sec )); do
    local sample
    sample=$(timeout 3 ros2 topic echo /mission_status --once 2>/dev/null || true)
    if [[ -z "${sample}" ]]; then
      continue
    fi
    echo "[TRACE] ${sample//$'\n'/ }"
    if grep -q "${token}" <<< "${sample}"; then
      return 0
    fi
  done

  return 1
}

echo "[INFO] Launching mission stack (mission + LED only, nav bypass for FSM testing)"
ros2 launch mission_state_machine mission.launch.py \
  use_sim_time:=false \
  disable_navigation_for_testing:=true &
MISSION_PID=$!

cleanup() {
  kill ${MISSION_PID} >/dev/null 2>&1 || true
}
trap cleanup EXIT

sleep 4

echo "[INFO] Sending mission start"
ros2 topic pub /start_mission std_msgs/msg/Bool "{data: true}" --once

echo "[INFO] Waiting for mission to enter SEARCH"
if ! wait_for_status_contains "State: SEARCH" 20; then
  echo "[ERROR] Mission did not reach SEARCH state in time."
  exit 1
fi

echo "[INFO] Injecting mock detection"
ros2 topic pub /detection std_msgs/msg/String "{data: 'ARUCO'}" --once

echo "[INFO] Waiting for mission to enter SIGNAL"
if ! wait_for_status_contains "State: SIGNAL" 20; then
  echo "[ERROR] Mission did not reach SIGNAL after mock detection."
  exit 1
fi

echo "[PASS] Mock detection test succeeded: SEARCH -> SIGNAL transition observed."
