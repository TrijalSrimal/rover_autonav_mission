#!/usr/bin/env bash
set -euo pipefail

if [[ -z "${ROS_DISTRO:-}" ]]; then
  echo "[ERROR] ROS environment not sourced."
  exit 1
fi

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_ROOT="$(cd "${SCRIPT_DIR}/../../.." && pwd)"
PARAMS_FILE=${1:-"${WS_ROOT}/src/eugene_cv_codes/config/perception_params.yaml"}
WATCH_MODE=${2:-""}

echo "[INFO] Launching detector with params: ${PARAMS_FILE}"
ros2 launch eugene_cv_codes camera_perception.launch.py params_file:="${PARAMS_FILE}" &
DETECT_PID=$!

cleanup() {
  kill ${DETECT_PID} >/dev/null 2>&1 || true
}
trap cleanup EXIT

sleep 5

echo "[INFO] Waiting for detector status heartbeat"
timeout 15 ros2 topic echo /perception_status --once

echo "[INFO] If camera + model are configured, /detection should publish ARUCO/MALLET/BOTTLE when targets appear."
if [[ "${WATCH_MODE}" == "--watch" ]]; then
  echo "[INFO] Watch mode enabled. Press Ctrl+C to stop."
  wait ${DETECT_PID}
else
  echo "[PASS] Detector heartbeat check passed."
fi
