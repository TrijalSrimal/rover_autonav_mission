#!/usr/bin/env bash
set -euo pipefail

if [[ -z "${ROS_DISTRO:-}" ]]; then
  echo "[ERROR] ROS environment not sourced. Run: source /opt/ros/<distro>/setup.bash"
  exit 1
fi

echo "[INFO] Starting ZED camera open smoke test"
echo "[INFO] Press 'q' in the OpenCV window to stop the test"

ros2 run eugene_cv_codes zed_open "$@"
