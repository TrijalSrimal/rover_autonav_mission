#!/usr/bin/env bash
set -euo pipefail

if [[ -z "${ROS_DISTRO:-}" ]]; then
  echo "[ERROR] ROS environment not sourced."
  exit 1
fi

echo "[INFO] Hardware preflight checks"

echo "[CHECK] Required topics"
for topic in /cmd_vel /mission_status /detection /gnss/fix /imu/data; do
  if ros2 topic list | grep -q "^${topic}$"; then
    echo "  [OK] ${topic}"
  else
    echo "  [WARN] ${topic} not currently available"
  fi
done

echo "[CHECK] Action servers"
ros2 action list | grep -E "follow_gps_waypoints|navigate_to_pose" || \
  echo "  [WARN] Nav action servers not ready"

echo "[CHECK] Static command path"
if CMD_INFO="$(ros2 topic info /cmd_vel 2>/dev/null)"; then
  echo "${CMD_INFO}"
else
  echo "  [WARN] /cmd_vel topic info unavailable"
fi

echo "[INFO] Preflight complete. If warnings persist, do not run autonomous mission yet."
