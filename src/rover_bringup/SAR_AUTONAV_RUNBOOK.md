# SAR AutoNav Runbook

This runbook is the canonical handoff for bringup + testing of SAR autonomous flow.

## 1) Prerequisites

## OS / ROS
- Ubuntu 22.04
- ROS 2 Humble
- `colcon`, `robot_localization`, `navigation2`, `nav2_bringup`
- `python3-pytest` for unit tests

Install core ROS dependencies (if missing):
```bash
sudo apt update
sudo apt install -y \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-nav2-msgs \
  ros-humble-robot-localization \
  ros-humble-geographic-msgs
```

## Python dependencies
Install into your active environment:
```bash
pip install -r src/eugene_cv_codes/requirements.txt
```

## ZED SDK
- Install ZED SDK from Stereolabs
- Ensure Python `pyzed` import works

## Model files
Place detector weights at:
- `src/eugene_cv_codes/models/best.pt`

The model must include classes for MALLET and BOTTLE.

## 2) Build

```bash
cd ~/rover_ws
colcon build --symlink-install
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## 3) Canonical full-system launch

## Simulation-first launch
```bash
ros2 launch rover_bringup full_system.launch.py use_sim_time:=true launch_zed_wrapper:=false
```

## Real rover launch
```bash
ros2 launch rover_bringup full_system.launch.py use_sim_time:=false launch_zed_wrapper:=true launch_perception:=true
```

## 4) Start mission

In another terminal (after sourcing):
```bash
ros2 topic pub /start_mission std_msgs/msg/Bool "{data: true}" --once
```

## 5) Core monitoring

```bash
ros2 topic echo /mission_status
ros2 topic echo /perception_status
ros2 topic echo /detection
ros2 topic echo /cmd_vel
```

## 6) Fallback/manual checks

## Camera smoke test
```bash
src/rover_bringup/scripts/test_camera_open.sh
```

## Detection pipeline
```bash
src/rover_bringup/scripts/test_detection_pipeline.sh
```
For continuous monitoring instead of one-shot heartbeat:
```bash
src/rover_bringup/scripts/test_detection_pipeline.sh src/eugene_cv_codes/config/perception_params.yaml --watch
```

## Mission with synthetic detection
```bash
src/rover_bringup/scripts/test_mission_with_mock_detection.sh
```
This test runs mission FSM with `disable_navigation_for_testing:=true` to validate
SEARCH -> SIGNAL behavior without requiring live Nav2 action servers.

## 7) Known constraints
- Motor hardware bridge is validated at ROS command interface level in this repo.
- If rover does not move IRL, verify external motor controller stack wiring to ROS topics.
- Legacy differential launch path under `rover_autonomy` is not the SAR canonical path.

## 8) Handoff checklist (for teammates)
1. Clone repo and checkout branch containing SAR integration.
2. Install dependencies and ZED SDK.
3. Add `best.pt` to `src/eugene_cv_codes/models/`.
4. Build and source workspace.
5. Run tests in `SAR_AUTONAV_TEST_MATRIX.md` in order.
6. Use canonical launch and collect logs for SAR evidence.

## 9) Optional Docker smoke path (no local ROS install)
```bash
docker run --rm -it -v "$PWD:/ws" -w /ws osrf/ros:humble-desktop bash
source /opt/ros/humble/setup.bash
colcon --log-base log_linux build --build-base build_linux --install-base install_linux --symlink-install \
  --packages-select eugene_cv_codes mission_state_machine nav2_gps_waypoint_follower_demo rover_bringup swerve_drive_controller
source install_linux/setup.bash
pytest -q tests
bash src/rover_bringup/scripts/test_detection_pipeline.sh
bash src/rover_bringup/scripts/test_mission_with_mock_detection.sh
```
