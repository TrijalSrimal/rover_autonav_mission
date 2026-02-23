# SAR AutoNav Test Matrix

Run tests in this order. Later tests assume earlier tests pass.

| Test ID | Purpose | Command | Pass Criteria |
|---|---|---|---|
| T0 | Static integration contracts (no ROS runtime) | `pytest -q tests/test_sar_static_integration.py` | Contract checks pass |
| T1 | Unit sanity (kinematics + transitions) | `pytest -q tests/test_swerve_kinematics.py tests/test_mission_transitions.py` | All tests pass |
| T2 | ZED camera open | `src/rover_bringup/scripts/test_camera_open.sh` | RGB + depth windows open, no crash |
| T3 | ZED single image capture | `ros2 run eugene_cv_codes zed_image_capture --output-dir zed_output_images` | Image saved to output dir |
| T4 | Perception status heartbeat | `src/rover_bringup/scripts/test_detection_pipeline.sh` | `/perception_status` publishes regularly |
| T5 | Mission FSM with synthetic detection | `src/rover_bringup/scripts/test_mission_with_mock_detection.sh` | Script exits with `[PASS]` after observing `SEARCH -> SIGNAL` |
| T6 | Full sim autonav stack | `src/rover_bringup/scripts/test_full_sim_autonav.sh` | Script exits with `[PASS]`; required nodes alive and mission status observed |
| T7 | Hardware preflight | `src/rover_bringup/scripts/test_hardware_preflight.sh` | Required topics/actions available, no blocking warnings |
| T8 | Real rover short autonomous run | Canonical real launch + start mission | Rover receives cmd_vel, navigates, detection can trigger SIGNAL |

## Expected behavior notes
- During NAVIGATE completion, rover should settle before entering SEARCH.
- During SEARCH detection, rover should stop and settle before SIGNAL.
- `/detection` accepted values for mission flow: `ARUCO`, `MALLET`, `BOTTLE`, `NONE`.

## Failure triage
- If T2 fails: verify ZED SDK and USB permissions.
- If T4 fails: verify `best.pt` path and detector dependencies.
- If T6 fails: check `full_system.launch.py` arguments and missing package build. In headless smoke runs, repeated Nav2 `map` transform warnings are expected when no full localization source is present.
- If T8 fails with no motion but cmd_vel exists: inspect external motor bridge/controller stack.
