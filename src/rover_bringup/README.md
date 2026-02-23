# Rover Bringup Package

System integration launch files for NUS Mars Rover - URC 2026.

## Overview

This package brings together ALL the software components into one launch command:

```
┌─────────────────────────────────────────────────────────────────────────────┐
│                          FULL SYSTEM ARCHITECTURE                           │
├─────────────────────────────────────────────────────────────────────────────┤
│                                                                             │
│  ┌─────────────────┐                                                        │
│  │ MISSION STATE   │  Orchestrates the autonomous navigation mission       │
│  │ MACHINE         │  States: IDLE → NAVIGATE → SEARCH → SIGNAL → COMPLETE │
│  └────────┬────────┘                                                        │
│           │ /follow_gps_waypoints (action)                                  │
│           ▼                                                                 │
│  ┌─────────────────┐                                                        │
│  │     NAV2        │  Path planning, obstacle avoidance, path following    │
│  │  (Navigation)   │  Planner → Controller → Behavior Trees                │
│  └────────┬────────┘                                                        │
│           │ /cmd_vel (Twist)                                                │
│           ▼                                                                 │
│  ┌─────────────────┐                                                        │
│  │ SWERVE DRIVE    │  Converts Twist to 4 wheel velocities + 2 servo angles │
│  │ CONTROLLER      │  Diagonal pairing: FL+RR share servo, FR+RL share servo │
│  └────────┬────────┘                                                        │
│           │ /wheel_commands                                                 │
│           ▼                                                                 │
│  ┌─────────────────┐                                                        │
│  │   HARDWARE      │  Motor controllers, encoders, steering servos         │
│  │   INTERFACE     │                                                        │
│  └─────────────────┘                                                        │
│                                                                             │
│  ◄──────────────────── FEEDBACK LOOP ────────────────────────────────────►  │
│                                                                             │
│  ┌─────────────────┐   ┌─────────────────┐   ┌─────────────────┐           │
│  │   WHEEL ODOM    │ + │      IMU        │ + │      GPS        │           │
│  │   (encoders)    │   │   (orientation) │   │  (global pos)   │           │
│  └────────┬────────┘   └────────┬────────┘   └────────┬────────┘           │
│           │                     │                     │                     │
│           └──────────┬──────────┴──────────┬──────────┘                     │
│                      ▼                     ▼                                │
│             ┌─────────────────┐   ┌─────────────────┐                       │
│             │   EKF LOCAL     │   │   EKF GLOBAL    │                       │
│             │  (smooth odom)  │   │ (GPS-corrected) │                       │
│             └────────┬────────┘   └────────┬────────┘                       │
│                      │                     │                                │
│                      └──────────┬──────────┘                                │
│                                 ▼                                           │
│                      ┌─────────────────┐                                    │
│                      │  /odom/filtered │ → Nav2 uses this for planning     │
│                      └─────────────────┘                                    │
│                                                                             │
└─────────────────────────────────────────────────────────────────────────────┘
```

## Quick Start

```bash
# Build everything
cd ~/rover_ws
colcon build

# Source
source install/setup.bash

# Launch full system (real robot)
ros2 launch rover_bringup full_system.launch.py use_sim_time:=false launch_zed_wrapper:=true

# Launch for simulation
ros2 launch rover_bringup full_system.launch.py use_sim_time:=true

# Launch with custom waypoints
ros2 launch rover_bringup full_system.launch.py waypoints:=/path/to/waypoints.yaml
```

## SAR Canonical Path

For SAR autonomous validation, use this launch path only:

```bash
ros2 launch rover_bringup full_system.launch.py
```

It now includes:
- swerve drive + odometry
- localization
- Nav2
- mission state machine
- camera detection (`eugene_cv_codes` detector node)
- optional `zed_wrapper` launch (controlled by `launch_zed_wrapper`)

Legacy `rover_autonomy` launch files are non-canonical for SAR.

## Launch Arguments

| Argument | Default | Description |
|----------|---------|-------------|
| `use_sim_time` | false | Use simulation clock |
| `launch_swerve` | true | Enable swerve controller |
| `launch_nav2` | true | Enable Nav2 stack |
| `launch_mission` | true | Enable mission state machine |
| `launch_localization` | true | Enable EKF localization |
| `launch_perception` | true | Enable camera detector node |
| `launch_zed_wrapper` | false | Launch ZED wrapper camera stack |
| `swerve_params` | config/swerve_params.yaml | Swerve config |
| `nav2_params` | config/nav2_no_map_params.yaml | Nav2 config |
| `perception_params` | eugene_cv_codes/config/perception_params.yaml | Detector config |
| `waypoints` | config/waypoints.yaml | GPS waypoints |

## Launch Sequence

Components are launched in dependency order with delays:

1. **T+0s**: Static TFs (gps_link, imu_link)
2. **T+0s**: Swerve controller + odometry
3. **T+2s**: EKF localization (needs odom first)
4. **T+5s**: Nav2 stack (needs localization)
5. **T+10s**: Mission state machine (needs Nav2)

## TF Tree

```
map
 └── odom                    (from EKF global)
      └── base_link          (from EKF local)
           ├── gps_link      (static)
           ├── imu_link      (static)
           ├── front_left_wheel
           ├── front_right_wheel
           ├── rear_left_wheel
           └── rear_right_wheel
```

## Topic Flow

```
Sensors:
  /gnss/fix (NavSatFix)           → navsat_transform → /odometry/gps
  /imu/data (Imu)                 → ekf_local, ekf_global
  /wheel_states (JointState)      → swerve_odometry → /odom

Localization:
  /odom (Odometry)                → ekf_local → /odometry/local
  /odometry/gps (Odometry)        → ekf_global → /odometry/global

Navigation:
  /odometry/global (Odometry)     → Nav2 costmaps, planners
  /cmd_vel (Twist)                → swerve_controller → /wheel_velocities [FL,FR,RL,RR]
                                                       → /swerve/diagonal_a/steering (FL+RR, hardware degrees)
                                                       → /swerve/diagonal_b/steering (FR+RL, hardware degrees)

Mission:
  /detection (String)             → mission_state_machine
  /mission_status (String)        ← mission_state_machine
  /led_command (String)           → led_controller → GPIO
  /perception_status (String)     ← detector_node heartbeat
```

## Files

```
rover_bringup/
├── CMakeLists.txt
├── package.xml
├── README.md
├── launch/
│   └── full_system.launch.py      # Main launch file
└── config/
    ├── ekf_local.yaml             # Local EKF (odom+IMU)
    ├── ekf_global.yaml            # Global EKF (odom+IMU+GPS)
    ├── navsat_transform.yaml      # GPS to local coordinates
    └── diagnostics.yaml           # System health monitoring
```

## Dependencies

- swerve_drive_controller (our package)
- mission_state_machine (our package)
- eugene_cv_codes (our package)
- nav2_gps_waypoint_follower_demo
- robot_localization
- tf2_ros
- diagnostic_aggregator

## Author

Siddhant - NUS Mars Rover AutoNav (URC 2026)
