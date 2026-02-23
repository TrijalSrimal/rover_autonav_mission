# Mission State Machine

ROS 2 package for AutoNav mission orchestration - URC 2026.

## Overview

This package implements a state machine to control the autonomous navigation mission:

1. Navigate to 7 GPS waypoints
2. Search for ArUco markers and objects at each waypoint
3. Signal detection with LEDs (BLUE for 5 seconds per URC rules)
4. Handle failures with recovery behavior
5. Enforce motion-settle gates before NAVIGATE→SEARCH and SEARCH→SIGNAL transitions

## State Machine

```
       ┌─────────────────────────────────────────────────────────────────┐
       │                                                                 │
       v                                                                 │
    ┌──────┐   start    ┌──────────┐  arrived   ┌────────┐  detected   │
    │ IDLE │ ─────────> │ NAVIGATE │ ─────────> │ SEARCH │ ──────────┐ │
    └──────┘            └──────────┘            └────────┘            │ │
                              │                      │                 │ │
                         fail │               timeout│                 v │
                              v                      │            ┌────────┐
                        ┌─────────┐                  │            │ SIGNAL │
                        │ RECOVER │ <────────────────┘            └────────┘
                        └─────────┘                                    │
                              │                                        │
                          retry                                   5 sec│
                              └──────────────────────────> ┌────────────┐
                                                           │ CHECK_NEXT │
                                                           └────────────┘
                                                                 │
                                                        all done │
                                                                 v
                                                           ┌──────────┐
                                                           │ COMPLETE │
                                                           └──────────┘
```

## States

| State | Description | LED |
|-------|-------------|-----|
| IDLE | Waiting to start | OFF |
| NAVIGATE | Moving to waypoint | OFF |
| SEARCH | Looking for markers | OFF |
| SIGNAL | Object detected, signaling | BLUE |
| RECOVER | Handling failure | RED |
| CHECK_NEXT | Advancing to next waypoint | OFF |
| COMPLETE | Mission finished | GREEN |
| EMERGENCY_STOP | E-stop triggered | RED |

## Usage

### Launch

```bash
# Build
cd ~/rover_ws
colcon build --packages-select mission_state_machine

# Launch mission
ros2 launch mission_state_machine mission.launch.py

# FSM-only dry run (no Nav2 action server required)
ros2 launch mission_state_machine mission.launch.py disable_navigation_for_testing:=true

# With custom waypoints
ros2 launch mission_state_machine mission.launch.py waypoints:=/path/to/waypoints.yaml
```

### Start Mission

```bash
# Trigger mission start
ros2 topic pub /start_mission std_msgs/msg/Bool "{data: true}" --once
```

### Monitor Status

```bash
# Watch mission status
ros2 topic echo /mission_status

# Watch LED state
ros2 topic echo /led_status
```

### Emergency Stop

```bash
ros2 topic pub /emergency_stop std_msgs/msg/Bool "{data: true}" --once
```

## Configuration

### mission_params.yaml

```yaml
mission_state_machine:
  ros__parameters:
    mission_timeout: 3600.0    # Max mission time (sec)
    signal_duration: 5.0       # Stop time when detected
    search_timeout: 60.0       # Max search time per waypoint
    max_recovery_attempts: 3   # Failures before skip
    recovery_delay: 3.0
    settle_linear_velocity_threshold: 0.05
    settle_angular_velocity_threshold: 0.10
    settle_duration_sec: 0.5
    settle_timeout_sec: 3.0
    disable_navigation_for_testing: false
```

### waypoints.yaml

```yaml
waypoints:
  - latitude: 38.40630
    longitude: -110.79200
    name: "WP1"
    search_radius: 3.0
    search_timeout: 60.0
```

## Topics

### Subscribed
- `/detection` (std_msgs/String): Object detection from perception
- `/gps/fix` (sensor_msgs/NavSatFix): GPS position
- `/emergency_stop` (std_msgs/Bool): E-stop trigger
- `/start_mission` (std_msgs/Bool): Start command

### Published
- `/mission_status` (std_msgs/String): Current status
- `/led_command` (std_msgs/String): LED color command
- `/cmd_vel` (geometry_msgs/Twist): Stop/search motion commands

## Detection Contract

Accepted `/detection` payloads include:
- `ARUCO`
- `MALLET`
- `BOTTLE`
- `NONE`

Other values are treated as unknown objects.

## LED Controller

Controls RGB LEDs via GPIO on Jetson Orin NX.

| Color | Meaning |
|-------|---------|
| RED | Obstacle/Emergency/Recovery |
| BLUE | Object detected |
| GREEN | Mission complete |

## Dependencies

- rclpy
- nav2_msgs
- geographic_msgs
- sensor_msgs

## Author

Siddhant - NUS Mars Rover AutoNav (URC 2026)
