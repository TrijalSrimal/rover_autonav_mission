# SAR Demo Guide: Mars Rover AutoNav
## NUS Mars Rover Team - URC 2026

This guide walks you through demonstrating the autonomous navigation system for your System Acceptance Review (SAR) video.

---

## Prerequisites

### 1. Install Dependencies

```bash
# ROS 2 Humble (should already be installed)
# Gazebo (simulation)
sudo apt install ros-humble-gazebo-ros-pkgs

# Nav2
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup

# Robot Localization
sudo apt install ros-humble-robot-localization

# Teleop
sudo apt install ros-humble-teleop-twist-keyboard
```

### 2. Build the Workspace

```bash
cd ~/rover_ws
colcon build --symlink-install
source install/setup.bash
```

---

## Part 1: Manual Control (Teleop) Demo

**Purpose**: Show you can control the swerve drive rover manually.

### Option A: Using Our Custom Teleop (Swerve-aware)

```bash
# Terminal 1: Launch simulation
ros2 launch nav2_gps_waypoint_follower_demo gazebo_gps_world.launch.py

# Terminal 2: Launch swerve controller only
ros2 run swerve_drive_controller swerve_controller_node

# Terminal 3: Teleop keyboard
ros2 run rover_bringup teleop_keyboard
```

**Controls**:
- `W/S` - Forward/Backward
- `A/D` - **Strafe Left/Right** (show this! It's the swerve advantage)
- `Q/E` - Rotate
- `Z/C` - Diagonal movement
- `1-5` - Speed presets

### Option B: Using Standard teleop_twist_keyboard

```bash
# Terminal 1: Launch simulation
ros2 launch nav2_gps_waypoint_follower_demo gazebo_gps_world.launch.py

# Terminal 2: Teleop
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args --remap cmd_vel:=/cmd_vel
```

### What to Demo for Teleop:
1. ✅ Move forward/backward
2. ✅ **Strafe sideways** (unique to swerve!)
3. ✅ Rotate in place
4. ✅ Diagonal movement
5. ✅ Show the rover responding in Gazebo

---

## Part 2: Autonomous Navigation Demo

**Purpose**: Show the rover navigating to GPS waypoints autonomously.

### Step 1: Launch Full System in Simulation

```bash
# Terminal 1: Launch Gazebo with GPS world
ros2 launch nav2_gps_waypoint_follower_demo gazebo_gps_world.launch.py

# Terminal 2: Launch localization (EKF + GPS)
ros2 launch nav2_gps_waypoint_follower_demo dual_ekf_navsat.launch.py

# Terminal 3: Launch Nav2
ros2 launch nav2_gps_waypoint_follower_demo gps_waypoint_follower.launch.py use_sim_time:=true

# Terminal 4: Launch RViz to visualize
ros2 launch nav2_gps_waypoint_follower_demo rviz.launch.py
```

### Step 2: Send GPS Waypoints

**Option A: Using Command Line**
```bash
# Single waypoint
ros2 action send_goal /follow_gps_waypoints nav2_msgs/action/FollowGPSWaypoints "{
  gps_poses: [
    {
      position: {latitude: 38.161491, longitude: -122.454386, altitude: 0.0},
      orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
    }
  ]
}"

# Multiple waypoints
ros2 action send_goal /follow_gps_waypoints nav2_msgs/action/FollowGPSWaypoints "{
  gps_poses: [
    {position: {latitude: 38.161491, longitude: -122.454386, altitude: 0.0}},
    {position: {latitude: 38.161587, longitude: -122.454310, altitude: 0.0}},
    {position: {latitude: 38.161682, longitude: -122.454234, altitude: 0.0}}
  ]
}"
```

**Option B: Using Our Mission State Machine**
```bash
# Terminal 5: Launch mission (after Nav2 is ready)
ros2 launch mission_state_machine mission.launch.py use_sim_time:=true

# Terminal 6: Start the mission
ros2 topic pub /start_mission std_msgs/msg/Bool "{data: true}" --once
```

### Step 3: Monitor Progress

```bash
# Watch mission status
ros2 topic echo /mission_status

# Watch Nav2 status
ros2 topic echo /navigate_to_pose/_action/status

# Watch current pose
ros2 topic echo /odometry/global
```

---

## Part 3: What to Show in Your SAR Video

### Scene 1: System Overview (30 sec)
- Show the RViz visualization
- Point out: robot model, costmap, planned path, GPS waypoints
- Mention the swerve drive configuration

### Scene 2: Manual Control Demo (1 min)
- Start teleop
- Drive forward, backward
- **STRAFE SIDEWAYS** (emphasize this!)
- Rotate in place
- Show diagonal movement
- "This demonstrates our 4-wheel swerve drive kinematics"

### Scene 3: Autonomous Navigation (2 min)
- Show sending waypoints
- Watch rover plan and follow path
- Point out obstacle avoidance (if any obstacles)
- Show rover reaching waypoint
- "The rover uses GPS localization fused with IMU and wheel odometry"

### Scene 4: Mission State Machine (1 min)
- Start mission
- Show state transitions in terminal
- Show LED changes (simulated or real)
- "Our mission state machine orchestrates navigation through 7 waypoints"

---

## Quick Commands Cheat Sheet

```bash
# ===== SIMULATION =====
# Launch Gazebo world
ros2 launch nav2_gps_waypoint_follower_demo gazebo_gps_world.launch.py

# Launch localization
ros2 launch nav2_gps_waypoint_follower_demo dual_ekf_navsat.launch.py

# Launch Nav2
ros2 launch nav2_gps_waypoint_follower_demo gps_waypoint_follower.launch.py use_sim_time:=true

# Launch RViz
ros2 launch nav2_gps_waypoint_follower_demo rviz.launch.py

# ===== TELEOP =====
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# ===== MISSION =====
ros2 launch mission_state_machine mission.launch.py use_sim_time:=true
ros2 topic pub /start_mission std_msgs/msg/Bool "{data: true}" --once

# ===== MONITORING =====
ros2 topic echo /mission_status
ros2 topic echo /cmd_vel
ros2 topic list
ros2 node list
```

---

## Troubleshooting

### "Gazebo won't start"
```bash
killall gzserver gzclient
ros2 launch nav2_gps_waypoint_follower_demo gazebo_gps_world.launch.py
```

### "Nav2 not responding"
- Wait 30 seconds after launch for all nodes to initialize
- Check: `ros2 node list | grep nav2`

### "Robot not moving"
```bash
# Check if cmd_vel is being published
ros2 topic echo /cmd_vel

# Check if controller is running
ros2 node list | grep controller
```

### "GPS not working in sim"
- The Gazebo GPS plugin should be publishing to `/gps/fix`
- Check: `ros2 topic echo /gps/fix`

---

## Recording the Video

### Screen Recording (Linux)
```bash
# Install SimpleScreenRecorder
sudo apt install simplescreenrecorder

# Or use OBS Studio
sudo apt install obs-studio
```

### Tips for Good Video
1. **Clean terminals** - Clear history before recording
2. **Zoom in** on important parts (RViz, Gazebo)
3. **Narrate** what's happening
4. **Show your face** briefly to prove it's you
5. **Include timestamp** in video or overlay

---

## File Locations

| File | Purpose |
|------|---------|
| `swerve_drive_controller/` | Kinematics, wheel control |
| `mission_state_machine/` | AutoNav mission logic |
| `rover_bringup/` | System integration launch |
| `nav2_gps_waypoint_follower_demo/` | GPS navigation demo |

---

Good luck with your SAR! 🚀🤖
