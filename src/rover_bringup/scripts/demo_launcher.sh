#!/bin/bash
# =============================================================================
# SAR Demo Quick Start Script
# NUS Mars Rover - URC 2026
# =============================================================================
#
# This script launches everything you need for the SAR demo.
# Run each section in a SEPARATE terminal.
#
# Usage: Follow the numbered steps below
# =============================================================================

echo "============================================"
echo "  NUS MARS ROVER - SAR DEMO LAUNCHER"
echo "============================================"
echo ""
echo "Run these commands in SEPARATE terminals:"
echo ""
echo "=== STEP 1: Build (run once) ==="
echo "cd ~/rover_ws && colcon build --symlink-install && source install/setup.bash"
echo ""
echo "=== STEP 2: Launch Gazebo Simulation ==="
echo "ros2 launch nav2_gps_waypoint_follower_demo gazebo_gps_world.launch.py"
echo ""
echo "=== STEP 3: Launch Localization ==="
echo "ros2 launch nav2_gps_waypoint_follower_demo dual_ekf_navsat.launch.py"
echo ""
echo "=== STEP 4: Launch Nav2 ==="
echo "ros2 launch nav2_gps_waypoint_follower_demo gps_waypoint_follower.launch.py use_sim_time:=true"
echo ""
echo "=== STEP 5: Launch RViz Visualization ==="
echo "ros2 launch nav2_gps_waypoint_follower_demo rviz.launch.py"
echo ""
echo "=== STEP 6a: Manual Control (Teleop) ==="
echo "ros2 run teleop_twist_keyboard teleop_twist_keyboard"
echo ""
echo "=== STEP 6b: OR Autonomous Navigation ==="
echo "# Send a GPS waypoint goal:"
echo 'ros2 action send_goal /follow_gps_waypoints nav2_msgs/action/FollowGPSWaypoints "{gps_poses: [{position: {latitude: 38.161491, longitude: -122.454386, altitude: 0.0}}]}"'
echo ""
echo "============================================"
