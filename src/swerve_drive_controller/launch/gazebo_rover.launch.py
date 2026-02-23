#!/usr/bin/env python3
"""
Gazebo Simulation Launch File for NUS Mars Rover (Swerve Drive)
================================================================

This launch file starts:
1. Gazebo with an empty world (or GPS world)
2. Spawns the Mars Rover with swerve drive
3. Starts robot_state_publisher for TF

Usage:
    ros2 launch swerve_drive_controller gazebo_rover.launch.py
    ros2 launch swerve_drive_controller gazebo_rover.launch.py world:=gps_world

Author: Siddhant (NUS Mars Rover - AutoNav)
Date: February 2026
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    # Package directories
    pkg_swerve = get_package_share_directory('swerve_drive_controller')
    pkg_gazebo_ros = get_package_share_directory('gazebo_ros')
    
    # URDF file path
    urdf_file = os.path.join(pkg_swerve, 'urdf', 'rover_swerve.urdf')
    
    # Read URDF content
    with open(urdf_file, 'r') as f:
        robot_description = f.read()
    
    # Launch arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    world = LaunchConfiguration('world', default='')
    x_pose = LaunchConfiguration('x_pose', default='0.0')
    y_pose = LaunchConfiguration('y_pose', default='0.0')
    z_pose = LaunchConfiguration('z_pose', default='0.3')  # Start slightly above ground
    
    declare_use_sim_time = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock'
    )
    
    declare_world = DeclareLaunchArgument(
        'world',
        default_value='',
        description='World file to load (empty for default empty world)'
    )
    
    declare_x_pose = DeclareLaunchArgument(
        'x_pose',
        default_value='0.0',
        description='Initial X position'
    )
    
    declare_y_pose = DeclareLaunchArgument(
        'y_pose',
        default_value='0.0',
        description='Initial Y position'
    )
    
    declare_z_pose = DeclareLaunchArgument(
        'z_pose',
        default_value='0.3',
        description='Initial Z position'
    )
    
    # Gazebo server
    gzserver_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzserver.launch.py')
        ),
        launch_arguments={'world': world}.items()
    )
    
    # Gazebo client (GUI)
    gzclient_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo_ros, 'launch', 'gzclient.launch.py')
        )
    )
    
    # Robot state publisher - publishes TF from URDF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'robot_description': robot_description,
        }]
    )
    
    # Spawn the robot in Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_rover',
        output='screen',
        arguments=[
            '-entity', 'mars_rover',
            '-file', urdf_file,
            '-x', x_pose,
            '-y', y_pose,
            '-z', z_pose,
        ]
    )
    
    return LaunchDescription([
        # Launch arguments
        declare_use_sim_time,
        declare_world,
        declare_x_pose,
        declare_y_pose,
        declare_z_pose,
        
        # Start Gazebo
        gzserver_cmd,
        gzclient_cmd,
        
        # Robot state publisher
        robot_state_publisher,
        
        # Spawn robot
        spawn_robot,
    ])
