"""
Launch file for Swerve Drive Controller.

Launches both the controller (cmd_vel → wheel commands) and
odometry (wheel feedback → odom) nodes.

Usage:
    ros2 launch swerve_drive_controller swerve_drive.launch.py
    
With custom config:
    ros2 launch swerve_drive_controller swerve_drive.launch.py \
        config_file:=/path/to/custom_params.yaml
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Package directory
    pkg_dir = get_package_share_directory('swerve_drive_controller')
    
    # Default config file
    default_config = os.path.join(pkg_dir, 'config', 'swerve_params.yaml')
    
    # Launch arguments
    config_file_arg = DeclareLaunchArgument(
        'config_file',
        default_value=default_config,
        description='Path to swerve drive parameters YAML file'
    )
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )
    
    # Swerve Controller Node
    swerve_controller = Node(
        package='swerve_drive_controller',
        executable='swerve_controller_node',
        name='swerve_drive_controller',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ],
        remappings=[
            # Remap if needed for your setup
            # ('cmd_vel', '/rover/cmd_vel'),
        ]
    )
    
    # Odometry Node
    odometry_node = Node(
        package='swerve_drive_controller',
        executable='odometry_node',
        name='swerve_odometry',
        output='screen',
        parameters=[
            LaunchConfiguration('config_file'),
            {'use_sim_time': LaunchConfiguration('use_sim_time')}
        ],
        remappings=[
            # Remap if needed
            # ('odom', '/rover/odom'),
        ]
    )
    
    return LaunchDescription([
        config_file_arg,
        use_sim_time_arg,
        swerve_controller,
        odometry_node,
    ])
