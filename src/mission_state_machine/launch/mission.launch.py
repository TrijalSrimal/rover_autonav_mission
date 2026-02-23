"""
Mission State Machine Launch File
=================================

Launches the mission state machine for AutoNav.

Usage:
    ros2 launch mission_state_machine mission.launch.py
    ros2 launch mission_state_machine mission.launch.py waypoints:=/path/to/waypoints.yaml

Author: Siddhant (NUS Mars Rover - AutoNav)
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace


def generate_launch_description():
    # Package directory
    pkg_dir = get_package_share_directory('mission_state_machine')
    
    # Default paths
    default_params = os.path.join(pkg_dir, 'config', 'mission_params.yaml')
    default_waypoints = os.path.join(pkg_dir, 'config', 'waypoints.yaml')
    
    # Launch arguments
    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Path to mission parameters YAML file'
    )
    
    waypoints_arg = DeclareLaunchArgument(
        'waypoints',
        default_value=default_waypoints,
        description='Path to waypoints YAML file'
    )
    
    namespace_arg = DeclareLaunchArgument(
        'namespace',
        default_value='',
        description='Namespace for nodes'
    )
    
    use_sim_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )

    disable_nav_for_testing_arg = DeclareLaunchArgument(
        'disable_navigation_for_testing',
        default_value='false',
        description='Bypass Nav2 action dependency and simulate waypoint arrival for FSM-only testing'
    )
    
    # Mission state machine node
    mission_node = Node(
        package='mission_state_machine',
        executable='mission_node',
        name='mission_state_machine',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'waypoints_file': LaunchConfiguration('waypoints'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'disable_navigation_for_testing': LaunchConfiguration('disable_navigation_for_testing'),
            }
        ],
        remappings=[
            # Remap topics as needed for your system
            # ('gps/fix', '/gnss/fix'),
            # ('detection', '/perception/detection'),
        ],
    )
    
    # LED controller node
    led_node = Node(
        package='mission_state_machine',
        executable='led_controller',
        name='led_controller',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }
        ],
    )
    
    return LaunchDescription([
        # Arguments
        params_arg,
        waypoints_arg,
        namespace_arg,
        use_sim_arg,
        disable_nav_for_testing_arg,
        
        # Nodes
        mission_node,
        led_node,
    ])
