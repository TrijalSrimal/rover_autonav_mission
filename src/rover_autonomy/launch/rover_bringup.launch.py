import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node

def generate_launch_description():
    pkg_rover_autonomy = get_package_share_directory('rover_autonomy')
    pkg_nav2_bringup = get_package_share_directory('nav2_bringup')

    # Configuration
    urdf_file = os.path.join(pkg_rover_autonomy, 'urdf', 'rover.urdf')
    nav2_params_file = os.path.join(pkg_rover_autonomy, 'config', 'nav2_params_3d.yaml')
    localization_launch_path = os.path.join(pkg_rover_autonomy, 'launch', 'localization.launch.py')

    # Arguments
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    return LaunchDescription([
        DeclareLaunchArgument(
            'use_sim_time',
            default_value='true',
            description='Use simulation (Gazebo) clock if true'),

        # 1. Robot State Publisher (The Body)
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'use_sim_time': use_sim_time,
                'robot_description': Command(['xacro ', urdf_file])
            }]
        ),

        # 2. Localization (The Senses)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(localization_launch_path),
            launch_arguments={'use_sim_time': use_sim_time}.items()
        ),

        # 3. Navigation (The Brain)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(pkg_nav2_bringup, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'params_file': nav2_params_file,
                'use_sim_time': use_sim_time,
                'map': '', # No map file, we use SLAM or empty
                'autostart': 'true',
                'use_composition': 'True'
            }.items()
        ),
        
        # 4. RViz (Optional Visualization)
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', os.path.join(pkg_nav2_bringup, 'rviz', 'nav2_default_view.rviz')],
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen'
        )
    ])
