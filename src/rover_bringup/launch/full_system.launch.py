"""Full system integration launch for SAR autonomous readiness."""

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    """Generate the canonical full-system launch description."""

    pkg_rover_bringup = get_package_share_directory('rover_bringup')
    pkg_swerve = get_package_share_directory('swerve_drive_controller')
    pkg_mission = get_package_share_directory('mission_state_machine')
    pkg_nav2_gps = get_package_share_directory('nav2_gps_waypoint_follower_demo')
    pkg_perception = get_package_share_directory('eugene_cv_codes')

    try:
        pkg_zed_wrapper = get_package_share_directory('zed_wrapper')
    except PackageNotFoundError:
        pkg_zed_wrapper = None

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation clock (Gazebo)',
    )

    launch_swerve_arg = DeclareLaunchArgument(
        'launch_swerve',
        default_value='true',
        description='Launch swerve drive controller',
    )
    launch_nav2_arg = DeclareLaunchArgument(
        'launch_nav2',
        default_value='true',
        description='Launch Nav2 stack',
    )
    launch_mission_arg = DeclareLaunchArgument(
        'launch_mission',
        default_value='true',
        description='Launch mission state machine',
    )
    launch_localization_arg = DeclareLaunchArgument(
        'launch_localization',
        default_value='true',
        description='Launch GPS/IMU localization',
    )
    launch_perception_arg = DeclareLaunchArgument(
        'launch_perception',
        default_value='true',
        description='Launch camera detection pipeline',
    )
    launch_diagnostics_arg = DeclareLaunchArgument(
        'launch_diagnostics',
        default_value='true',
        description='Launch diagnostic aggregator',
    )
    launch_zed_wrapper_arg = DeclareLaunchArgument(
        'launch_zed_wrapper',
        default_value='false',
        description='Launch zed_wrapper camera node',
    )
    launch_wgs84_bridge_arg = DeclareLaunchArgument(
        'launch_wgs84_bridge',
        default_value='false',
        description='Launch ENU->WGS84 bridge helper (requires custom message package)',
    )

    swerve_params_arg = DeclareLaunchArgument(
        'swerve_params',
        default_value=os.path.join(pkg_swerve, 'config', 'swerve_params.yaml'),
        description='Swerve drive parameters',
    )
    nav2_params_arg = DeclareLaunchArgument(
        'nav2_params',
        default_value=os.path.join(pkg_nav2_gps, 'config', 'nav2_no_map_params.yaml'),
        description='Nav2 parameters',
    )
    mission_params_arg = DeclareLaunchArgument(
        'mission_params',
        default_value=os.path.join(pkg_mission, 'config', 'mission_params.yaml'),
        description='Mission state machine parameters',
    )
    perception_params_arg = DeclareLaunchArgument(
        'perception_params',
        default_value=os.path.join(pkg_perception, 'config', 'perception_params.yaml'),
        description='Perception detector parameters',
    )
    waypoints_arg = DeclareLaunchArgument(
        'waypoints',
        default_value=os.path.join(pkg_mission, 'config', 'waypoints.yaml'),
        description='GPS waypoints file',
    )
    zed_camera_model_arg = DeclareLaunchArgument(
        'zed_camera_model',
        default_value='zed2i',
        description='ZED camera model used by zed_wrapper launch',
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    launch_swerve = LaunchConfiguration('launch_swerve')
    launch_nav2 = LaunchConfiguration('launch_nav2')
    launch_mission = LaunchConfiguration('launch_mission')
    launch_localization = LaunchConfiguration('launch_localization')
    launch_perception = LaunchConfiguration('launch_perception')
    launch_diagnostics = LaunchConfiguration('launch_diagnostics')
    launch_zed_wrapper = LaunchConfiguration('launch_zed_wrapper')
    launch_wgs84_bridge = LaunchConfiguration('launch_wgs84_bridge')
    swerve_params = LaunchConfiguration('swerve_params')
    nav2_params = LaunchConfiguration('nav2_params')
    mission_params = LaunchConfiguration('mission_params')
    perception_params = LaunchConfiguration('perception_params')
    waypoints = LaunchConfiguration('waypoints')
    zed_camera_model = LaunchConfiguration('zed_camera_model')

    swerve_controller_node = Node(
        package='swerve_drive_controller',
        executable='swerve_controller_node',
        name='swerve_controller',
        output='screen',
        parameters=[swerve_params, {'use_sim_time': use_sim_time}],
        condition=IfCondition(launch_swerve),
    )

    swerve_odometry_node = Node(
        package='swerve_drive_controller',
        executable='odometry_node',
        name='swerve_odometry',
        output='screen',
        parameters=[swerve_params, {'use_sim_time': use_sim_time}],
        condition=IfCondition(launch_swerve),
    )

    ekf_local_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_local',
        output='screen',
        parameters=[
            os.path.join(pkg_rover_bringup, 'config', 'ekf_local.yaml'),
            {'use_sim_time': use_sim_time},
        ],
        remappings=[('odometry/filtered', 'odometry/local')],
        condition=IfCondition(launch_localization),
    )

    ekf_global_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_global',
        output='screen',
        parameters=[
            os.path.join(pkg_rover_bringup, 'config', 'ekf_global.yaml'),
            {'use_sim_time': use_sim_time},
        ],
        remappings=[('odometry/filtered', 'odometry/global')],
        condition=IfCondition(launch_localization),
    )

    navsat_transform_node = Node(
        package='robot_localization',
        executable='navsat_transform_node',
        name='navsat_transform',
        output='screen',
        parameters=[
            os.path.join(pkg_rover_bringup, 'config', 'navsat_transform.yaml'),
            {'use_sim_time': use_sim_time},
        ],
        remappings=[
            ('gps/fix', 'gnss/fix'),
            ('imu', 'imu/data'),
            ('odometry/filtered', 'odometry/global'),
        ],
        condition=IfCondition(launch_localization),
    )

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2_gps, 'launch', 'gps_waypoint_follower.launch.py')
        ),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
            'launch_zed_wrapper': launch_zed_wrapper,
            'launch_wgs84_bridge': launch_wgs84_bridge,
        }.items(),
        condition=IfCondition(launch_nav2),
    )

    mission_node = Node(
        package='mission_state_machine',
        executable='mission_node',
        name='mission_state_machine',
        output='screen',
        parameters=[
            mission_params,
            {'waypoints_file': waypoints, 'use_sim_time': use_sim_time},
        ],
        condition=IfCondition(launch_mission),
    )

    led_controller_node = Node(
        package='mission_state_machine',
        executable='led_controller',
        name='led_controller',
        output='screen',
        parameters=[mission_params, {'use_sim_time': use_sim_time}],
        condition=IfCondition(launch_mission),
    )

    perception_node = Node(
        package='eugene_cv_codes',
        executable='detector_node',
        name='camera_detector',
        output='screen',
        parameters=[perception_params, {'use_sim_time': use_sim_time}],
        condition=IfCondition(launch_perception),
    )

    zed_launch_actions = []
    if pkg_zed_wrapper:
        zed_launch_actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(pkg_zed_wrapper, 'launch', 'zed_camera.launch.py')
                ),
                launch_arguments={
                    'camera_model': zed_camera_model,
                }.items(),
                condition=IfCondition(launch_zed_wrapper),
            )
        )

    gps_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='gps_tf',
        arguments=['0', '0', '0.5', '0', '0', '0', 'base_link', 'gps_link'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    imu_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imu_tf',
        arguments=['0', '0', '0.2', '0', '0', '0', 'base_link', 'imu_link'],
        parameters=[{'use_sim_time': use_sim_time}],
    )

    diagnostic_node = Node(
        package='diagnostic_aggregator',
        executable='aggregator_node',
        name='diagnostic_aggregator',
        output='screen',
        parameters=[os.path.join(pkg_rover_bringup, 'config', 'diagnostics.yaml')],
        condition=IfCondition(launch_diagnostics),
    )

    launch_items = [
        use_sim_time_arg,
        launch_swerve_arg,
        launch_nav2_arg,
        launch_mission_arg,
        launch_localization_arg,
        launch_perception_arg,
        launch_diagnostics_arg,
        launch_zed_wrapper_arg,
        launch_wgs84_bridge_arg,
        swerve_params_arg,
        nav2_params_arg,
        mission_params_arg,
        perception_params_arg,
        waypoints_arg,
        zed_camera_model_arg,
        LogInfo(msg='========================================'),
        LogInfo(msg='  NUS MARS ROVER - AUTONAV SYSTEM'),
        LogInfo(msg='  SAR AUTONAV CANONICAL LAUNCH'),
        LogInfo(msg='========================================'),
        gps_tf,
        imu_tf,
        diagnostic_node,
        swerve_controller_node,
        swerve_odometry_node,
        TimerAction(
            period=2.0,
            actions=[ekf_local_node, ekf_global_node, navsat_transform_node],
        ),
        TimerAction(period=5.0, actions=[nav2_bringup]),
        TimerAction(period=8.0, actions=[perception_node]),
        TimerAction(period=10.0, actions=[mission_node, led_controller_node]),
    ]

    if zed_launch_actions:
        launch_items.insert(-2, TimerAction(period=7.0, actions=zed_launch_actions))
    else:
        launch_items.insert(
            -2,
            LogInfo(
                msg='zed_wrapper package not found; skipping camera wrapper launch. '
                'External camera source is expected.'
            ),
        )

    return LaunchDescription(launch_items)
