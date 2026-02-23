# Copyright (c) 2018 Intel Corporation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory

from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from nav2_common.launch import RewrittenYaml
from launch_ros.actions import Node

def generate_launch_description():
    # Get the launch directory
    try:
        bringup_dir = get_package_share_directory('nav2_bringup_copy')
    except PackageNotFoundError:
        bringup_dir = get_package_share_directory('nav2_bringup')
    gps_wpf_dir = get_package_share_directory(
        "nav2_gps_waypoint_follower_demo")
    try:
        zed_wrapper_dir = get_package_share_directory("zed_wrapper")
    except PackageNotFoundError:
        zed_wrapper_dir = None
    launch_dir = os.path.join(gps_wpf_dir, 'launch')
    params_dir = os.path.join(gps_wpf_dir, "config")
    nav2_params = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_zed_wrapper = LaunchConfiguration('launch_zed_wrapper')
    configured_params = RewrittenYaml(
        source_file=nav2_params, root_key="", param_rewrites="", convert_types=True
    )

    urdf = os.path.join(gps_wpf_dir, 'urdf', 'rover.urdf')
    with open(urdf, 'r') as infp:
        robot_description = infp.read()

    use_rviz = LaunchConfiguration('use_rviz')
    use_mapviz = LaunchConfiguration('use_mapviz')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='True',
        description='Use simulation time'
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(params_dir, "nav2_no_map_params.yaml"),
        description='Path to Nav2 params file'
    )

    declare_use_zed_wrapper_cmd = DeclareLaunchArgument(
        'launch_zed_wrapper',
        default_value='False',
        description='Whether to launch zed_wrapper camera node'
    )

    launch_wgs84_bridge = LaunchConfiguration('launch_wgs84_bridge')
    declare_launch_wgs84_cmd = DeclareLaunchArgument(
        'launch_wgs84_bridge',
        default_value='False',
        description='Whether to launch /enu_coords -> /gps/fix bridge (requires custom message package)'
    )

    declare_use_rviz_cmd = DeclareLaunchArgument(
        'use_rviz',
        default_value='False',
        description='Whether to start RVIZ')

    declare_use_mapviz_cmd = DeclareLaunchArgument(
        'use_mapviz',
        default_value='False',
        description='Whether to start mapviz')

    gazebo_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'gazebo_gps_world.launch.py'))
    )

    robot_localization_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'dual_ekf_navsat.launch.py'))
    )

    navigation2_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "params_file": configured_params,
            "autostart": "True",
        }.items(),
    )

    start_robot_state_publisher_cmd = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        arguments=[urdf])

    rviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_dir, "launch", 'rviz_launch.py')),
        condition=IfCondition(use_rviz)
    )

    mapviz_cmd = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(launch_dir, 'mapviz.launch.py')),
        condition=IfCondition(use_mapviz)
    )

    publish_wgs_command = Node(
        package="nav2_gps_waypoint_follower_demo",
        executable='wgs84',
        condition=IfCondition(launch_wgs84_bridge),
    )
    publish_zed_static_transform_cmd = Node(package="nav2_gps_waypoint_follower_demo", executable='zed_tf_pub')

    start_zed_wrapper_cmd = None
    if zed_wrapper_dir:
        start_zed_wrapper_cmd = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(zed_wrapper_dir, "launch", "zed_camera.launch.py")
            ),
            launch_arguments={
                "camera_model": "zedx",
                "sim_mode": "true",
                "use_sim_time": use_sim_time,
                "enable_gnss": "true",
            }.items(),
            condition=IfCondition(use_zed_wrapper),
        )

    # Create the launch description and populate
    ld = LaunchDescription()

    # simulator launch
    # ld.add_action(gazebo_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_use_zed_wrapper_cmd)
    ld.add_action(declare_launch_wgs84_cmd)
    ld.add_action(publish_wgs_command)
    ld.add_action(publish_zed_static_transform_cmd)
    ld.add_action(start_robot_state_publisher_cmd)
    if start_zed_wrapper_cmd is not None:
        ld.add_action(start_zed_wrapper_cmd)
    # robot localization launch
    # ld.add_action(robot_localization_cmd)

    # navigation2 launch
    ld.add_action(navigation2_cmd)

    # viz launch
    ld.add_action(declare_use_rviz_cmd)
    ld.add_action(rviz_cmd)
    ld.add_action(declare_use_mapviz_cmd)
    ld.add_action(mapviz_cmd)

    return ld
