import pathlib

import yaml


ROOT = pathlib.Path(__file__).resolve().parents[1]


def load_yaml(path: pathlib.Path):
    with path.open('r', encoding='utf-8') as f:
        return yaml.safe_load(f)


def test_nav2_params_are_holonomic_ready():
    nav2_path = ROOT / 'src' / 'nav2_gps_waypoint_follower_demo' / 'config' / 'nav2_no_map_params.yaml'
    data = load_yaml(nav2_path)
    controller = data['controller_server']['ros__parameters']
    follow = controller['FollowPath']

    assert controller['min_y_velocity_threshold'] <= 0.01
    assert follow['max_vel_y'] > 0.0
    assert follow['acc_lim_y'] > 0.0
    assert follow['decel_lim_y'] < 0.0


def test_mission_params_include_settle_and_timeout_controls():
    mission_params_path = ROOT / 'src' / 'mission_state_machine' / 'config' / 'mission_params.yaml'
    data = load_yaml(mission_params_path)
    params = data['mission_state_machine']['ros__parameters']

    required = [
        'mission_timeout',
        'signal_duration',
        'search_timeout',
        'max_recovery_attempts',
        'recovery_delay',
        'settle_linear_velocity_threshold',
        'settle_angular_velocity_threshold',
        'settle_duration_sec',
        'settle_timeout_sec',
        'disable_navigation_for_testing',
        'cmd_vel_topic',
        'odom_topic',
    ]
    for key in required:
        assert key in params


def test_swerve_topics_match_controller_and_odometry():
    swerve_params_path = ROOT / 'src' / 'swerve_drive_controller' / 'config' / 'swerve_params.yaml'
    data = load_yaml(swerve_params_path)
    odom_params = data['swerve_odometry']['ros__parameters']

    assert odom_params['wheel_velocity_topic'] == 'wheel_velocities'
    assert odom_params['steering_angle_topic'] == 'steering_angles'


def test_perception_params_contract_exists():
    perception_params_path = ROOT / 'src' / 'eugene_cv_codes' / 'config' / 'perception_params.yaml'
    data = load_yaml(perception_params_path)
    params = data['camera_detector']['ros__parameters']

    for key in [
        'model_path',
        'confidence_threshold',
        'detection_cooldown_sec',
        'camera_topic',
        'enable_aruco',
        'enable_yolo',
    ]:
        assert key in params


def test_canonical_launch_wires_perception_and_mission():
    launch_file = ROOT / 'src' / 'rover_bringup' / 'launch' / 'full_system.launch.py'
    text = launch_file.read_text(encoding='utf-8')

    assert 'single canonical' not in text.lower() or 'full system integration launch' in text.lower()
    assert "package='eugene_cv_codes'" in text
    assert "executable='detector_node'" in text
    assert "package='mission_state_machine'" in text
    assert "executable='mission_node'" in text
    assert 'gps_waypoint_follower.launch.py' in text


def test_waypoints_file_has_entries():
    waypoints = load_yaml(ROOT / 'src' / 'mission_state_machine' / 'config' / 'waypoints.yaml')
    entries = waypoints.get('waypoints', [])
    assert len(entries) >= 1
    for wp in entries:
        assert 'latitude' in wp and 'longitude' in wp


def test_nav2_launch_has_portable_bringup_and_optional_zed():
    launch_file = ROOT / 'src' / 'nav2_gps_waypoint_follower_demo' / 'launch' / 'gps_waypoint_follower.launch.py'
    text = launch_file.read_text(encoding='utf-8')

    assert "PackageNotFoundError" in text
    assert "nav2_bringup_copy" in text
    assert "nav2_bringup" in text
    assert "launch_zed_wrapper" in text
    assert "launch_wgs84_bridge" in text
