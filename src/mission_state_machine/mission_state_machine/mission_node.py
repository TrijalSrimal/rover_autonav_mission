"""Mission state machine node for SAR autonomous navigation."""

from __future__ import annotations

import time
from typing import Optional

import rclpy
import yaml
from geographic_msgs.msg import GeoPose
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import NavSatFix
from std_msgs.msg import Bool, String

from .states import DetectionType, MissionContext, MissionState, Waypoint, define_transitions

try:
    from nav2_msgs.action import FollowGPSWaypoints, NavigateToPose
except ImportError:  # pragma: no cover - depends on installed Nav2 message set
    FollowGPSWaypoints = None
    NavigateToPose = None


class MissionNode(Node):
    """ROS2 mission orchestration node."""

    def __init__(self):
        super().__init__('mission_state_machine')

        self.cb_group = ReentrantCallbackGroup()

        self.declare_parameter('waypoints_file', '')
        self.declare_parameter('mission_timeout', 3600.0)
        self.declare_parameter('signal_duration', 5.0)
        self.declare_parameter('search_timeout', 60.0)
        self.declare_parameter('max_recovery_attempts', 3)
        self.declare_parameter('recovery_delay', 3.0)

        self.declare_parameter('search_rotation_speed', 0.35)
        self.declare_parameter('settle_linear_velocity_threshold', 0.05)
        self.declare_parameter('settle_angular_velocity_threshold', 0.10)
        self.declare_parameter('settle_duration_sec', 0.5)
        self.declare_parameter('settle_timeout_sec', 3.0)
        self.declare_parameter('disable_navigation_for_testing', False)

        self.declare_parameter('cmd_vel_topic', 'cmd_vel')
        self.declare_parameter('odom_topic', 'odometry/local')

        self.mission_ctx = MissionContext(
            mission_timeout=float(self.get_parameter('mission_timeout').value),
            signal_duration=float(self.get_parameter('signal_duration').value),
            max_failures=int(self.get_parameter('max_recovery_attempts').value),
            recovery_delay=float(self.get_parameter('recovery_delay').value),
        )

        self.search_rotation_speed = float(self.get_parameter('search_rotation_speed').value)
        self.settle_linear_threshold = float(self.get_parameter('settle_linear_velocity_threshold').value)
        self.settle_angular_threshold = float(self.get_parameter('settle_angular_velocity_threshold').value)
        self.settle_duration = float(self.get_parameter('settle_duration_sec').value)
        self.settle_timeout = float(self.get_parameter('settle_timeout_sec').value)
        self.disable_navigation_for_testing = bool(
            self.get_parameter('disable_navigation_for_testing').value
        )

        self.current_state = MissionState.IDLE
        self.transitions = define_transitions()

        waypoints_file = self.get_parameter('waypoints_file').value
        if waypoints_file:
            self.load_waypoints(waypoints_file)

        reliable_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=10)

        self.status_pub = self.create_publisher(String, 'mission_status', reliable_qos)
        self.led_pub = self.create_publisher(String, 'led_command', reliable_qos)
        self.cmd_vel_pub = self.create_publisher(
            Twist, self.get_parameter('cmd_vel_topic').value, reliable_qos
        )

        self.detection_sub = self.create_subscription(
            String, 'detection', self.detection_callback, reliable_qos, callback_group=self.cb_group
        )
        self.gps_sub = self.create_subscription(
            NavSatFix, 'gps/fix', self.gps_callback, reliable_qos, callback_group=self.cb_group
        )
        self.odom_sub = self.create_subscription(
            Odometry,
            self.get_parameter('odom_topic').value,
            self.odom_callback,
            reliable_qos,
            callback_group=self.cb_group,
        )
        self.estop_sub = self.create_subscription(
            Bool, 'emergency_stop', self.estop_callback, reliable_qos, callback_group=self.cb_group
        )
        self.start_sub = self.create_subscription(
            Bool, 'start_mission', self.start_mission_callback, reliable_qos, callback_group=self.cb_group
        )

        self.nav_client = None
        self.gps_nav_client = None
        if NavigateToPose is not None:
            self.nav_client = ActionClient(
                self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb_group
            )
        if FollowGPSWaypoints is not None:
            self.gps_nav_client = ActionClient(
                self, FollowGPSWaypoints, 'follow_gps_waypoints', callback_group=self.cb_group
            )
        else:
            self.get_logger().warn(
                'FollowGPSWaypoints action is unavailable in this environment. '
                'Set disable_navigation_for_testing:=true for mission FSM dry-runs, '
                'or install Nav2 GPS action support for full autonomy runs.'
            )

        self.nav_goal_handle = None
        self.nav_in_progress = False
        self.current_gps = None

        self.latest_linear_speed = 0.0
        self.latest_angular_speed = 0.0

        self.nav_arrival_pending_search = False
        self.nav_arrival_time = 0.0

        self.signal_pending = False
        self.signal_pending_since = 0.0

        self._settle_start_time: Optional[float] = None

        self.state_timer = self.create_timer(0.1, self.state_machine_tick, callback_group=self.cb_group)

        self.get_logger().info('Mission State Machine initialized')
        self.get_logger().info(f'Loaded {len(self.mission_ctx.waypoints)} waypoints')
        self.publish_status()

    def load_waypoints(self, filepath: str) -> None:
        try:
            with open(filepath, 'r', encoding='utf-8') as file_obj:
                data = yaml.safe_load(file_obj)

            for i, wp_data in enumerate(data.get('waypoints', [])):
                waypoint = Waypoint(
                    id=i + 1,
                    latitude=wp_data['latitude'],
                    longitude=wp_data['longitude'],
                    name=wp_data.get('name', f'Waypoint {i + 1}'),
                    search_radius=wp_data.get('search_radius', 3.0),
                    search_timeout=wp_data.get(
                        'search_timeout', self.get_parameter('search_timeout').value
                    ),
                )
                self.mission_ctx.waypoints.append(waypoint)

            self.get_logger().info(
                f'Loaded {len(self.mission_ctx.waypoints)} waypoints from {filepath}'
            )
        except Exception as exc:
            self.get_logger().error(f'Failed to load waypoints: {exc}')

    def detection_callback(self, msg: String) -> None:
        detection_str = msg.data.upper().strip()

        detection_map = {
            'ARUCO': DetectionType.ARUCO_MARKER,
            'MARKER': DetectionType.ARUCO_MARKER,
            'MALLET': DetectionType.MALLET,
            'HAMMER': DetectionType.MALLET,
            'BOTTLE': DetectionType.WATER_BOTTLE,
            'WATER': DetectionType.WATER_BOTTLE,
        }

        for key, det_type in detection_map.items():
            if key in detection_str:
                self.mission_ctx.record_detection(det_type)
                self.get_logger().info(f'Detection recorded: {det_type.name}')
                return

        if detection_str and detection_str != 'NONE':
            self.mission_ctx.record_detection(DetectionType.UNKNOWN_OBJECT)
            self.get_logger().info('Detection recorded: UNKNOWN_OBJECT')

    def gps_callback(self, msg: NavSatFix) -> None:
        self.current_gps = msg

    def odom_callback(self, msg: Odometry) -> None:
        vx = float(msg.twist.twist.linear.x)
        vy = float(msg.twist.twist.linear.y)
        wz = float(msg.twist.twist.angular.z)
        self.latest_linear_speed = (vx * vx + vy * vy) ** 0.5
        self.latest_angular_speed = abs(wz)

    def estop_callback(self, msg: Bool) -> None:
        if msg.data:
            self.mission_ctx.emergency_stop = True
            self.cancel_navigation()
            self.stop_rover()
            self.set_led('RED')
            self.get_logger().warn('EMERGENCY STOP TRIGGERED')

    def start_mission_callback(self, msg: Bool) -> None:
        if msg.data and self.current_state == MissionState.IDLE:
            self.mission_ctx.mission_start_time = time.time()
            self.get_logger().info('Mission START command received')

    def state_machine_tick(self) -> None:
        if (
            self.mission_ctx.mission_start_time > 0
            and not self.mission_ctx.mission_complete
            and self.current_state != MissionState.EMERGENCY_STOP
            and self.mission_ctx.mission_elapsed > self.mission_ctx.mission_timeout
        ):
            self.get_logger().warn('Mission timeout reached; stopping mission.')
            self.transition_to(MissionState.COMPLETE, 'mission_timeout')
            self.publish_status()
            return

        for transition in self.transitions:
            if transition.from_state == self.current_state and transition.check(self.mission_ctx):
                self.transition_to(transition.to_state, transition.name)
                break

        self.execute_state()
        self.publish_status()

    def transition_to(self, new_state: MissionState, reason: str = '') -> None:
        old_state = self.current_state
        self.current_state = new_state
        self.mission_ctx.reset_for_state(preserve_detection=(new_state == MissionState.SIGNAL))
        self._settle_start_time = None

        self.get_logger().info(
            f'State transition: {old_state.name} -> {new_state.name} [{reason}]'
        )
        self.on_state_enter(new_state)

    def on_state_enter(self, state: MissionState) -> None:
        if state == MissionState.NAVIGATE:
            self.nav_arrival_pending_search = False
            self.nav_arrival_time = 0.0
            self.signal_pending = False
            self.start_navigation()
            self.set_led('OFF')

        elif state == MissionState.SEARCH:
            self.mission_ctx.search_start_time = time.time()
            self.signal_pending = False
            self.signal_pending_since = 0.0
            self.set_led('OFF')
            self.get_logger().info(f'Searching at {self.mission_ctx.current_waypoint}')

        elif state == MissionState.SIGNAL:
            self.stop_rover()
            detection = self.mission_ctx.last_detection
            self.set_led('BLUE')
            self.get_logger().info(f'SIGNALING: {detection.name} detected!')

        elif state == MissionState.RECOVER:
            self.cancel_navigation()
            self.stop_rover()
            self.set_led('RED')
            self.get_logger().warn(
                f'Recovery attempt {self.mission_ctx.consecutive_failures}/{self.mission_ctx.max_failures}'
            )

        elif state == MissionState.CHECK_NEXT:
            self.mission_ctx.advance_waypoint()

        elif state == MissionState.COMPLETE:
            self.cancel_navigation()
            self.stop_rover()
            self.set_led('GREEN')
            self.mission_ctx.mission_complete = True
            self.get_logger().info(
                f'MISSION COMPLETE! Detections: {self.mission_ctx.total_detections}/'
                f'{len(self.mission_ctx.waypoints)}'
            )

        elif state == MissionState.EMERGENCY_STOP:
            self.cancel_navigation()
            self.stop_rover()
            self.set_led('RED')

    def execute_state(self) -> None:
        if self.current_state == MissionState.NAVIGATE:
            self.execute_navigate_state()
        elif self.current_state == MissionState.SEARCH:
            self.execute_search_state()
        elif self.current_state == MissionState.SIGNAL:
            self.stop_rover()
        elif self.current_state == MissionState.RECOVER:
            self.execute_recover_state()

    def execute_navigate_state(self) -> None:
        if not self.nav_arrival_pending_search:
            return

        self.stop_rover()
        now = time.time()

        if self.motion_settled(now):
            self.nav_arrival_pending_search = False
            self.transition_to(MissionState.SEARCH, 'waypoint_reached_and_settled')
            return

        if now - self.nav_arrival_time > self.settle_timeout:
            self.get_logger().warn('Navigation reached but rover did not settle in time.')
            self.enter_recovery('settle_timeout_after_nav')

    def execute_search_state(self) -> None:
        if self.mission_ctx.current_detection != DetectionType.NONE:
            if not self.signal_pending:
                self.signal_pending = True
                self.signal_pending_since = time.time()

            self.stop_rover()
            now = time.time()
            if self.motion_settled(now):
                self.signal_pending = False
                self.transition_to(MissionState.SIGNAL, 'object_detected_and_settled')
                return

            if now - self.signal_pending_since > self.settle_timeout:
                self.get_logger().warn('Detection occurred but settle timeout reached.')
                self.enter_recovery('settle_timeout_before_signal')
            return

        cmd = Twist()
        cmd.angular.z = self.search_rotation_speed
        self.cmd_vel_pub.publish(cmd)

    def execute_recover_state(self) -> None:
        self.stop_rover()
        elapsed = time.time() - self.mission_ctx.state_start_time
        if elapsed < self.mission_ctx.recovery_delay:
            return

        if self.mission_ctx.consecutive_failures < self.mission_ctx.max_failures:
            self.transition_to(MissionState.NAVIGATE, 'recovery_retry')
        else:
            self.transition_to(MissionState.CHECK_NEXT, 'max_failures_skip_waypoint')

    def motion_settled(self, now: Optional[float] = None) -> bool:
        now = now if now is not None else time.time()
        below_threshold = (
            self.latest_linear_speed <= self.settle_linear_threshold
            and self.latest_angular_speed <= self.settle_angular_threshold
        )

        if not below_threshold:
            self._settle_start_time = None
            return False

        if self._settle_start_time is None:
            self._settle_start_time = now
            return False

        return (now - self._settle_start_time) >= self.settle_duration

    def start_navigation(self) -> None:
        waypoint = self.mission_ctx.current_waypoint
        if not waypoint:
            self.get_logger().error('No waypoint to navigate to')
            return

        if self.disable_navigation_for_testing:
            self.get_logger().warn(
                'Navigation disabled for testing; simulating NAVIGATE arrival.'
            )
            self.nav_arrival_pending_search = True
            self.nav_arrival_time = time.time()
            self._settle_start_time = None
            return

        if self.gps_nav_client is None:
            self.get_logger().error(
                'Cannot start GPS navigation: FollowGPSWaypoints action client unavailable.'
            )
            self.enter_recovery('gps_action_unavailable')
            return

        self.get_logger().info(f'Navigating to {waypoint}')
        if self.gps_nav_client.wait_for_server(timeout_sec=1.0):
            self.send_gps_goal(waypoint)
        else:
            self.get_logger().warn('GPS nav action server not available')
            self.enter_recovery('gps_nav_server_missing')

    def send_gps_goal(self, waypoint: Waypoint) -> None:
        goal = FollowGPSWaypoints.Goal()

        geopose = GeoPose()
        geopose.position.latitude = waypoint.latitude
        geopose.position.longitude = waypoint.longitude
        geopose.position.altitude = 0.0
        goal.gps_poses = [geopose]

        self.nav_in_progress = True
        future = self.gps_nav_client.send_goal_async(goal, feedback_callback=self.nav_feedback_callback)
        future.add_done_callback(self.nav_goal_response_callback)

    def nav_goal_response_callback(self, future) -> None:
        self.nav_goal_handle = future.result()
        if not self.nav_goal_handle.accepted:
            self.get_logger().error('Navigation goal rejected')
            self.enter_recovery('nav_goal_rejected')
            return

        self.get_logger().info('Navigation goal accepted')
        result_future = self.nav_goal_handle.get_result_async()
        result_future.add_done_callback(self.nav_result_callback)

    def nav_feedback_callback(self, feedback_msg) -> None:
        _ = feedback_msg

    def nav_result_callback(self, future) -> None:
        self.nav_in_progress = False
        self.nav_goal_handle = None

        result = future.result().result
        if len(result.missed_waypoints) == 0:
            self.nav_arrival_pending_search = True
            self.nav_arrival_time = time.time()
            self._settle_start_time = None
            self.get_logger().info('Navigation succeeded; waiting for settle before SEARCH')
        else:
            self.get_logger().warn('Navigation failed')
            self.enter_recovery('nav_failed')

    def enter_recovery(self, reason: str) -> None:
        self.mission_ctx.consecutive_failures += 1
        self.nav_arrival_pending_search = False
        self.signal_pending = False
        self.transition_to(MissionState.RECOVER, reason)

    def cancel_navigation(self) -> None:
        if self.nav_goal_handle:
            self.nav_goal_handle.cancel_goal_async()
            self.nav_goal_handle = None
        self.nav_in_progress = False

    def stop_rover(self) -> None:
        msg = Twist()
        self.cmd_vel_pub.publish(msg)

    def set_led(self, color: str) -> None:
        msg = String()
        msg.data = color.upper()
        self.led_pub.publish(msg)

    def publish_status(self) -> None:
        wp = self.mission_ctx.current_waypoint
        wp_str = f'WP{wp.id}/{len(self.mission_ctx.waypoints)}' if wp else 'Done'

        status = (
            f'State: {self.current_state.name} | Waypoint: {wp_str} | '
            f'Detections: {self.mission_ctx.total_detections} | '
            f'v={self.latest_linear_speed:.2f}m/s w={self.latest_angular_speed:.2f}rad/s | '
            f'Elapsed: {self.mission_ctx.mission_elapsed:.0f}s'
        )

        msg = String()
        msg.data = status
        self.status_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionNode()

    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
