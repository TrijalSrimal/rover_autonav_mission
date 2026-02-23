"""
Swerve Drive Odometry Node for ROS 2
====================================

This node computes robot odometry from wheel encoder feedback using
forward kinematics of the swerve drive system.

Subscriptions:
    /wheel_velocities_feedback (std_msgs/Float64MultiArray): Actual wheel velocities
    /steering_angles_feedback (std_msgs/Float64MultiArray): Actual steering angles

Publications:
    /odom (nav_msgs/Odometry): Robot odometry
    /tf (tf2_msgs/TFMessage): odom → base_link transform

Parameters:
    wheelbase, track_width, wheel_radius: Rover geometry
    odom_frame: Frame ID for odometry (default: "odom")
    base_frame: Frame ID for robot base (default: "base_link")
    publish_tf: Whether to publish TF transform (default: True)

Author: Siddhant (NUS Mars Rover - AutoNav)
Date: February 2026
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64MultiArray
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped, Quaternion
from tf2_ros import TransformBroadcaster
import math

from .kinematics import SwerveKinematics, WheelState


def quaternion_from_yaw(yaw: float) -> Quaternion:
    """Create quaternion from yaw angle (rotation about Z axis)."""
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


class OdometryNode(Node):
    """ROS 2 node for swerve drive odometry calculation."""
    
    def __init__(self):
        super().__init__('swerve_odometry')
        
        # Declare parameters
        self.declare_parameter('wheelbase', 0.5)
        self.declare_parameter('track_width', 0.4)
        self.declare_parameter('wheel_radius', 0.1)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', True)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('wheel_velocity_topic', 'wheel_velocities')
        self.declare_parameter('steering_angle_topic', 'steering_angles')
        
        # Get parameters
        wheelbase = self.get_parameter('wheelbase').value
        track_width = self.get_parameter('track_width').value
        wheel_radius = self.get_parameter('wheel_radius').value
        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.publish_tf = self.get_parameter('publish_tf').value
        self.publish_rate = self.get_parameter('publish_rate').value
        wheel_velocity_topic = self.get_parameter('wheel_velocity_topic').value
        steering_angle_topic = self.get_parameter('steering_angle_topic').value
        
        # Initialize kinematics
        self.kinematics = SwerveKinematics(
            wheelbase=wheelbase,
            track_width=track_width,
            wheel_radius=wheel_radius
        )
        
        # Odometry state
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.omega = 0.0
        
        # Latest feedback
        self.wheel_velocities = [0.0, 0.0, 0.0, 0.0]
        self.steering_angles = [0.0, 0.0, 0.0, 0.0]
        self.last_update_time = self.get_clock().now()
        
        # QoS
        qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, depth=10)
        
        # Subscribers
        self.vel_sub = self.create_subscription(
            Float64MultiArray,
            wheel_velocity_topic,
            self.velocities_callback,
            qos
        )
        self.steer_sub = self.create_subscription(
            Float64MultiArray,
            steering_angle_topic,
            self.steering_callback,
            qos
        )
        
        # Publishers
        self.odom_pub = self.create_publisher(Odometry, 'odom', qos)
        
        # TF broadcaster
        if self.publish_tf:
            self.tf_broadcaster = TransformBroadcaster(self)
        
        # Update timer
        timer_period = 1.0 / self.publish_rate
        self.timer = self.create_timer(timer_period, self.update_odometry)
        
        self.get_logger().info(
            f'Swerve Odometry Node initialized (vel_topic={wheel_velocity_topic}, '
            f'steer_topic={steering_angle_topic})'
        )
    
    def velocities_callback(self, msg: Float64MultiArray):
        """Handle wheel velocity feedback."""
        if len(msg.data) >= 4:
            self.wheel_velocities = list(msg.data[:4])
    
    def steering_callback(self, msg: Float64MultiArray):
        """Handle steering angle feedback."""
        if len(msg.data) >= 4:
            self.steering_angles = list(msg.data[:4])
    
    def update_odometry(self):
        """Calculate and publish odometry."""
        current_time = self.get_clock().now()
        dt = (current_time - self.last_update_time).nanoseconds / 1e9
        self.last_update_time = current_time
        
        if dt <= 0 or dt > 1.0:  # Skip invalid dt
            return
        
        # Create wheel states for forward kinematics
        wheel_states = []
        for i in range(4):
            wx, wy = self.kinematics.wheel_positions[i]
            wheel_states.append(WheelState(
                velocity=self.wheel_velocities[i],
                steering_angle=self.steering_angles[i],
                position_x=wx,
                position_y=wy
            ))
        
        # Calculate robot velocity using forward kinematics
        self.vx, self.vy, self.omega = self.kinematics.forward_kinematics(wheel_states)
        
        # Integrate pose (simple Euler integration)
        # Transform velocities from robot frame to world frame
        cos_theta = math.cos(self.theta)
        sin_theta = math.sin(self.theta)
        
        dx_world = (self.vx * cos_theta - self.vy * sin_theta) * dt
        dy_world = (self.vx * sin_theta + self.vy * cos_theta) * dt
        dtheta = self.omega * dt
        
        self.x += dx_world
        self.y += dy_world
        self.theta += dtheta
        
        # Normalize theta to [-pi, pi]
        while self.theta > math.pi:
            self.theta -= 2 * math.pi
        while self.theta < -math.pi:
            self.theta += 2 * math.pi
        
        # Publish odometry message
        self.publish_odometry(current_time)
        
        # Publish TF transform
        if self.publish_tf:
            self.publish_transform(current_time)
    
    def publish_odometry(self, stamp):
        """Publish nav_msgs/Odometry message."""
        odom = Odometry()
        odom.header.stamp = stamp.to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        
        # Position
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = quaternion_from_yaw(self.theta)
        
        # Velocity (in robot frame)
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = self.vy
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0
        odom.twist.twist.angular.z = self.omega
        
        # Covariance (simple diagonal)
        # TODO: Calculate proper covariance based on wheel slip etc.
        pose_cov = [0.01] * 36
        twist_cov = [0.01] * 36
        odom.pose.covariance = pose_cov
        odom.twist.covariance = twist_cov
        
        self.odom_pub.publish(odom)
    
    def publish_transform(self, stamp):
        """Publish odom → base_link transform."""
        t = TransformStamped()
        t.header.stamp = stamp.to_msg()
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        
        t.transform.translation.x = self.x
        t.transform.translation.y = self.y
        t.transform.translation.z = 0.0
        
        q = quaternion_from_yaw(self.theta)
        t.transform.rotation = q
        
        self.tf_broadcaster.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = OdometryNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
