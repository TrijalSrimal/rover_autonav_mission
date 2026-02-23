"""
Swerve Drive Controller Node for ROS 2
======================================

This node subscribes to /cmd_vel and publishes individual wheel velocity
commands and diagonal servo steering commands for a 4-wheel swerve drive
system with diagonal pairing.

Hardware Configuration:
- 4 independent wheel motors (velocity)
- 2 diagonal servo pairs:
    Diagonal A (FL+RR): one shared PWM servo
    Diagonal B (FR+RL): one shared PWM servo
- Servo range: [-π/2, +π/2]

Subscriptions:
    /cmd_vel (geometry_msgs/Twist): Robot velocity command

Publications:
    /wheel_velocities (std_msgs/Float64MultiArray): [FL, FR, RL, RR] wheel speeds (m/s)
    /swerve/diagonal_a/steering (std_msgs/Float64): FL+RR servo angle (rad)
    /swerve/diagonal_b/steering (std_msgs/Float64): FR+RL servo angle (rad)

    # Individual velocity topics for hardware interface
    /swerve/front_left/velocity (std_msgs/Float64)
    /swerve/front_right/velocity (std_msgs/Float64)
    /swerve/rear_left/velocity (std_msgs/Float64)
    /swerve/rear_right/velocity (std_msgs/Float64)

Parameters:
    wheelbase (float): Distance front-to-rear (m), default 0.5
    track_width (float): Distance left-to-right (m), default 0.4
    wheel_radius (float): Wheel radius (m), default 0.1
    max_wheel_speed (float): Max wheel velocity (m/s), default 2.5
    publish_rate (float): Control loop rate (Hz), default 50.0
    timeout (float): Cmd_vel timeout before stopping (s), default 0.5
    diagonal_pairing (bool): Enable diagonal servo pairing, default true
    servo_half_range (float): Max servo deflection (rad), default π/2

Author: Siddhant (NUS Mars Rover - AutoNav)
Date: February 2026
"""

import math

# Hardware servo mapping:
#   Software 0 rad (straight ahead) = 135° on servo
#   Software +π/2 rad (+90°)        = 225° on servo
#   Software -π/2 rad (-90°)        = 45°  on servo
#   Formula: hardware_deg = servo_center_offset + degrees(software_rad)

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64MultiArray, Float64

from .kinematics import SwerveKinematics


class SwerveControllerNode(Node):
    """ROS 2 node for swerve drive control with diagonal servo pairing."""
    
    WHEEL_NAMES = ['front_left', 'front_right', 'rear_left', 'rear_right']
    
    def __init__(self):
        super().__init__('swerve_drive_controller')
        
        # Declare parameters
        self.declare_parameter('wheelbase', 0.5)
        self.declare_parameter('track_width', 0.4)
        self.declare_parameter('wheel_radius', 0.1)
        self.declare_parameter('max_wheel_speed', 2.5)
        self.declare_parameter('max_steering_rate', 2.0)
        self.declare_parameter('publish_rate', 50.0)
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('publish_individual_topics', True)
        self.declare_parameter('diagonal_pairing', True)
        self.declare_parameter('servo_half_range', math.pi / 2)
        self.declare_parameter('servo_center_offset_deg', 135.0)
        
        # Get parameters
        wheelbase = self.get_parameter('wheelbase').value
        track_width = self.get_parameter('track_width').value
        wheel_radius = self.get_parameter('wheel_radius').value
        max_wheel_speed = self.get_parameter('max_wheel_speed').value
        max_steering_rate = self.get_parameter('max_steering_rate').value
        self.publish_rate = self.get_parameter('publish_rate').value
        self.cmd_vel_timeout = self.get_parameter('cmd_vel_timeout').value
        self.publish_individual = self.get_parameter('publish_individual_topics').value
        diagonal_pairing = self.get_parameter('diagonal_pairing').value
        servo_half_range = float(self.get_parameter('servo_half_range').value)
        self.servo_center_offset_deg = float(self.get_parameter('servo_center_offset_deg').value)
        
        # Initialize kinematics
        self.kinematics = SwerveKinematics(
            wheelbase=wheelbase,
            track_width=track_width,
            wheel_radius=wheel_radius,
            max_wheel_speed=max_wheel_speed,
            max_steering_rate=max_steering_rate,
            diagonal_pairing=diagonal_pairing,
            servo_half_range=servo_half_range,
        )
        
        # Current command and timestamp
        self.current_cmd = Twist()
        self.last_cmd_time = self.get_clock().now()
        
        # QoS for reliable communication
        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )
        
        # Subscriber
        self.cmd_vel_sub = self.create_subscription(
            Twist,
            'cmd_vel',
            self.cmd_vel_callback,
            qos
        )
        
        # Publishers - Array format for wheel velocities
        self.wheel_vel_pub = self.create_publisher(
            Float64MultiArray,
            'wheel_velocities',
            qos
        )
        
        # Publishers - Diagonal servo steering (2 topics instead of 4)
        self.diag_a_steering_pub = self.create_publisher(
            Float64,
            'swerve/diagonal_a/steering',
            qos
        )
        self.diag_b_steering_pub = self.create_publisher(
            Float64,
            'swerve/diagonal_b/steering',
            qos
        )
        
        # Publishers - Individual velocity topics (for hardware interface)
        if self.publish_individual:
            self.vel_pubs = {}
            for name in self.WHEEL_NAMES:
                self.vel_pubs[name] = self.create_publisher(
                    Float64,
                    f'swerve/{name}/velocity',
                    qos
                )
        
        # Control loop timer
        timer_period = 1.0 / self.publish_rate
        self.timer = self.create_timer(timer_period, self.control_loop)
        
        self.get_logger().info(
            f'Swerve Drive Controller initialized\n'
            f'  Wheelbase: {wheelbase} m\n'
            f'  Track width: {track_width} m\n'
            f'  Max speed: {max_wheel_speed} m/s\n'
            f'  Diagonal pairing: {diagonal_pairing}\n'
            f'  Servo range: ±{math.degrees(servo_half_range):.0f}°\n'
            f'  Servo center offset: {self.servo_center_offset_deg:.0f}° (hardware)\n'
            f'  Hardware range: {self.servo_center_offset_deg - math.degrees(servo_half_range):.0f}°–{self.servo_center_offset_deg + math.degrees(servo_half_range):.0f}°\n'
            f'  Rate: {self.publish_rate} Hz'
        )
    
    def cmd_vel_callback(self, msg: Twist):
        """Handle incoming velocity commands."""
        self.current_cmd = msg
        self.last_cmd_time = self.get_clock().now()
    
    def control_loop(self):
        """Main control loop - runs at publish_rate Hz."""
        # Check for command timeout
        time_since_cmd = (self.get_clock().now() - self.last_cmd_time).nanoseconds / 1e9
        
        if time_since_cmd > self.cmd_vel_timeout:
            vx, vy, omega = 0.0, 0.0, 0.0
        else:
            vx = self.current_cmd.linear.x
            vy = self.current_cmd.linear.y
            omega = self.current_cmd.angular.z
        
        # Calculate wheel commands using kinematics
        wheel_commands = self.kinematics.inverse_kinematics(vx, vy, omega)
        
        # Publish wheel velocities (array)
        vel_msg = Float64MultiArray()
        vel_msg.data = [cmd.velocity for cmd in wheel_commands]
        self.wheel_vel_pub.publish(vel_msg)
        
        # Publish diagonal servo angles (converted to hardware degrees)
        diag_a, diag_b = self.kinematics.get_diagonal_angles(wheel_commands)
        
        diag_a_msg = Float64()
        diag_a_msg.data = self._to_hardware_degrees(diag_a)
        self.diag_a_steering_pub.publish(diag_a_msg)
        
        diag_b_msg = Float64()
        diag_b_msg.data = self._to_hardware_degrees(diag_b)
        self.diag_b_steering_pub.publish(diag_b_msg)
        
        # Publish individual velocity topics
        if self.publish_individual:
            for i, name in enumerate(self.WHEEL_NAMES):
                vel_msg = Float64()
                vel_msg.data = wheel_commands[i].velocity
                self.vel_pubs[name].publish(vel_msg)


    def _to_hardware_degrees(self, angle_rad: float) -> float:
        """Convert software angle (radians, 0=straight) to hardware servo degrees.

        Software:  -π/2  ...  0  ...  +π/2
        Hardware:   45°  ... 135° ... 225°
        """
        return self.servo_center_offset_deg + math.degrees(angle_rad)


def main(args=None):
    rclpy.init(args=args)
    node = SwerveControllerNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
