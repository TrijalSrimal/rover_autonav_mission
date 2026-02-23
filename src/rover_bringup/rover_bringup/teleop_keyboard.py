"""
Teleop Keyboard Control for Swerve Drive
==========================================

Manual control using keyboard for SAR demo.

Controls:
    W/S     - Forward/Backward
    A/D     - Strafe Left/Right (swerve advantage!)
    Q/E     - Rotate Left/Right
    SPACE   - Emergency Stop
    
    1-5     - Speed presets (0.5, 1.0, 1.5, 2.0 m/s)

Usage:
    ros2 run rover_bringup teleop_keyboard

Author: Siddhant (NUS Mars Rover)
"""

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

import sys
import termios
import tty
import select


# Key bindings
MOVE_BINDINGS = {
    'w': (1.0, 0.0, 0.0),    # Forward
    's': (-1.0, 0.0, 0.0),   # Backward
    'a': (0.0, 1.0, 0.0),    # Strafe left
    'd': (0.0, -1.0, 0.0),   # Strafe right
    'q': (0.0, 0.0, 1.0),    # Rotate left
    'e': (0.0, 0.0, -1.0),   # Rotate right
    
    # Diagonals (swerve can do this!)
    'z': (1.0, 1.0, 0.0),    # Forward-left
    'c': (1.0, -1.0, 0.0),   # Forward-right
}

SPEED_BINDINGS = {
    '1': 0.5,
    '2': 1.0,
    '3': 1.5,
    '4': 2.0,
    '5': 2.5,
}

HELP_MSG = """
╔═══════════════════════════════════════════════════════════════╗
║          NUS MARS ROVER - SWERVE DRIVE TELEOP                ║
╠═══════════════════════════════════════════════════════════════╣
║                                                               ║
║   Movement:           Rotation:         Speed:                ║
║       W                                  1 = 0.5 m/s          ║
║     A   D             Q     E            2 = 1.0 m/s          ║
║       S                                  3 = 1.5 m/s          ║
║                                          4 = 2.0 m/s          ║
║   Strafe:             Diagonal:                               ║
║     A = Left            Z = Fwd-Left                          ║
║     D = Right           C = Fwd-Right                         ║
║                                                               ║
║   SPACE = Stop         ESC = Quit                             ║
║                                                               ║
╚═══════════════════════════════════════════════════════════════╝

Current speed: {speed:.1f} m/s | Angular: {angular:.1f} rad/s
"""


class TeleopKeyboard(Node):
    def __init__(self):
        super().__init__('teleop_keyboard')
        
        # Publishers
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.estop_pub = self.create_publisher(Bool, 'emergency_stop', 10)
        
        # Speed settings
        self.linear_speed = 1.0   # m/s
        self.angular_speed = 1.5  # rad/s
        
        # Current velocity
        self.vx = 0.0
        self.vy = 0.0
        self.vth = 0.0
        
        # Terminal settings
        self.settings = termios.tcgetattr(sys.stdin)
        
        self.get_logger().info('Teleop keyboard started')
        self.print_help()
    
    def print_help(self):
        """Print control help."""
        print(HELP_MSG.format(speed=self.linear_speed, angular=self.angular_speed))
    
    def get_key(self, timeout=0.1):
        """Get keyboard input."""
        tty.setraw(sys.stdin.fileno())
        rlist, _, _ = select.select([sys.stdin], [], [], timeout)
        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ''
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
        return key
    
    def run(self):
        """Main teleop loop."""
        try:
            while rclpy.ok():
                key = self.get_key()
                
                if key == '\x1b':  # ESC
                    break
                
                elif key == ' ':  # Space = stop
                    self.vx = 0.0
                    self.vy = 0.0
                    self.vth = 0.0
                    # Also trigger e-stop
                    estop_msg = Bool()
                    estop_msg.data = True
                    self.estop_pub.publish(estop_msg)
                    print('\n🛑 EMERGENCY STOP!')
                
                elif key in MOVE_BINDINGS:
                    vx, vy, vth = MOVE_BINDINGS[key]
                    self.vx = vx * self.linear_speed
                    self.vy = vy * self.linear_speed
                    self.vth = vth * self.angular_speed
                
                elif key in SPEED_BINDINGS:
                    self.linear_speed = SPEED_BINDINGS[key]
                    self.angular_speed = self.linear_speed * 1.5
                    print(f'\n⚡ Speed: {self.linear_speed:.1f} m/s')
                
                elif key == 'h':
                    self.print_help()
                
                elif key == '':
                    # No key pressed - gradually stop (coast)
                    self.vx *= 0.8
                    self.vy *= 0.8
                    self.vth *= 0.8
                    if abs(self.vx) < 0.01:
                        self.vx = 0.0
                    if abs(self.vy) < 0.01:
                        self.vy = 0.0
                    if abs(self.vth) < 0.01:
                        self.vth = 0.0
                
                # Publish velocity
                twist = Twist()
                twist.linear.x = self.vx
                twist.linear.y = self.vy
                twist.angular.z = self.vth
                self.cmd_pub.publish(twist)
                
                # Status line
                status = f'\rVel: x={self.vx:+.2f} y={self.vy:+.2f} θ={self.vth:+.2f}  '
                print(status, end='', flush=True)
        
        except Exception as e:
            self.get_logger().error(f'Error: {e}')
        
        finally:
            # Stop robot
            twist = Twist()
            self.cmd_pub.publish(twist)
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.settings)
            print('\nTeleop stopped.')


def main(args=None):
    rclpy.init(args=args)
    node = TeleopKeyboard()
    
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
