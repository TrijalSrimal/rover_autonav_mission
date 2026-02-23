"""
LED Controller Node for ROS 2
==============================

Controls indicator LEDs based on mission state.

URC 2026 LED Requirements:
- RED: Obstacle detected / Emergency stop / Recovery mode
- BLUE: Object/marker detected (must stop for 5 seconds)
- GREEN: Navigation complete / Mission success

Hardware Interface:
- GPIO pins on Jetson Orin NX
- Or RGB LED strip via PWM/I2C

Topics Subscribed:
    /led_command (std_msgs/String): LED color command

Author: Siddhant (NUS Mars Rover - AutoNav)
"""

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

import time
from typing import Optional
from enum import Enum


class LedColor(Enum):
    """LED color options."""
    OFF = 0
    RED = 1
    GREEN = 2
    BLUE = 3
    YELLOW = 4  # RED + GREEN
    CYAN = 5    # GREEN + BLUE
    MAGENTA = 6 # RED + BLUE
    WHITE = 7   # ALL


class LedController(Node):
    """
    ROS 2 node for LED control.
    
    Provides visual feedback for mission status per URC rules.
    """
    
    def __init__(self):
        super().__init__('led_controller')
        
        # Parameters
        self.declare_parameter('use_gpio', False)
        self.declare_parameter('gpio_red', 12)
        self.declare_parameter('gpio_green', 13)
        self.declare_parameter('gpio_blue', 18)
        self.declare_parameter('blink_enabled', True)
        self.declare_parameter('blink_rate', 2.0)  # Hz
        
        self.use_gpio = self.get_parameter('use_gpio').value
        self.gpio_pins = {
            'RED': self.get_parameter('gpio_red').value,
            'GREEN': self.get_parameter('gpio_green').value,
            'BLUE': self.get_parameter('gpio_blue').value,
        }
        self.blink_enabled = self.get_parameter('blink_enabled').value
        self.blink_rate = self.get_parameter('blink_rate').value
        
        # State
        self.current_color: str = 'OFF'
        self.blink_state = False
        self.should_blink = False
        
        # Initialize GPIO if enabled
        self.gpio = None
        if self.use_gpio:
            self.init_gpio()
        
        # Subscriber
        self.led_sub = self.create_subscription(
            String, 'led_command', self.led_command_callback, 10)
        
        # Status publisher (for feedback)
        self.status_pub = self.create_publisher(String, 'led_status', 10)
        
        # Blink timer
        if self.blink_enabled:
            self.blink_timer = self.create_timer(
                1.0 / (self.blink_rate * 2), self.blink_tick)
        
        self.get_logger().info('LED Controller initialized')
        self.set_color('OFF')
    
    def init_gpio(self):
        """Initialize GPIO for LED control on Jetson."""
        try:
            import Jetson.GPIO as GPIO
            self.gpio = GPIO
            GPIO.setmode(GPIO.BCM)
            
            for name, pin in self.gpio_pins.items():
                GPIO.setup(pin, GPIO.OUT)
                GPIO.output(pin, GPIO.LOW)
            
            self.get_logger().info(f'GPIO initialized: {self.gpio_pins}')
        except ImportError:
            self.get_logger().warn(
                'Jetson.GPIO not available - running in simulation mode')
            self.gpio = None
        except Exception as e:
            self.get_logger().error(f'GPIO init failed: {e}')
            self.gpio = None
    
    def led_command_callback(self, msg: String):
        """Handle LED command."""
        command = msg.data.upper().strip()
        
        # Check for blink modifier
        if '_BLINK' in command:
            self.should_blink = True
            command = command.replace('_BLINK', '')
        else:
            self.should_blink = False
        
        self.set_color(command)
    
    def set_color(self, color: str):
        """Set the LED color."""
        self.current_color = color
        self.apply_color(color)
        
        # Publish status
        msg = String()
        msg.data = f'{color}{"_BLINK" if self.should_blink else ""}'
        self.status_pub.publish(msg)
        
        self.get_logger().info(f'LED set to {color}')
    
    def apply_color(self, color: str):
        """Apply color to hardware."""
        # Color to RGB mapping
        color_map = {
            'OFF': (False, False, False),
            'RED': (True, False, False),
            'GREEN': (False, True, False),
            'BLUE': (False, False, True),
            'YELLOW': (True, True, False),
            'CYAN': (False, True, True),
            'MAGENTA': (True, False, True),
            'WHITE': (True, True, True),
        }
        
        rgb = color_map.get(color, (False, False, False))
        
        if self.gpio:
            try:
                self.gpio.output(self.gpio_pins['RED'], rgb[0])
                self.gpio.output(self.gpio_pins['GREEN'], rgb[1])
                self.gpio.output(self.gpio_pins['BLUE'], rgb[2])
            except Exception as e:
                self.get_logger().error(f'GPIO write failed: {e}')
        else:
            # Simulation mode - just log
            self.get_logger().debug(f'[SIM] LED RGB: {rgb}')
    
    def blink_tick(self):
        """Handle LED blinking."""
        if not self.should_blink:
            return
        
        self.blink_state = not self.blink_state
        
        if self.blink_state:
            self.apply_color(self.current_color)
        else:
            self.apply_color('OFF')
    
    def cleanup(self):
        """Clean up GPIO on shutdown."""
        if self.gpio:
            try:
                self.gpio.cleanup()
            except:
                pass
    
    def destroy_node(self):
        """Override to clean up GPIO."""
        self.cleanup()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    
    node = LedController()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
