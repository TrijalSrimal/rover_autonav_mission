"""
Swerve Drive Kinematics for URC 2026 Mars Rover
================================================

This module implements the forward and inverse kinematics for a 4-wheel
independent steering (swerve) drive system with DIAGONAL PAIRING.

Hardware Constraints:
- Servo range: [-π/2, +π/2]
- Diagonal pairing: FL+RR share one servo (Diagonal A),
                     FR+RL share another (Diagonal B)
- All 4 wheel motors are velocity-independent

Coordinate System (ROS REP-103):
- X: Forward (positive = front of rover)
- Y: Left (positive = left side of rover)  
- Z: Up
- Rotation: Counter-clockwise positive (right-hand rule)

Wheel Layout:
    Front
  [FL]  [FR]     FL = Front Left  (index 0) ─┐ Diagonal A
    ----         FR = Front Right (index 1) ─┐│ Diagonal B
    |  |         RL = Rear Left   (index 2) ─┘│
    ----         RR = Rear Right  (index 3) ──┘
    Rear

Kinematics Equations:
For each wheel i at position (x_i, y_i) from robot center:
  
  v_xi = vx - ω * y_i    (x component of wheel velocity)
  v_yi = vy + ω * x_i    (y component of wheel velocity)
  
  wheel_speed_i = √(v_xi² + v_yi²)
  steering_angle_i = atan2(v_yi, v_xi)

Diagonal Pairing:
  After computing ideal per-wheel angles, diagonal pairs are averaged
  using circular mean before clamping to [-π/2, +π/2].

Author: Siddhant (NUS Mars Rover - AutoNav)
Date: February 2026
"""

import math
from dataclasses import dataclass
from typing import List, Tuple, Optional
import numpy as np


@dataclass
class WheelCommand:
    """Command for a single swerve module (wheel + steering)."""
    velocity: float      # Wheel linear velocity (m/s)
    steering_angle: float  # Steering angle (radians), 0 = pointing forward
    
    def __repr__(self):
        return f"WheelCmd(v={self.velocity:.3f} m/s, θ={math.degrees(self.steering_angle):.1f}°)"


@dataclass 
class WheelState:
    """Current state of a single swerve module."""
    velocity: float        # Current wheel velocity (m/s)
    steering_angle: float  # Current steering angle (radians)
    position_x: float      # Wheel position X relative to robot center (m)
    position_y: float      # Wheel position Y relative to robot center (m)


class SwerveKinematics:
    """
    4-Wheel Swerve Drive Kinematics Calculator with Diagonal Pairing.
    
    Handles conversion between:
    - Robot velocity commands (vx, vy, omega) → Individual wheel commands
    - Individual wheel states → Robot odometry (forward kinematics)

    Diagonal pairs: FL+RR (Diagonal A), FR+RL (Diagonal B) share steering.
    Servo range is clamped to [-servo_half_range, +servo_half_range].
    """
    
    # Wheel indices for clarity
    FRONT_LEFT = 0
    FRONT_RIGHT = 1
    REAR_LEFT = 2
    REAR_RIGHT = 3
    WHEEL_NAMES = ['front_left', 'front_right', 'rear_left', 'rear_right']

    # Diagonal pair definitions: (index_a, index_b)
    DIAGONAL_A = (0, 3)  # Front Left + Rear Right
    DIAGONAL_B = (1, 2)  # Front Right + Rear Left
    
    def __init__(
        self,
        wheelbase: float = 0.5,      # Distance front-to-rear (m)
        track_width: float = 0.4,    # Distance left-to-right (m)
        wheel_radius: float = 0.1,   # Wheel radius (m)
        max_wheel_speed: float = 2.5,  # Max wheel velocity (m/s)
        max_steering_rate: float = 2.0,  # Max steering velocity (rad/s)
        diagonal_pairing: bool = True,   # Enable diagonal servo pairing
        servo_half_range: float = math.pi / 2,  # Max steering deflection (rad)
    ):
        """
        Initialize swerve kinematics with rover geometry.
        
        Args:
            wheelbase: Distance between front and rear axles (m)
            track_width: Distance between left and right wheels (m)
            wheel_radius: Radius of each wheel (m)
            max_wheel_speed: Maximum wheel linear velocity (m/s)
            max_steering_rate: Maximum steering angular velocity (rad/s)
            diagonal_pairing: If True, FL+RR and FR+RL share steering angles
            servo_half_range: Maximum steering deflection from center (rad)
        """
        self.wheelbase = wheelbase
        self.track_width = track_width
        self.wheel_radius = wheel_radius
        self.max_wheel_speed = max_wheel_speed
        self.max_steering_rate = max_steering_rate
        self.diagonal_pairing = diagonal_pairing
        self.servo_half_range = servo_half_range
        
        # Calculate wheel positions relative to robot center
        # Convention: +X = forward, +Y = left
        half_wb = wheelbase / 2.0
        half_tw = track_width / 2.0
        
        self.wheel_positions = [
            (half_wb, half_tw),    # Front Left
            (half_wb, -half_tw),   # Front Right
            (-half_wb, half_tw),   # Rear Left
            (-half_wb, -half_tw),  # Rear Right
        ]
    
    def inverse_kinematics(
        self,
        vx: float,
        vy: float,
        omega: float,
    ) -> List[WheelCommand]:
        """
        Convert robot velocity command to individual wheel commands.
        
        This is the INVERSE kinematics: robot motion → wheel commands.
        Applies diagonal pairing and servo range clamping.
        
        Args:
            vx: Robot forward velocity (m/s), positive = forward
            vy: Robot lateral velocity (m/s), positive = left (strafe)
            omega: Robot angular velocity (rad/s), positive = counter-clockwise
            
        Returns:
            List of WheelCommand for each wheel [FL, FR, RL, RR]
        """
        # Step 1: Compute ideal per-wheel velocities and angles
        ideal_angles = []
        ideal_speeds = []
        
        for i, (wx, wy) in enumerate(self.wheel_positions):
            v_x = vx - omega * wy
            v_y = vy + omega * wx
            
            wheel_speed = math.hypot(v_x, v_y)
            
            if wheel_speed > 1e-6:
                steering_angle = math.atan2(v_y, v_x)
            else:
                steering_angle = 0.0
            
            ideal_angles.append(steering_angle)
            ideal_speeds.append(wheel_speed)
        
        # Step 2: Apply diagonal pairing (average angles within each pair)
        if self.diagonal_pairing:
            paired_angles, paired_speeds = self._apply_diagonal_pairing(
                ideal_angles, ideal_speeds
            )
        else:
            paired_angles = list(ideal_angles)
            paired_speeds = list(ideal_speeds)
        
        # Step 3: Clamp to servo range [-servo_half_range, +servo_half_range]
        wheel_commands = []
        for i in range(4):
            angle, velocity = self._clamp_to_servo_range(
                paired_angles[i], paired_speeds[i]
            )
            wheel_commands.append(WheelCommand(velocity=velocity, steering_angle=angle))
        
        # Step 4: Scale down if any wheel exceeds max speed
        wheel_commands = self._normalize_speeds(wheel_commands)
        
        return wheel_commands
    
    def _apply_diagonal_pairing(
        self,
        angles: List[float],
        speeds: List[float],
    ) -> Tuple[List[float], List[float]]:
        """
        Average steering angles within each diagonal pair.
        
        Diagonal A: FL (index 0) + RR (index 3)
        Diagonal B: FR (index 1) + RL (index 2)
        
        Uses circular mean (atan2 of summed unit vectors) for correct
        angle averaging across the -π/+π boundary.
        
        When the ideal angles for a pair differ significantly, each wheel's
        velocity is projected onto the compromise direction to maintain
        correct motion contribution.
        """
        out_angles = list(angles)
        out_speeds = list(speeds)
        
        for idx_a, idx_b in [self.DIAGONAL_A, self.DIAGONAL_B]:
            angle_a = angles[idx_a]
            angle_b = angles[idx_b]
            speed_a = speeds[idx_a]
            speed_b = speeds[idx_b]
            
            # Handle case where both wheels are near-stationary
            if speed_a < 1e-6 and speed_b < 1e-6:
                out_angles[idx_a] = 0.0
                out_angles[idx_b] = 0.0
                continue
            
            # Circular mean weighted by speed
            sin_sum = speed_a * math.sin(angle_a) + speed_b * math.sin(angle_b)
            cos_sum = speed_a * math.cos(angle_a) + speed_b * math.cos(angle_b)
            
            if abs(sin_sum) < 1e-9 and abs(cos_sum) < 1e-9:
                # Angles are exactly opposite — use the faster wheel's angle
                if speed_a >= speed_b:
                    mean_angle = angle_a
                else:
                    mean_angle = angle_b
            else:
                mean_angle = math.atan2(sin_sum, cos_sum)
            
            # Set both wheels in the pair to the same angle
            out_angles[idx_a] = mean_angle
            out_angles[idx_b] = mean_angle
            
            # Project each wheel's original velocity onto the compromise direction
            # v_projected = |v| * cos(angle_diff)
            # This preserves the component of velocity in the paired direction
            diff_a = self._angle_difference(angle_a, mean_angle)
            diff_b = self._angle_difference(angle_b, mean_angle)
            out_speeds[idx_a] = speed_a * math.cos(diff_a)
            out_speeds[idx_b] = speed_b * math.cos(diff_b)
        
        return out_angles, out_speeds
    
    def _clamp_to_servo_range(
        self,
        angle: float,
        velocity: float,
    ) -> Tuple[float, float]:
        """
        Clamp steering angle to [-servo_half_range, +servo_half_range].
        
        If the angle is outside the range, try flipping by π (reverse velocity).
        If still outside, hard-clamp as a last resort.
        """
        angle = self._normalize_angle(angle)
        
        # Check if already in range
        if -self.servo_half_range <= angle <= self.servo_half_range:
            return angle, velocity
        
        # Try flipping: use angle + π with reversed velocity
        flipped = self._normalize_angle(angle + math.pi)
        if -self.servo_half_range <= flipped <= self.servo_half_range:
            return flipped, -velocity
        
        # Hard clamp (should rarely happen with π/2 range)
        clamped = max(-self.servo_half_range, min(self.servo_half_range, angle))
        return clamped, velocity
    
    def _normalize_speeds(
        self,
        commands: List[WheelCommand]
    ) -> List[WheelCommand]:
        """Scale all wheel speeds proportionally if any exceeds max."""
        max_speed = max(abs(cmd.velocity) for cmd in commands)
        
        if max_speed > self.max_wheel_speed:
            scale = self.max_wheel_speed / max_speed
            return [
                WheelCommand(cmd.velocity * scale, cmd.steering_angle)
                for cmd in commands
            ]
        return commands
    
    def forward_kinematics(
        self,
        wheel_states: List[WheelState]
    ) -> Tuple[float, float, float]:
        """
        Estimate robot velocity from wheel states (for odometry).
        
        This is the FORWARD kinematics: wheel states → robot motion.
        Uses least-squares solution for over-determined system.
        
        Args:
            wheel_states: Current state of each wheel [FL, FR, RL, RR]
            
        Returns:
            Tuple of (vx, vy, omega) - estimated robot velocity
        """
        A = []
        b = []
        
        for state in wheel_states:
            vw_x = state.velocity * math.cos(state.steering_angle)
            vw_y = state.velocity * math.sin(state.steering_angle)
            
            A.append([1, 0, -state.position_y])
            A.append([0, 1, state.position_x])
            b.append(vw_x)
            b.append(vw_y)
        
        A = np.array(A)
        b = np.array(b)
        
        result, _, _, _ = np.linalg.lstsq(A, b, rcond=None)
        
        return float(result[0]), float(result[1]), float(result[2])
    
    @staticmethod
    def _normalize_angle(angle: float) -> float:
        """Normalize angle to [-π, π]."""
        while angle > math.pi:
            angle -= 2 * math.pi
        while angle < -math.pi:
            angle += 2 * math.pi
        return angle
    
    @staticmethod
    def _angle_difference(a: float, b: float) -> float:
        """Calculate smallest signed angle difference (a - b)."""
        diff = a - b
        while diff > math.pi:
            diff -= 2 * math.pi
        while diff < -math.pi:
            diff += 2 * math.pi
        return diff
    
    def get_wheel_name(self, index: int) -> str:
        """Get human-readable wheel name."""
        return self.WHEEL_NAMES[index]

    def get_diagonal_angles(self, commands: List[WheelCommand]) -> Tuple[float, float]:
        """
        Extract the two diagonal servo angles from wheel commands.
        
        Returns:
            (diagonal_a_angle, diagonal_b_angle)
            where diagonal_a = FL+RR, diagonal_b = FR+RL
        """
        diag_a = commands[self.DIAGONAL_A[0]].steering_angle
        diag_b = commands[self.DIAGONAL_B[0]].steering_angle
        return diag_a, diag_b


def demo():
    """Demonstrate swerve kinematics calculations with diagonal pairing."""
    print("=" * 60)
    print("Swerve Drive Kinematics Demo (Diagonal Paired)")
    print("=" * 60)
    
    kinematics = SwerveKinematics(
        wheelbase=0.844,
        track_width=0.589,
        wheel_radius=0.106,
        max_wheel_speed=2.0,
        diagonal_pairing=True,
        servo_half_range=math.pi / 2,
    )
    
    test_cases = [
        ("Forward",        1.0, 0.0, 0.0),
        ("Strafe Left",    0.0, 1.0, 0.0),
        ("Rotate CCW",     0.0, 0.0, 1.0),
        ("Forward+Rotate", 1.0, 0.0, 0.5),
        ("Diagonal",       1.0, 1.0, 0.0),
    ]
    
    for name, vx, vy, omega in test_cases:
        print(f"\n{name}: vx={vx}, vy={vy}, ω={omega}")
        print("-" * 40)
        
        commands = kinematics.inverse_kinematics(vx, vy, omega)
        diag_a, diag_b = kinematics.get_diagonal_angles(commands)
        
        for i, cmd in enumerate(commands):
            wheel_name = kinematics.get_wheel_name(i)
            print(f"  {wheel_name:12s}: {cmd}")
        
        print(f"  {'Diag A (FL+RR)':12s}: θ={math.degrees(diag_a):.1f}°")
        print(f"  {'Diag B (FR+RL)':12s}: θ={math.degrees(diag_b):.1f}°")
        
        # Verify constraints
        for cmd in commands:
            assert abs(cmd.steering_angle) <= math.pi / 2 + 1e-9, \
                f"Servo range exceeded: {math.degrees(cmd.steering_angle):.1f}°"
        assert abs(commands[0].steering_angle - commands[3].steering_angle) < 1e-9, \
            "FL and RR angles differ!"
        assert abs(commands[1].steering_angle - commands[2].steering_angle) < 1e-9, \
            "FR and RL angles differ!"
        print("  ✓ Constraints OK")


if __name__ == "__main__":
    demo()
