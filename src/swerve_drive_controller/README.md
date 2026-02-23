# Swerve Drive Controller

4-wheel swerve drive kinematics controller for URC 2026 Mars Rover.

## Hardware Configuration

- **4 independent wheel motors** — each wheel has its own velocity
- **2 diagonal servo pairs** — shared PWM pins:
  - **Diagonal A**: Front-Left + Rear-Right (same servo)
  - **Diagonal B**: Front-Right + Rear-Left (same servo)
- **Servo range**: ±90° (±π/2 radians)
- **Servo zero**: Hardware 135° = software 0° (straight ahead)
  - Hardware range: 45° to 225°

## Kinematics

The controller converts `cmd_vel` (Twist) into per-wheel velocities and per-diagonal steering angles using inverse kinematics:

```
cmd_vel (vx, vy, ω)
      │
      ▼
  Inverse Kinematics (per wheel)
      │
      ├── Diagonal Pairing (circular mean of FL+RR, FR+RL)
      ├── Servo Clamping (±π/2, flip-and-reverse if needed)
      └── Speed Normalization (cap at max_wheel_speed)
      │
      ▼
  4 wheel velocities + 2 servo angles
```

## Published Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/wheel_velocities` | Float64MultiArray | [FL, FR, RL, RR] speeds (m/s) |
| `/swerve/diagonal_a/steering` | Float64 | FL+RR servo angle (hardware degrees, 45°–225°) |
| `/swerve/diagonal_b/steering` | Float64 | FR+RL servo angle (hardware degrees, 45°–225°) |
| `/swerve/front_left/velocity` | Float64 | Individual FL velocity |
| `/swerve/front_right/velocity` | Float64 | Individual FR velocity |
| `/swerve/rear_left/velocity` | Float64 | Individual RL velocity |
| `/swerve/rear_right/velocity` | Float64 | Individual RR velocity |

## Subscribed Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/cmd_vel` | Twist | Robot velocity command (vx, vy, omega) |

## Odometry Node

The odometry node computes robot velocity from wheel encoder feedback using forward kinematics (least-squares) and publishes `/odom` + TF.

### Subscribed
- `/wheel_velocities_feedback` (Float64MultiArray)
- `/steering_angles_feedback` (Float64MultiArray)

### Published
- `/odom` (Odometry)
- `/tf` (odom → base_link transform)

## Parameters (swerve_params.yaml)

```yaml
swerve_drive_controller:
  ros__parameters:
    wheelbase: 0.844              # Front-to-rear (m)
    track_width: 0.589            # Left-to-right (m)
    wheel_radius: 0.106           # Wheel radius (m)
    max_wheel_speed: 2.0          # Max speed (m/s)
    diagonal_pairing: true        # FL+RR and FR+RL share servos
    servo_half_range: 1.5708      # ±π/2 radians
    servo_center_offset_deg: 135.0  # Hardware center = 135°
    publish_rate: 50.0            # Hz
    cmd_vel_timeout: 0.5          # Stop after 0.5s of no commands
```

## Hardware Servo Mapping

| Software (rad) | Software (deg) | Hardware (deg) |
|:--|:--|:--|
| -π/2 | -90° | 45° |
| 0 | 0° | 135° |
| +π/2 | +90° | 225° |

## Usage

```bash
colcon build --packages-select swerve_drive_controller
ros2 launch swerve_drive_controller swerve_drive.launch.py
```

## Author

Siddhant - NUS Mars Rover AutoNav (URC 2026)
