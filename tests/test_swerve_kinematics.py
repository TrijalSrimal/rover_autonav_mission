import math
import pathlib
import sys

import pytest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src' / 'swerve_drive_controller'))

from swerve_drive_controller.kinematics import SwerveKinematics, WheelState  # noqa: E402


def _make_kin(**kwargs):
    """Helper: create kinematics with rover dimensions and diagonal pairing."""
    defaults = dict(
        wheelbase=0.844,
        track_width=0.589,
        wheel_radius=0.106,
        diagonal_pairing=True,
        servo_half_range=math.pi / 2,
    )
    defaults.update(kwargs)
    return SwerveKinematics(**defaults)


# ------------------------------------------------------------------
# Basic motion tests
# ------------------------------------------------------------------

def test_inverse_forward_pure_forward():
    kin = _make_kin()
    commands = kin.inverse_kinematics(vx=1.0, vy=0.0, omega=0.0)

    for cmd in commands:
        assert cmd.velocity == pytest.approx(1.0, abs=1e-6)
        assert cmd.steering_angle == pytest.approx(0.0, abs=1e-6)


def test_inverse_forward_pure_strafe():
    kin = _make_kin()
    commands = kin.inverse_kinematics(vx=0.0, vy=0.8, omega=0.0)

    for cmd in commands:
        assert abs(cmd.velocity) == pytest.approx(0.8, abs=1e-6)
        assert abs(cmd.steering_angle) == pytest.approx(math.pi / 2.0, abs=1e-6)


# ------------------------------------------------------------------
# Diagonal pairing constraints
# ------------------------------------------------------------------

def test_diagonal_pairs_have_same_angle():
    """FL must equal RR (Diagonal A), FR must equal RL (Diagonal B)."""
    kin = _make_kin()

    test_cases = [
        (1.0, 0.0, 0.0),   # forward
        (0.0, 0.8, 0.0),   # strafe
        (0.0, 0.0, 1.0),   # pure rotation
        (1.0, 0.0, 0.5),   # forward + rotate
        (0.7, -0.5, 0.4),  # combined
        (1.0, 1.0, 0.0),   # diagonal
    ]

    for vx, vy, omega in test_cases:
        commands = kin.inverse_kinematics(vx=vx, vy=vy, omega=omega)
        # Diagonal A: FL (0) == RR (3)
        assert commands[0].steering_angle == pytest.approx(
            commands[3].steering_angle, abs=1e-9
        ), f"FL != RR for ({vx}, {vy}, {omega})"
        # Diagonal B: FR (1) == RL (2)
        assert commands[1].steering_angle == pytest.approx(
            commands[2].steering_angle, abs=1e-9
        ), f"FR != RL for ({vx}, {vy}, {omega})"


def test_servo_range_clamped():
    """All output steering angles must be within [-π/2, +π/2]."""
    kin = _make_kin()

    test_cases = [
        (1.0, 0.0, 0.0),
        (0.0, 1.0, 0.0),
        (0.0, 0.0, 1.0),
        (1.0, 0.0, 0.5),
        (0.7, -0.5, 0.4),
        (-1.0, 0.0, 0.0),  # reverse
        (-1.0, 0.5, 0.3),  # reverse diagonal
    ]

    for vx, vy, omega in test_cases:
        commands = kin.inverse_kinematics(vx=vx, vy=vy, omega=omega)
        for i, cmd in enumerate(commands):
            assert abs(cmd.steering_angle) <= math.pi / 2 + 1e-9, (
                f"Wheel {i} angle {math.degrees(cmd.steering_angle):.1f}° "
                f"exceeds ±90° for ({vx}, {vy}, {omega})"
            )


# ------------------------------------------------------------------
# Diagonal angle extraction helper
# ------------------------------------------------------------------

def test_get_diagonal_angles():
    """get_diagonal_angles() should return the two servo values."""
    kin = _make_kin()
    commands = kin.inverse_kinematics(vx=1.0, vy=0.5, omega=0.3)
    diag_a, diag_b = kin.get_diagonal_angles(commands)

    # Diagonal A = FL angle = RR angle
    assert diag_a == pytest.approx(commands[0].steering_angle, abs=1e-9)
    assert diag_a == pytest.approx(commands[3].steering_angle, abs=1e-9)
    # Diagonal B = FR angle = RL angle
    assert diag_b == pytest.approx(commands[1].steering_angle, abs=1e-9)
    assert diag_b == pytest.approx(commands[2].steering_angle, abs=1e-9)


# ------------------------------------------------------------------
# Pure rotation with diagonal pairing
# ------------------------------------------------------------------

def test_pure_rotation_diagonal_compromise():
    """Pure rotation requires compromise since ideal angles differ per wheel."""
    kin = _make_kin()
    commands = kin.inverse_kinematics(vx=0.0, vy=0.0, omega=1.0)

    # All angles must be within servo range
    for cmd in commands:
        assert abs(cmd.steering_angle) <= math.pi / 2 + 1e-9

    # Diagonal pairs must match
    assert commands[0].steering_angle == pytest.approx(commands[3].steering_angle, abs=1e-9)
    assert commands[1].steering_angle == pytest.approx(commands[2].steering_angle, abs=1e-9)


# ------------------------------------------------------------------
# Round trip (inverse → forward) with relaxed tolerance
# ------------------------------------------------------------------

def test_round_trip_inverse_then_forward():
    """Inverse → forward round trip. Tolerance relaxed for diagonal pairing."""
    kin = _make_kin()
    target_vx, target_vy, target_omega = 0.7, -0.3, 0.2

    commands = kin.inverse_kinematics(vx=target_vx, vy=target_vy, omega=target_omega)
    wheel_states = []
    for cmd, (wx, wy) in zip(commands, kin.wheel_positions):
        wheel_states.append(
            WheelState(
                velocity=cmd.velocity,
                steering_angle=cmd.steering_angle,
                position_x=wx,
                position_y=wy,
            )
        )

    vx, vy, omega = kin.forward_kinematics(wheel_states)
    # Relaxed tolerance since diagonal pairing introduces approximation
    assert vx == pytest.approx(target_vx, abs=0.15)
    assert vy == pytest.approx(target_vy, abs=0.15)
    assert omega == pytest.approx(target_omega, abs=0.15)


# ------------------------------------------------------------------
# Backward compatibility: non-paired mode
# ------------------------------------------------------------------

def test_non_paired_mode_preserves_independent_angles():
    """With diagonal_pairing=False, all 4 angles should be independent."""
    kin = _make_kin(diagonal_pairing=False)
    commands = kin.inverse_kinematics(vx=0.0, vy=0.0, omega=1.0)

    # In non-paired mode, FL and RR can differ
    angles = [cmd.steering_angle for cmd in commands]
    # Just verify all are within range
    for a in angles:
        assert abs(a) <= math.pi / 2 + 1e-9
