"""Planar inverse kinematics for the three-wheel swerve.

Body twist ``(vx, vy, omega)`` and module positions ``(x_i, y_i)`` use the robot / IMU
odometry frame: +X forward, +Y left, yaw positive counter-clockwise about +Z (up).

Steering-motor commands use a different yaw sign: 0 is wheel-forward, **+90 deg is
right** (-Y), and **-90 deg is left** (+Y). That is clockwise-positive about +Z, so
the motor target is ``-atan2(wheel_vy, wheel_vx)``.

Drive-motor commands are rad/s: ``motor_velocity = linear_speed / wheel_radius``.
Positive drive velocity rolls the wheel along the commanded steering heading.
"""
import math
from feathersdk.utils.feathertypes import List, Sequence, Tuple, Optional
from feathersdk.utils.math import value_in_range

ZERO_VEL_EPS = 1e-9
"""Treat body / wheel speeds below this as stopped."""
STEER_LIMIT = math.pi / 2
"""Kinematic steering operating range: [-90, +90] deg. 0 = wheel pointing forward."""
STEER_HYSTERESIS = math.radians(20.0)
"""Keep the last equivalent (angle, ±speed) unless the other is this much closer, radians."""
# Odometry +Y is left (CCW-positive). Steering motors are CW-positive (+90 = right).
_BODY_TO_STEER = -1.0


def wrap_angle(angle: float) -> float:
    """Wrap ``angle`` to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def wheel_body_velocity(vx: float, vy: float, omega: float, x_i: float, y_i: float) -> Tuple[float, float]:
    """Ground-contact velocity of a module at ``(x_i, y_i)`` for a rigid-body planar twist.

    ``(x_i, y_i)`` and ``(vx, vy)`` are in the robot frame (+X forward, +Y left). ``omega`` is
    positive counter-clockwise:

        wheel_vx = vx - omega * y_i
        wheel_vy = vy + omega * x_i
    """
    return vx - omega * y_i, vy + omega * x_i


def _steer_in_limits(angle: float, angle_range: Tuple[float, float]) -> bool:
    """True if ``angle`` is within ±90 deg and the motor's physical ``angle_range``."""
    if abs(angle) > STEER_LIMIT + 1e-9:
        return False
    return value_in_range(angle, angle_range)


def steer_target_from_velocity(
    wheel_vx: float,
    wheel_vy: float,
    current_angle: float,
    angle_range: Tuple[float, float],
    previous_angle: Optional[float] = None,
    hysteresis: float = STEER_HYSTERESIS,
) -> Tuple[float, float]:
    """Map a wheel velocity vector to a steer angle in [-pi/2, pi/2] and a signed linear speed.

    ``(wheel_vx, wheel_vy)`` is in the robot frame (+X forward, +Y left). The returned steer
    angle is in the motor frame (0 = forward, +90 deg = right).

    A heading outside ±90 deg is not clamped. The two equivalent commands are
    ``(angle, speed)`` and ``(angle ± pi, -speed)`` (reverse the drive motor). The in-range
    representation that requires the least motion from ``current_angle`` is chosen, with
    hysteresis: if ``previous_angle`` is set, the last command's equivalent is kept unless
    the other option is closer by more than ``hysteresis``. That stops ±90 chatter when the
    two options are almost equally far.

    Returns ``(steer_angle_rad, linear_speed_m_s)``. Convert to drive-motor rad/s with
    ``/ wheel_radius``.
    """
    speed = math.hypot(wheel_vx, wheel_vy)
    if speed < ZERO_VEL_EPS:
        if _steer_in_limits(current_angle, angle_range):
            return current_angle, 0.0
        # Telemetry may sit slightly outside ±90; hold the nearest in-range equivalent.
        flipped = wrap_angle(current_angle + math.pi)
        if _steer_in_limits(flipped, angle_range):
            return flipped, 0.0
        raise ValueError(
            f"Current steering angle {current_angle} rad is outside ±pi/2 and motor range {angle_range}"
        )

    # Motor frame is clockwise-positive; body-frame heading is counter-clockwise-positive.
    desired = wrap_angle(_BODY_TO_STEER * math.atan2(wheel_vy, wheel_vx))
    # (heading, +speed) or (heading + 180 deg, -speed). wrap keeps both in (-pi, pi].
    candidates = [(desired, speed), (wrap_angle(desired + math.pi), -speed)]
    in_limits = [(angle, signed_speed) for angle, signed_speed in candidates if _steer_in_limits(angle, angle_range)]
    if not in_limits:
        raise ValueError(
            f"No equivalent steering command in ±pi/2 and motor range {angle_range} for "
            f"velocity ({wheel_vx}, {wheel_vy}); candidates={[c[0] for c in candidates]}"
        )

    def _abs_err(angle: float, ref: float) -> float:
        return abs(wrap_angle(angle - ref))

    best = min(in_limits, key=lambda c: _abs_err(c[0], current_angle))
    if previous_angle is None:
        return best
    # Same fold as the last command, with this cycle's signed speed.
    prev = min(in_limits, key=lambda c: _abs_err(c[0], previous_angle))
    if _abs_err(prev[0], current_angle) <= _abs_err(best[0], current_angle) + hysteresis:
        return prev
    return best


def normalize_motor_velocities(
    motor_velocities: Sequence[float], max_velocities: Sequence[float]
) -> List[float]:
    """Scale all drive-motor velocities uniformly so none exceeds its ``max_velocity``.

    Independent per-wheel clamping would change the commanded body motion; a single scale factor
    preserves direction of ``(vx, vy, omega)``.
    """
    scale = 1.0
    for velocity, max_velocity in zip(motor_velocities, max_velocities):
        if abs(velocity) > max_velocity:
            scale = min(scale, max_velocity / abs(velocity))
    return [velocity * scale for velocity in motor_velocities]
