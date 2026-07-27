#!/usr/bin/env python3
"""Keyboard teleoperation for the Feather robot's navigation system.

Assumes the feather_robot_node is already running and active.

Keys
----
  W  — Forward
  S  — Backward
  A  — Strafe Left
  D  — Strafe Right
  SPC — Stop
  Q  — Quit

Hold a key to keep moving; release it and the robot stops automatically.
"""

import math
import select
import sys
import termios
import tty

import rclpy
from rclpy.node import Node

from feather_ros2_msgs.srv import NavigationOrientAndMove, NavigationSetSpeed


# ── Tunable parameters ────────────────────────────────────────────────────────

MOTOR_VELOCITY = 2.0  # rad/s applied to drive motors while a key is held
KEY_TIMEOUT    = 0.1  # seconds — no key within this window → robot stops

# angle=0     → wheels face forward  (positive velocity = forward)
# angle=π/2   → wheels strafe left
# angle=-π/2  → wheels strafe right
# Negative velocity reverses the drive direction without re-orienting the wheels.
KEY_BINDINGS: dict[str, tuple[float, float, str]] = {
    'w': ( 0.0,           MOTOR_VELOCITY, 'Forward'),
    's': ( 0.0,          -MOTOR_VELOCITY, 'Backward'),
    'a': ( math.pi / 2,   MOTOR_VELOCITY, 'Strafe Left'),
    'd': (-math.pi / 2,   MOTOR_VELOCITY, 'Strafe Right'),
}

# ─────────────────────────────────────────────────────────────────────────────


def _get_key(timeout: float) -> str:
    """Read one character from stdin with a timeout. Returns '' on timeout."""
    rlist, _, _ = select.select([sys.stdin], [], [], timeout)
    if rlist:
        return sys.stdin.read(1)
    return ''


class TeleopKeyboardNode(Node):
    """Minimal ROS2 node that drives the robot via the navigation services."""

    def __init__(self) -> None:
        super().__init__('feather_teleop_keyboard', namespace='feather')

        self._move_cli = self.create_client(
            NavigationOrientAndMove, 'navigation/orient_and_move'
        )
        self._speed_cli = self.create_client(
            NavigationSetSpeed, 'navigation/set_speed'
        )

        self.get_logger().info('Waiting for navigation services…')
        if not self._move_cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('navigation/orient_and_move service not available')
        if not self._speed_cli.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('navigation/set_speed service not available')
        self.get_logger().info('Navigation services ready.')

    # ------------------------------------------------------------------ API

    def move(self, angle: float, velocity: float) -> bool:
        """Orient wheels to *angle* (rad) and drive at *velocity* (rad/s)."""
        req = NavigationOrientAndMove.Request()
        req.angle          = angle
        req.motor_velocity = velocity
        return self._call_sync(self._move_cli, req)

    def stop(self) -> bool:
        """Stop the drive motors while keeping the current wheel orientation."""
        req = NavigationSetSpeed.Request()
        req.motor_velocity = 0.0
        return self._call_sync(self._speed_cli, req)

    # ------------------------------------------------------------------ helpers

    def _call_sync(self, client, request, timeout: float = 0.5) -> bool:
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        result = future.result()
        if result is None:
            self.get_logger().warn('Service call timed out.')
            return False
        if not result.success:
            self.get_logger().warn(f'Service returned failure: {result.message}')
        return result.success


# ─────────────────────────────────────────────────────────────────────────────

_BANNER = """
╔══════════════════════════════════════════╗
║   Feather Robot — Keyboard Teleop        ║
╠══════════════════════════════════════════╣
║  W   │  Forward                          ║
║  S   │  Backward                         ║
║  A   │  Strafe Left                      ║
║  D   │  Strafe Right                     ║
║  SPC │  Stop                             ║
║  Q   │  Quit                             ║
╚══════════════════════════════════════════╝
Hold a key to move. Release to stop.
"""


def main() -> None:
    rclpy.init()
    node = TeleopKeyboardNode()
    print(_BANNER)

    orig_settings = termios.tcgetattr(sys.stdin)
    last_status   = ''

    def _print_status(msg: str) -> None:
        nonlocal last_status
        padded = f'\r  {msg:<30}'
        if padded != last_status:
            sys.stdout.write(padded)
            sys.stdout.flush()
            last_status = padded

    try:
        tty.setraw(sys.stdin.fileno())

        while True:
            key = _get_key(KEY_TIMEOUT)

            if key.lower() == 'q':
                node.stop()
                break

            if key == ' ' or key == '':
                node.stop()
                _print_status('Stopped')
                continue

            k = key.lower()
            if k in KEY_BINDINGS:
                angle, velocity, label = KEY_BINDINGS[k]
                node.move(angle, velocity)
                _print_status(f'Moving: {label}')
            else:
                # Timeout or unrecognised key → stop the robot
                node.stop()
                _print_status('Stopped')

    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, orig_settings)
        sys.stdout.write('\r\n')
        print('Teleop stopped. Robot halted.')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
