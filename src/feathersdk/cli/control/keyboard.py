import select
import sys
import termios
import time
import tty

from feathersdk.logging import info, flush_logs
from feathersdk.robot.robot import initialize_feather_system, FeatherRobot
from feathersdk.utils.feathertypes import Optional, Set, Tuple, ensure
from feathersdk.utils.math import clamp_to_range


_SPEED_MULT = 1.0

NAV_ROTATE_SPEED = 0.6  # Body yaw rate, rad/s
NAV_SPEED = 0.25  # Body linear speed, m/s
NECK_SPEED = 1.5  # In radians/second of neck motors
TORSO_MAX_SPEED = 20.0

KEY_HOLD_S = 0.35
"""Seconds after the last key event before the whole chord is released.

Terminals only auto-repeat the most recently pressed key, so every motion key
seen since the last idle gap stays in the chord until stdin goes quiet.
"""

CONTROL_HZ = 20.0
"""How often held-key state is turned into robot commands."""

_MOTION_KEYS = set("wasdqerfijkl")
"""Keys that join the holonomic chord. Speed keys are handled separately."""


def control_loop(robot: FeatherRobot) -> None:
    """Interactive keyboard control with combinable holonomic keys."""
    flush_logs()
    print("""
Keyboard control (Ctrl+C to exit):
    w,a,s,d → forward/left/backward/right (hold together; opposites cancel)
    q,e → rotate left/right (combine with WASD, e.g. a+q = strafe left + CCW)
    r,f → move torso up/down
    i,j,k,l → move neck up/left/down/right
    < and > → increase/decrease speed multiplier
    """, flush=True)

    if robot.navigation_system is not None:
        robot.navigation_system.set_strict_directions(False)

    held_keys: Set[str] = set()
    last_input_at = 0.0
    last_nav_cmd: Optional[Tuple[float, float, float]] = None
    last_torso_vel: Optional[float] = None
    period = 1.0 / CONTROL_HZ
    next_tick = time.monotonic()

    old_settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setraw(sys.stdin.fileno())
        while True:
            flush_logs()
            if select.select([sys.stdin], [], [], 0.0)[0]:
                while True:
                    ch = sys.stdin.read(1)
                    if ch == "\x03":
                        return
                    t = _note_key(held_keys, ch)
                    if t is not None:
                        last_input_at = t
                    if not select.select([sys.stdin], [], [], 0.0)[0]:
                        break

            now = time.monotonic()
            if now - last_input_at > KEY_HOLD_S:
                held_keys.clear()
            if now >= next_tick:
                last_nav_cmd, last_torso_vel = _tick(
                    robot, held_keys, last_nav_cmd, last_torso_vel,
                )
                next_tick = now + period
            time.sleep(0.005)
    finally:
        info("Exiting keyboard control...")
        _stop_motion(robot)
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)


def _note_key(held_keys: Set[str], key: str) -> Optional[float]:
    """Record a key press. Speed keys apply immediately; motion keys join the chord."""
    global _SPEED_MULT
    now = time.monotonic()
    if key == "<":
        _SPEED_MULT = max(0.1, _SPEED_MULT - 0.1)
        info(f"\rSpeed multiplier decreased to {_SPEED_MULT}")
        return now
    if key == ">":
        _SPEED_MULT = min(3.0, _SPEED_MULT + 0.1)
        info(f"\rSpeed multiplier increased to {_SPEED_MULT}")
        return now
    lowered = key.lower()
    if lowered in _MOTION_KEYS:
        held_keys.add(lowered)
        return now
    return None


def _tick(
    robot: FeatherRobot,
    held_keys: Set[str],
    last_nav_cmd: Optional[Tuple[float, float, float]],
    last_torso_vel: Optional[float],
) -> Tuple[Optional[Tuple[float, float, float]], Optional[float]]:
    """Apply currently held keys as one combined holonomic command."""
    vx = ((1.0 if "w" in held_keys else 0.0) - (1.0 if "s" in held_keys else 0.0)) * NAV_SPEED * _SPEED_MULT
    vy = ((1.0 if "a" in held_keys else 0.0) - (1.0 if "d" in held_keys else 0.0)) * NAV_SPEED * _SPEED_MULT
    omega = ((1.0 if "q" in held_keys else 0.0) - (1.0 if "e" in held_keys else 0.0)) * NAV_ROTATE_SPEED * _SPEED_MULT
    nav_cmd = (vx, vy, omega)
    if robot.navigation_system is not None and nav_cmd != last_nav_cmd:
        robot.navigation_system.set_velocity(vx, vy, omega)
        last_nav_cmd = nav_cmd

    if "r" in held_keys and "f" not in held_keys:
        torso_vel = TORSO_MAX_SPEED * _SPEED_MULT
    elif "f" in held_keys and "r" not in held_keys:
        torso_vel = -TORSO_MAX_SPEED * _SPEED_MULT
    else:
        torso_vel = 0.0
    if robot.torso_system is not None and torso_vel != last_torso_vel:
        robot.torso_system.update_velocity(torso_vel, block=False)
        last_torso_vel = torso_vel

    pitch_rate = (
        (-NECK_SPEED * _SPEED_MULT if "i" in held_keys else 0.0)
        + (NECK_SPEED * _SPEED_MULT if "k" in held_keys else 0.0)
    )
    yaw_rate = (
        (-NECK_SPEED * _SPEED_MULT if "j" in held_keys else 0.0)
        + (NECK_SPEED * _SPEED_MULT if "l" in held_keys else 0.0)
    )
    if robot.neck_system is not None and (pitch_rate != 0.0 or yaw_rate != 0.0):
        _nudge_neck(robot, pitch_rate / CONTROL_HZ, yaw_rate / CONTROL_HZ)

    return last_nav_cmd, last_torso_vel


def _nudge_neck(robot: FeatherRobot, pitch_delta: float, yaw_delta: float) -> None:
    neck = ensure(robot.neck_system)
    pm, ym = neck.pitch_motor, neck.yaw_motor
    neck.set_speed(
        pitch_speed=NECK_SPEED * _SPEED_MULT if pitch_delta != 0.0 else 0.0,
        yaw_speed=NECK_SPEED * _SPEED_MULT if yaw_delta != 0.0 else 0.0,
    )
    if pitch_delta != 0.0:
        new_pos = pm.read_param_await(pm.PARAMS.FB_POSITION) + pitch_delta
        new_pos = float(clamp_to_range(new_pos, pm.calibration_state.calibrated_angle_range))
        pm.set_target_position(float(new_pos))
    if yaw_delta != 0.0:
        new_pos = ym.read_param_await(ym.PARAMS.FB_POSITION) + yaw_delta
        new_pos = float(clamp_to_range(new_pos, ym.calibration_state.calibrated_angle_range))
        ym.set_target_position(float(new_pos))


def _stop_motion(robot: FeatherRobot) -> None:
    if robot.navigation_system is not None:
        robot.navigation_system.set_velocity(0.0, 0.0, 0.0)
    if robot.torso_system is not None:
        robot.torso_system.update_velocity(0.0, block=False)
    if robot.neck_system is not None:
        robot.neck_system.set_speed(0.0, 0.0)


def control_keyboard(config_path: Optional[str]) -> None:
    robot: FeatherRobot = initialize_feather_system(config_path)

    try:
        control_loop(robot)
    except:
        robot.abort()
        raise
