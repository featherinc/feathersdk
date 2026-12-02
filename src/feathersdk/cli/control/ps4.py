"""PS4 controller teleop for navigation, torso, and neck.

Requires pygame:  pip install pygame

Controls:
  Left stick   — holonomic translate: forward/back = vx, left/right = vy (m/s).
  Right stick  — yaw: left = CCW, right = CW. Up/down is ignored.
  L2 / R2      — torso down / up (analog; clamped to TORSO_MIN/MAX).
  D-pad        — neck pitch (up/down) and yaw (left/right).
  Circle (O)   — abort robot and exit
  Ctrl+C       — quit (also stops base + torso).

Pair over Bluetooth, then start teleop:

    feathercli control ps4 --pair

Hold Share + PS until the light bar blinks. That waits for the pad (one controller in
pairing mode nearby), pairs, trusts, and connects it, then starts teleop.

NOTE: this is some real AI-slop here, but I don't care too much about making it nice rn.
"""
import math
import os
import pty
import re
import select
import subprocess
import time
from dataclasses import dataclass

try:
    import pygame
except ImportError:
    raise ImportError("pygame is required for PS4 controller teleop. Install with `pip install pygame`.")

from feathersdk.logging import info, flush_logs, debug
from feathersdk.robot.robot import initialize_feather_system, FeatherRobot
from feathersdk.robot.actuator_systems import (
    LinearEZMotionTorsoSystem,
    ThreeWheelHolonomicRobstrideNavigationSystem,
    TwoDOFRobstrideNeckSystem,
)
from feathersdk.utils.feathertypes import Optional, Tuple, cast, List, Dict
from feathersdk.utils.math import clamp_to_range


NAV_ROTATE_SPEED = 0.4  # Body yaw rad/s at full right-stick X
NAV_SPEED_MIN = 0.08  # Body m/s at just past the left-stick deadzone
NAV_SPEED_MAX = 0.2  # Body m/s at full left-stick deflection
TORSO_MIN_HEIGHT, TORSO_MAX_HEIGHT = 300.0, 600.0  # mm
TORSO_MOVE_SPEED = 120.0  # mm/s of target height at full trigger
TORSO_GO_TO_VEL = 80.0  # mm/s commanded to the lift motor
NECK_SPEED = 1.5  # rad/s of neck motors while d-pad is held

STICK_DEADZONE = 0.35  # magnitude / |axis| below this → no movement
TRIGGER_DEADZONE = 0.08

CONTROL_HZ = 30.0

# DualShock 4 (pygame / Linux hid-sony)
BUTTON_CIRCLE = 2  # O — abort + exit
# Fallback if the driver exposes the d-pad as buttons instead of a hat
BUTTON_DPAD_UP = 11
BUTTON_DPAD_DOWN = 12
BUTTON_DPAD_LEFT = 13
BUTTON_DPAD_RIGHT = 14


class PadState:
    """Normalized pad inputs in [-1, 1] sticks / [0, 1] triggers."""

    def __init__(self) -> None:
        self.lx = self.ly = self.rx = self.ry = 0.0
        self.l2 = self.r2 = 0.0
        self.hat_x = self.hat_y = 0  # -1 / 0 / 1


@dataclass
class AxisMap:
    lx: int
    ly: int
    rx: int
    ry: int
    l2: int
    r2: int
    rest: List[float]  # resting value per axis index


def _stick_norm(value: float) -> float:
    v = max(-1.0, min(1.0, float(value)))
    return 0.0 if abs(v) < 0.05 else v


def _trigger_from_axis(value: float, rest: float) -> float:
    """Map a raw axis to 0..1 using the observed resting value.

    DualShock triggers usually rest near -1 and press toward +1.
    Some drivers expose them as 0..1 resting at 0. Stick axes rest near 0 —
    those must NOT be treated with a (-1→1) remap (that yields a false 0.5).
    """
    v = float(value)
    if rest < -0.5:
        # Classic -1 (released) .. +1 (pressed)
        t = (v + 1.0) / 2.0
    else:
        # 0..1 style (or already unpressed near 0)
        t = v
    t = max(0.0, min(1.0, t))
    return 0.0 if t < TRIGGER_DEADZONE else t


def _detect_axis_map(js: pygame.joystick.JoystickType) -> AxisMap:
    """Sample the pad at rest and assign axes. Leave sticks centered, triggers released."""
    n = js.get_numaxes()
    if n < 4:
        raise RuntimeError(f"Controller only reports {n} axes; need at least 4")

    print(
        "\nCalibrating axes — keep sticks centered and triggers released for 0.5s...\n",
        flush=True,
    )
    time.sleep(0.15)
    samples = []
    for _ in range(15):
        pygame.event.pump()
        samples.append([js.get_axis(i) for i in range(n)])
        time.sleep(0.03)
    rest = [sum(s[i] for s in samples) / len(samples) for i in range(n)]

    trigger_axes = sorted(i for i, r in enumerate(rest) if r < -0.5)
    stick_axes = [i for i, r in enumerate(rest) if abs(r) <= 0.5]

    info(f"Axis rest values: {['%.2f' % r for r in rest]}")
    info(f"Candidate sticks={stick_axes}, triggers={trigger_axes}")

    # Two common Linux DualShock layouts:
    #   Sony/SDL:  0:LX 1:LY 2:RX 3:RY 4:L2 5:R2   (triggers rest ~-1 at indices 4,5)
    #   Xbox-like: 0:LX 1:LY 2:L2 3:RX 4:RY 5:R2   (triggers rest ~-1 at indices 2,5)
    if n >= 6 and trigger_axes[:2] == [4, 5]:
        am = AxisMap(lx=0, ly=1, rx=2, ry=3, l2=4, r2=5, rest=rest)
        info("Detected Sony/SDL axis layout (RX/RY/L2/R2)")
    elif n >= 6 and set(trigger_axes[:2]) == {2, 5}:
        am = AxisMap(lx=0, ly=1, l2=2, rx=3, ry=4, r2=5, rest=rest)
        info("Detected Xbox-like axis layout (L2/RX/RY/R2)")
    elif n >= 6 and len(trigger_axes) >= 2 and 0 in stick_axes and 1 in stick_axes:
        # Generic: left stick 0/1, remaining resting~0 axes = right stick, rest~-1 = triggers
        sticks = sorted(i for i in stick_axes if i not in (0, 1))
        triggers = trigger_axes[:2]
        am = AxisMap(
            lx=0,
            ly=1,
            rx=sticks[0] if len(sticks) > 0 else 2,
            ry=sticks[1] if len(sticks) > 1 else 3,
            l2=triggers[0],
            r2=triggers[1],
            rest=rest,
        )
        info("Detected generic stick/trigger split from rest values")
    else:
        # Triggers often rest at 0 (0..1 range) and look like sticks — DualShock on this
        # robot typically uses Sony/SDL ordering, not Xbox-like.
        info("No clear resting-at--1 triggers; defaulting to Sony/SDL LX/LY/RX/RY/L2/R2")
        am = AxisMap(
            lx=0,
            ly=1,
            rx=min(2, n - 1),
            ry=min(3, n - 1),
            l2=min(4, n - 1),
            r2=min(5, n - 1),
            rest=rest,
        )

    info(
        f"Using axis map: lx={am.lx} ly={am.ly} rx={am.rx} ry={am.ry} "
        f"l2={am.l2} r2={am.r2}"
    )
    return am


def _read_hat(js: pygame.joystick.JoystickType) -> Tuple[int, int]:
    """D-pad as (x, y) in {-1, 0, 1}. pygame hat: x right+, y up+."""
    if js.get_numhats() > 0:
        x, y = js.get_hat(0)
        return int(x), int(y)
    n = js.get_numbuttons()
    up = n > BUTTON_DPAD_UP and js.get_button(BUTTON_DPAD_UP)
    down = n > BUTTON_DPAD_DOWN and js.get_button(BUTTON_DPAD_DOWN)
    left = n > BUTTON_DPAD_LEFT and js.get_button(BUTTON_DPAD_LEFT)
    right = n > BUTTON_DPAD_RIGHT and js.get_button(BUTTON_DPAD_RIGHT)
    return int(right) - int(left), int(up) - int(down)


def _read_pad(js: pygame.joystick.JoystickType, am: AxisMap) -> PadState:
    n = js.get_numaxes()

    def axis(i: int) -> float:
        return js.get_axis(i) if i < n else 0.0

    def rest_of(i: int) -> float:
        return am.rest[i] if i < len(am.rest) else -1.0

    s = PadState()
    s.lx = _stick_norm(axis(am.lx))
    s.ly = _stick_norm(axis(am.ly))
    s.rx = _stick_norm(axis(am.rx))
    s.ry = _stick_norm(axis(am.ry))
    s.l2 = _trigger_from_axis(axis(am.l2), rest_of(am.l2))
    s.r2 = _trigger_from_axis(axis(am.r2), rest_of(am.r2))
    s.hat_x, s.hat_y = _read_hat(js)
    return s


def _scale_past_deadzone(value: float, deadzone: float, max_out: float) -> float:
    """Map ``value`` in [-1, 1] through ``deadzone`` onto [-max_out, max_out]."""
    if abs(value) < deadzone:
        return 0.0
    sign = 1.0 if value > 0.0 else -1.0
    t = (abs(value) - deadzone) / (1.0 - deadzone)
    t = max(0.0, min(1.0, t))
    return sign * t * max_out


def _left_stick_to_xy(lx: float, ly: float) -> Tuple[float, float]:
    """Left stick → (vx, vy) m/s. pygame up is negative Y; +Y on the robot is left."""
    fx, fy = lx, -ly  # fx = stick right, fy = stick forward
    mag = math.hypot(fx, fy)
    if mag < STICK_DEADZONE:
        return 0.0, 0.0
    t = (mag - STICK_DEADZONE) / (1.0 - STICK_DEADZONE)
    t = max(0.0, min(1.0, t))
    speed = NAV_SPEED_MIN + t * (NAV_SPEED_MAX - NAV_SPEED_MIN)
    vx = (fy / mag) * speed
    vy = -(fx / mag) * speed
    return vx, vy


def _right_stick_to_omega(rx: float) -> float:
    """Right stick X → yaw rad/s. Stick left is CCW (+omega); up/down is ignored."""
    return _scale_past_deadzone(-rx, STICK_DEADZONE, NAV_ROTATE_SPEED)


def _nudge_neck(neck: TwoDOFRobstrideNeckSystem, pitch_delta: float, yaw_delta: float) -> None:
    """Step neck targets. Up is negative pitch; left is negative yaw (same as keyboard.py)."""
    if pitch_delta == 0.0 and yaw_delta == 0.0:
        return
    pm, ym = neck.pitch_motor, neck.yaw_motor
    if pitch_delta != 0.0:
        neck.set_speed(pitch_speed=NECK_SPEED, block=False)
        new_pos = pm.read_param_await(pm.PARAMS.FB_POSITION) + pitch_delta
        new_pos = float(clamp_to_range(new_pos, pm.calibration_state.calibrated_angle_range))
        pm.set_target_position(float(new_pos), block=False)
    if yaw_delta != 0.0:
        neck.set_speed(yaw_speed=NECK_SPEED, block=False)
        new_pos = ym.read_param_await(ym.PARAMS.FB_POSITION) + yaw_delta
        new_pos = float(clamp_to_range(new_pos, ym.calibration_state.calibrated_angle_range))
        ym.set_target_position(float(new_pos), block=False)


def _open_joystick() -> pygame.joystick.JoystickType:
    pygame.init()
    pygame.joystick.init()
    if pygame.joystick.get_count() == 0:
        raise RuntimeError(
            "No controller found. Pair/connect the PS4 pad, then re-run."
        )
    js = pygame.joystick.Joystick(0)
    js.init()
    info(f"Using controller: {js.get_name()} ({js.get_numaxes()} axes, {js.get_numbuttons()} buttons)")
    return js


def control_loop(robot: FeatherRobot) -> None:
    """Interactive PS4 controller teleop."""
    nav = cast(ThreeWheelHolonomicRobstrideNavigationSystem, robot.navigation_system)
    torso = cast(LinearEZMotionTorsoSystem, robot.torso_system)
    neck = cast(TwoDOFRobstrideNeckSystem, robot.neck_system)
    nav.set_strict_directions(False)

    js = _open_joystick()
    axis_map = _detect_axis_map(js)

    try:
        target_height = float(torso.get_height())
    except Exception:
        target_height = (TORSO_MIN_HEIGHT + TORSO_MAX_HEIGHT) / 2.0
    target_height = max(TORSO_MIN_HEIGHT, min(TORSO_MAX_HEIGHT, target_height))

    flush_logs()
    print(
        f"""
PS4 controller teleop (Ctrl+C or O/Circle to exit):
  Left stick  → translate vx/vy (forward/back, left/right)
  Right stick → yaw (left/right only)
  L2 / R2     → torso down / up ({TORSO_MIN_HEIGHT:.0f}-{TORSO_MAX_HEIGHT:.0f} mm)
  D-pad       → neck pitch (up/down) and yaw (left/right)
  O / Circle  → abort robot and shutdown
  Current torso target: {target_height:.1f} mm
""",
        flush=True,
    )

    dt = 1.0 / CONTROL_HZ
    clock = pygame.time.Clock()
    last_logged_target = target_height
    torso_trigger_active = False
    should_abort = False

    try:
        while True:
            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    return
                if event.type == pygame.JOYBUTTONDOWN and event.button == BUTTON_CIRCLE:
                    info("O pressed — aborting robot and exiting")
                    should_abort = True
                    return

            pad = _read_pad(js, axis_map)

            vx, vy = _left_stick_to_xy(pad.lx, pad.ly)
            omega = _right_stick_to_omega(pad.rx)
            nav.set_velocity(vx, vy, omega)

            # R2 = torso up, L2 = torso down
            torso_cmd = pad.r2 - pad.l2
            if torso_cmd != 0.0:
                torso_trigger_active = True
                target_height = max(
                    TORSO_MIN_HEIGHT,
                    min(TORSO_MAX_HEIGHT, target_height + torso_cmd * TORSO_MOVE_SPEED * dt),
                )
                torso.go_to(target_height, velocity=TORSO_GO_TO_VEL, block=False)
                if abs(target_height - last_logged_target) >= 5.0:
                    debug(f"Torso target → {target_height:.1f} mm")
                    last_logged_target = target_height
            elif torso_trigger_active:
                # Triggers released: stop coasting toward an ahead-of-physical target
                torso_trigger_active = False
                try:
                    torso.update_velocity(0.0, block=False)
                    target_height = max(
                        TORSO_MIN_HEIGHT,
                        min(TORSO_MAX_HEIGHT, float(torso.get_height())),
                    )
                    last_logged_target = target_height
                except Exception:
                    pass

            # D-pad: up/down = pitch, left/right = yaw
            _nudge_neck(neck, pitch_delta=-pad.hat_y * NECK_SPEED * dt, yaw_delta=pad.hat_x * NECK_SPEED * dt)

            flush_logs()
            clock.tick(CONTROL_HZ)
    finally:
        info("Stopping teleop (zeroing base / torso / neck)...")
        try:
            nav.set_velocity(0.0, 0.0, 0.0)
        except Exception:
            pass
        try:
            torso.update_velocity(0.0, block=False)
        except Exception:
            pass
        try:
            neck.set_speed(0.0, 0.0, block=False)
        except Exception:
            pass
        pygame.quit()
        if should_abort:
            robot.abort()


# DualShock 4 (and DualSense) advertise this name while Share+PS pairing mode is active.
_CONTROLLER_NAME = "Wireless Controller"
_MAC = r"([0-9A-Fa-f]{2}(?::[0-9A-Fa-f]{2}){5})"
_NEW_DEVICE_RE = re.compile(rf"\[NEW\] Device {_MAC}(?:\s+(.*))?$")
_NAME_RE = re.compile(rf"\[CHG\] Device {_MAC} Name:\s*(.*)$")
_RSSI_RE = re.compile(rf"\[CHG\] Device {_MAC} RSSI:")
_CACHED_DEVICE_RE = re.compile(rf"^Device {_MAC}\s+(.+)$")

_PAIR_TIMEOUT_S = 90.0
_CONNECT_ATTEMPTS = 3


def _strip_bt_text(text: str) -> str:
    """Drop bluetoothctl color codes and readline prompt markers."""
    text = text.replace("\x01", "").replace("\x02", "")
    text = re.sub(r"\x1b\[[0-9;?]*[A-Za-z]", "", text)
    return text.replace("\r", "\n")


def _take_lines(pending: str, chunk: str) -> Tuple[str, List[str]]:
    text = pending + chunk
    parts = text.split("\n")
    pending = parts.pop()
    return pending, [part.strip() for part in parts if part.strip()]


def note_discovery_line(line: str, names: Dict[str, str]) -> Optional[str]:
    """Return a MAC when ``line`` shows a Wireless Controller heard during this scan."""
    name_match = _NAME_RE.search(line)
    if name_match:
        mac = name_match.group(1).upper()
        name = name_match.group(2).strip()
        names[mac] = name
        return mac if name == _CONTROLLER_NAME else None

    new_match = _NEW_DEVICE_RE.search(line)
    if new_match:
        mac = new_match.group(1).upper()
        name = (new_match.group(2) or "").strip()
        if name:
            names[mac] = name
        return mac if names.get(mac) == _CONTROLLER_NAME else None

    rssi_match = _RSSI_RE.search(line)
    if rssi_match:
        mac = rssi_match.group(1).upper()
        return mac if names.get(mac) == _CONTROLLER_NAME else None
    return None


def cached_controller_macs(text: str) -> List[str]:
    """MACs from a ``bluetoothctl devices`` listing named Wireless Controller."""
    found: List[str] = []
    for line in text.splitlines():
        match = _CACHED_DEVICE_RE.search(line.strip())
        if match is None or match.group(2).strip() != _CONTROLLER_NAME:
            continue
        mac = match.group(1).upper()
        if mac not in found:
            found.append(mac)
    return found


class _Bluetoothctl:
    """One bluetoothctl session on a pty so its agent stays alive across commands."""

    def __init__(self) -> None:
        self._master, slave = pty.openpty()
        try:
            self._proc = subprocess.Popen(
                ["bluetoothctl"],
                stdin=slave,
                stdout=slave,
                stderr=slave,
                close_fds=True,
            )
        except FileNotFoundError:
            os.close(slave)
            os.close(self._master)
            raise RuntimeError(
                "bluetoothctl not found. Install bluez and start bluetoothd "
                "(`sudo systemctl enable --now bluetooth`)."
            ) from None
        os.close(slave)
        self._pending = ""
        self._lines: List[str] = []

    def close(self) -> None:
        proc = getattr(self, "_proc", None)
        if proc is not None and proc.poll() is None:
            try:
                os.write(self._master, b"quit\n")
            except OSError:
                pass
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=2)
        master = getattr(self, "_master", -1)
        if master >= 0:
            try:
                os.close(master)
            except OSError:
                pass
            self._master = -1

    def __enter__(self) -> "_Bluetoothctl":
        return self

    def __exit__(self, *_args: object) -> None:
        self.close()

    def send(self, command: str) -> None:
        try:
            os.write(self._master, (command + "\n").encode())
        except OSError as exc:
            raise RuntimeError("bluetoothctl stopped unexpectedly") from exc

    def _read_chunk(self, timeout: float) -> str:
        if timeout < 0:
            timeout = 0.0
        try:
            ready, _, _ = select.select([self._master], [], [], timeout)
        except (OSError, ValueError):
            return ""
        if not ready:
            return ""
        try:
            data = os.read(self._master, 4096)
        except OSError:
            return ""
        if not data:
            return ""
        return _strip_bt_text(data.decode("utf-8", "replace"))

    def next_line(self, timeout: float) -> Optional[str]:
        if self._lines:
            return self._lines.pop(0)
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            chunk = self._read_chunk(min(0.2, deadline - time.monotonic()))
            if not chunk:
                continue
            self._pending, new_lines = _take_lines(self._pending, chunk)
            if new_lines:
                self._lines.extend(new_lines)
                return self._lines.pop(0)
        return None

    def collect_until_idle(self, timeout: float, idle: float = 0.5) -> str:
        deadline = time.monotonic() + timeout
        parts: List[str] = []
        while time.monotonic() < deadline:
            line = self.next_line(min(idle, deadline - time.monotonic()))
            if line is None:
                if parts:
                    return "\n".join(parts)
                continue
            parts.append(line)
        return "\n".join(parts)


def _bt_error(action: str, output: str) -> RuntimeError:
    hint = ""
    if "No default controller" in output:
        hint = " No Bluetooth adapter found. Is bluetoothd running?"
    elif "NotAuthorized" in output or "not authorized" in output.lower():
        hint = " This user cannot control Bluetooth. Run as root, or join the bluetooth group."
    shown = output.strip()
    if len(shown) > 800:
        shown = shown[-800:]
    detail = f"\nbluetoothctl:\n{shown}" if shown else ""
    return RuntimeError(f"{action}.{hint}{detail}")


def _echoed(line: str, command: str) -> bool:
    """True when ``line`` is bluetoothctl echoing ``command``, with or without its prompt."""
    stripped = line.strip()
    if stripped == command:
        return True
    _prompt, sep, rest = stripped.rpartition("# ")
    return bool(sep) and rest == command


def _bt_command(
    bt: _Bluetoothctl,
    command: str,
    success: Tuple[str, ...],
    failure: Tuple[str, ...],
    timeout: float,
) -> None:
    """Send ``command`` and wait until a complete output line matches.

    Lines already queued from the previous command are ignored until bluetoothctl echoes
    this command, so a stale ``Powered: yes`` cannot count as success.
    """
    bt.send(command)
    deadline = time.monotonic() + timeout
    seen: List[str] = []
    echoed = False
    while time.monotonic() < deadline:
        line = bt.next_line(min(0.4, deadline - time.monotonic()))
        if line is None:
            continue
        seen.append(line)
        if not echoed:
            echoed = _echoed(line, command)
            continue
        if any(token in line for token in success):
            return
        if any(token in line for token in failure):
            raise _bt_error(f"`{command}` failed", "\n".join(seen))
    if echoed and bt._pending and any(token in bt._pending for token in success):
        return
    raise _bt_error(f"`{command}` timed out", "\n".join(seen + ([bt._pending] if bt._pending else [])))


def _command_output(bt: _Bluetoothctl, command: str, timeout: float, idle: float = 0.5) -> str:
    """Send ``command`` and return the lines that follow its echo, until output goes quiet."""
    bt.send(command)
    deadline = time.monotonic() + timeout
    echoed = False
    parts: List[str] = []
    while time.monotonic() < deadline:
        line = bt.next_line(min(idle, deadline - time.monotonic()))
        if line is None:
            if echoed:
                return "\n".join(parts)
            continue
        if not echoed:
            echoed = _echoed(line, command)
            continue
        parts.append(line)
    if not echoed:
        raise _bt_error(f"`{command}` timed out", "\n".join(parts))
    return "\n".join(parts)


def _cached_controller_names(bt: _Bluetoothctl) -> Dict[str, str]:
    """Names already stored by BlueZ. Used to recognize a pad during the scan."""
    listing = _command_output(bt, "devices", timeout=4.0)
    return {mac: _CONTROLLER_NAME for mac in cached_controller_macs(listing)}


def controllers_to_drop(cached: List[str], found: str) -> List[str]:
    """Older Wireless Controller bonds. Never the pad we are about to pair.

    ``bluetoothctl pair`` only works while BlueZ still has that device. Removing the MAC the
    scan just found makes the next ``pair`` fail with ``Device ... not available``.
    """
    return [mac for mac in cached if mac != found]


def _replace_known_controllers(bt: _Bluetoothctl, macs: List[str]) -> None:
    """Drop old Wireless Controller bonds so they are not the ones that reconnect."""
    for mac in macs:
        print(f"Removing previous pairing {mac}", flush=True)
        # "not available" / "Failed to remove" means BlueZ already forgot it. Keep going so the
        # pad still in pairing mode is not left waiting out an 8s timeout.
        _bt_command(
            bt,
            f"remove {mac}",
            success=("Device has been removed", "not available", "Failed to remove"),
            failure=(),
            timeout=8.0,
        )


def _wait_for_pairing_controller(
    bt: _Bluetoothctl,
    names: Dict[str, str],
    timeout: float,
    expected: Optional[str] = None,
) -> str:
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        line = bt.next_line(min(0.5, deadline - time.monotonic()))
        if line is None:
            continue
        mac = note_discovery_line(line, names)
        if mac is None:
            continue
        if expected is None or mac == expected:
            return mac
    if expected is None:
        raise RuntimeError(
            "No PS4 controller found. Hold Share + PS until the light bar blinks, then run again."
        )
    raise RuntimeError(
        f"Lost {expected} after removing its old bond. Hold Share + PS until the light bar blinks, then run again."
    )


def _find_controller(
    bt: _Bluetoothctl,
    names: Dict[str, str],
    timeout: float,
    expected: Optional[str] = None,
) -> str:
    _bt_command(
        bt,
        "scan on",
        success=("Discovery started",),
        failure=("Failed to start discovery",),
        timeout=8.0,
    )
    try:
        return _wait_for_pairing_controller(bt, names, timeout, expected)
    finally:
        try:
            _bt_command(
                bt,
                "scan off",
                success=("Discovery stopped", "Failed to stop discovery"),
                failure=(),
                timeout=5.0,
            )
        except RuntimeError:
            pass


def _pair_mac(bt: _Bluetoothctl, mac: str) -> None:
    _bt_command(
        bt,
        f"pair {mac}",
        success=("Pairing successful", "AlreadyExists"),
        failure=("Failed to pair", "not available"),
        timeout=30.0,
    )


def _connect_with_retries(bt: _Bluetoothctl, mac: str) -> None:
    last_error: Optional[RuntimeError] = None
    for attempt in range(1, _CONNECT_ATTEMPTS + 1):
        try:
            _bt_command(
                bt,
                f"connect {mac}",
                success=("Connection successful", "Already connected"),
                failure=("Failed to connect",),
                timeout=20.0,
            )
            return
        except RuntimeError as exc:
            last_error = exc
            if attempt == _CONNECT_ATTEMPTS:
                break
            print(f"Connect attempt {attempt} failed, retrying...", flush=True)
            time.sleep(1.0)
    assert last_error is not None
    raise last_error


def _wait_for_joystick(timeout: float = 15.0) -> None:
    pygame.init()
    deadline = time.monotonic() + timeout
    try:
        while time.monotonic() < deadline:
            pygame.joystick.quit()
            pygame.joystick.init()
            pygame.event.pump()
            if pygame.joystick.get_count() > 0:
                js = pygame.joystick.Joystick(0)
                js.init()
                print(f"Joystick ready: {js.get_name()}", flush=True)
                return
            time.sleep(0.25)
    finally:
        pygame.quit()
    raise RuntimeError(
        "Controller connected over Bluetooth, but it did not show up as a joystick. "
        "Check that this user can read /dev/input (input group)."
    )


def pair_ps4_controller() -> str:
    """Pair and connect one PS4 controller that is in pairing mode. Returns its MAC."""
    print(
        "\nWaiting up to 90s for a PS4 controller in pairing mode.\n"
        "Hold Share + PS until the light bar blinks.\n",
        flush=True,
    )
    with _Bluetoothctl() as bt:
        bt.collect_until_idle(1.5, idle=0.3)
        _bt_command(
            bt,
            "power on",
            success=("Changing power on succeeded", "Powered: yes"),
            failure=("No default controller",),
            timeout=8.0,
        )
        # bluetoothctl auto-registers a keyboard agent on startup. Replace it so Just Works
        # pairing (no PIN) is accepted with nobody at the terminal.
        _bt_command(
            bt,
            "agent off",
            success=("Agent unregistered", "No agent is registered", "Agent registration disabled"),
            failure=(),
            timeout=5.0,
        )
        _bt_command(
            bt,
            "agent NoInputNoOutput",
            success=("Agent registered", "Agent is already registered"),
            failure=("Failed to register agent",),
            timeout=5.0,
        )
        _bt_command(
            bt,
            "default-agent",
            success=("Default agent request successful",),
            failure=("Failed to request default agent",),
            timeout=5.0,
        )
        cached = list(_cached_controller_names(bt))
        # Copy so discovery can record the new pad without that MAC becoming one we delete.
        names = {mac: _CONTROLLER_NAME for mac in cached}
        mac = _find_controller(bt, names, _PAIR_TIMEOUT_S)
        print(f"Found Wireless Controller {mac}. Pairing...", flush=True)
        _replace_known_controllers(bt, controllers_to_drop(cached, mac))
        try:
            _pair_mac(bt, mac)
        except RuntimeError as exc:
            # A stale link key (pad was bonded here before, then put back in pairing mode)
            # has to be deleted and discovered again. ``pair`` cannot see a MAC that was
            # just removed, so scan until this same controller reappears.
            message = str(exc)
            if "not available" not in message and "Authentication" not in message:
                raise
            print(
                f"Could not pair the existing record for {mac}.\n"
                "Hold Share + PS until the light bar blinks.",
                flush=True,
            )
            _replace_known_controllers(bt, [mac])
            mac = _find_controller(bt, names, _PAIR_TIMEOUT_S, expected=mac)
            _pair_mac(bt, mac)
        _bt_command(
            bt,
            f"trust {mac}",
            success=("trust succeeded", "Trusted: yes"),
            failure=("Failed to set",),
            timeout=8.0,
        )
        _connect_with_retries(bt, mac)
    print(f"Paired and connected {mac}", flush=True)
    _wait_for_joystick()
    return mac


def control_ps4(config_path: Optional[str], pair: bool = False) -> int:
    if pair:
        try:
            pair_ps4_controller()
        except KeyboardInterrupt:
            print("\nPairing cancelled.", flush=True)
            return 1
        except RuntimeError as exc:
            print(f"\n{exc}", flush=True)
            return 1

    robot = initialize_feather_system(config_path)

    try:
        control_loop(robot)
    except KeyboardInterrupt:
        info("Interrupted")
    except Exception:
        robot.abort()
        raise
    finally:
        try:
            robot.abort()
        except Exception:
            pass
    return 0

