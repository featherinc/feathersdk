"""
Tests that we can communicate at high speeds with all devices.

"""

import argparse
import math
import random
import threading
import time
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path

from feathersdk.configs import PyDBaseModel, load_configs
from feathersdk.logging import LoggingLevel, flush_logs, notice
from feathersdk.quill_defs.python_qdefs.ezmotion_qdef import EZ_MOTION_MAX_TEMPERATURE, EZMotionParamCode
from feathersdk.quill_defs.python_qdefs.robstride_qdef import (
    ROB_MAX_TEMPERATURE, RobMotorError, RobOperation, RobParamCode, rob_torque_lim,
)
from feathersdk.quill_defs.python_qdefs.soc_qdef import SOCParamCode
from feathersdk.quill_defs.python_qdefs.teensy_commands_qdef import TeensyCommandOpcode
from feathersdk.robot.actuator_systems.actuator_system import ActuatorSystemConfig
from feathersdk.robot.actuators.ezmotion.ezmotion import EZMotionError, EZMotionMotorConfig
from feathersdk.robot.actuators.robstride.robstride_motor import RobstrideMotor, RobstrideMotorConfig
from feathersdk.robot.robot import FeatherRobot, FeatherRobotConfig, initialize_feather_system
from feathersdk.robot.services.camera_service import CameraColorSpace, ZedCameraService
from feathersdk.utils.constants import get_configs_dir
from feathersdk.utils.featherthreads import FeatherThread
from feathersdk.utils.feathertypes import Optional, PathLike, Union, cast

from feathersdk.logging.log_parsing import MessageDirection, ParsedLogs, Timestamp, select_and_parse_logs


_TEST_START_MSG = "Starting high-speed comms test..."
_QA_LOG_PATH = Path("./qa_test.log")
_QA_IMG_PATH = Path("./qa_img.png")


def _create_config(
    config_or_path: Optional[Union[FeatherRobotConfig, PathLike]] = None,
    wheels_hz: Optional[float] = None,
    torso_hz: Optional[float] = None,
    neck_hz: Optional[float] = None,
    arms_hz: Optional[float] = None,
    camera_hz: Optional[float] = None,
    battery_hz: Optional[float] = None,
) -> FeatherRobotConfig:
    if isinstance(config_or_path, FeatherRobotConfig):
        config = config_or_path
    else:
        config = load_configs((get_configs_dir() / "robot_conf.py") if config_or_path is None else config_or_path)
    if not isinstance(config, FeatherRobotConfig):
        raise ValueError("Config is not a FeatherRobotConfig")

    # None or a rate <= 0 disables that system. Arms nest one actuator system per arm, and each of those
    # has the thread that polls its motors, so the rate has to be applied to the nested systems too.
    for attr, hz in (
        ("navigation_system_config", wheels_hz),
        ("torso_system_config", torso_hz),
        ("neck_system_config", neck_hz),
        ("arms_system_config", arms_hz),
    ):
        if hz is None or hz <= 0:
            setattr(config, attr, None)
            continue
        system = getattr(config, attr)
        if system is None:
            raise ValueError(f"{attr} is not set, but a rate was given for it. Enable it in the config or pass none.")
        _apply_operating_frequency(system, hz)

    # None or a rate <= 0 disables the camera. A positive rate keeps it, and the test grabs a frame at that rate.
    if camera_hz is None or camera_hz <= 0:
        config.camera_service_config = None
    elif config.camera_service_config is None:
        raise ValueError(
            "camera_service_config is not set, but a rate was given for it. Enable it in the config or pass none."
        )

    # Same for the battery. Its operating frequency must be under 20 Hz.
    if battery_hz is None or battery_hz <= 0:
        config.battery_service_config = None
    elif config.battery_service_config is None:
        raise ValueError(
            "battery_service_config is not set, but a rate was given for it. Enable it in the config or pass none."
        )
    elif battery_hz >= 20:
        raise ValueError(f"battery_hz must be less than 20, got {battery_hz:g}")
    else:
        config.battery_service_config.operating_frequency = battery_hz
    config.odometry_service_config = None

    return config


def _apply_operating_frequency(system: ActuatorSystemConfig, hz: float) -> None:
    system.operating_frequency = hz
    for name in type(system).model_fields:
        child = getattr(system, name)
        if isinstance(child, ActuatorSystemConfig):
            _apply_operating_frequency(child, hz)


_MARGIN = 1.03
_POSITION_MARGIN = 0.01
_MIN_TEMP_C = 10.0
_CAN_LIMIT_S = 0.003
_TEENSY_LIMIT_S = 0.015
_TELEM_LIMIT_S = 0.020
_FEEDBACK_LIMIT_S = {"robstride": 0.045, "ezmotion": 0.200}
_DROP_FRACTION = 0.02
_LIFT_DROP_FRACTION = 0.04
_CYCLE_LIMIT = 5.0
_LIFT_CYCLE_LIMIT = 7.0
_TORSO_MOVE_RANGE_MM = (450.0, 600.0)
_TORSO_SPEED_MM_S = 75.0
_TORSO_ARRIVE_MM = 5.0
_TORSO_LATE_S = 10.0
_BASE_ROTATE_FRACTION = 0.2
_BASE_ORIENT_S = 0.5
_BASE_OMEGA_RANGE_RAD_S = (0.15, 0.4)  # magnitude; direction is random
_BASE_SPEED_RANGE_M_S = (0.08, 0.2)
_BASE_MOVE_TIME_RANGE_S = (1.0, 3.0)
_NECK_ARRIVE_RAD = 0.05
# BQ34Z100 pack voltage is millivolts. The pack is 48 V LiFePO4; the window is that pack with margin.
_BATTERY_VOLTAGE_RANGE_V = (30.0, 62.0)
_BATTERY_VOLTAGE_STEP_V = 2.0
_BATTERY_SOC_RANGE = (0.0, 100.0)
_BATTERY_SOC_STEP = 2.0
_EZ_RATED_TORQUE_PERMIL = 1000.0
_MAX_TEMP_C = {"robstride": float(ROB_MAX_TEMPERATURE), "ezmotion": float(EZ_MOTION_MAX_TEMPERATURE)}

# Replies that close an outstanding Robstride command. Fault frames are unsolicited, so they do not.
_ROB_REPLY_OPS = {
    int(op) for op in (
        RobOperation.GET_DEVICE_ID, RobOperation.MOTOR_FEEDBACK, RobOperation.BEGIN_FLASH,
        RobOperation.FLASH_FILE_INFO, RobOperation.FLASH_DATA, RobOperation.END_FLASH,
        RobOperation.READ_PARAM, RobOperation.SET_ACTIVE_REPORTING,
    )
}
_ROB_FEEDBACK_OPS = {int(RobOperation.MOTOR_FEEDBACK), int(RobOperation.SET_ACTIVE_REPORTING)}
_EZ_READ_OK = {0x4F, 0x4B, 0x43}  # SDO read success, 1/2/4 byte
_EZ_STATE_PCODES = {
    int(code) for code in (
        EZMotionParamCode.POSITION, EZMotionParamCode.ERROR_STATUS, EZMotionParamCode.VELOCITY,
        EZMotionParamCode.TORQUE, EZMotionParamCode.CURRENT, EZMotionParamCode.TEMPERATURE,
    )
}
_PARAMS = {
    "robstride": {
        "position": "FB_POSITION", "torque": "FB_TORQUE", "speed": "FB_VELOCITY",
        "temperature": "FB_TEMP", "errors": "FB_ERRORS",
    },
    "ezmotion": {
        "position": "POSITION", "torque": "TORQUE", "speed": "VELOCITY",
        "temperature": "TEMPERATURE", "errors": "ERROR_STATUS",
    },
}


@dataclass
class _Motor:
    name: str
    motor_id: int
    kind: str
    op_freq: float
    field: str
    rated_torque: float
    angle_range: Optional[tuple[float, float]]


def _motors(config: FeatherRobotConfig) -> list[_Motor]:
    """Motors on enabled systems, in config order. The first system to use an id wins."""
    found: dict[int, _Motor] = {}

    def walk(obj: object, hz: Optional[float] = None, field: str = "") -> None:
        if isinstance(obj, (RobstrideMotorConfig, EZMotionMotorConfig)):
            span = getattr(obj, "angle_range", None)
            found.setdefault(int(obj.id), _Motor(
                name=obj.name,
                motor_id=int(obj.id),
                kind="ezmotion" if isinstance(obj, EZMotionMotorConfig) else "robstride",
                op_freq=float(hz or 0.0),
                field=field,
                rated_torque=_rated_torque(obj),
                angle_range=(float(span[0]), float(span[1])) if span is not None else None,
            ))
            return
        if isinstance(obj, ActuatorSystemConfig):
            hz = float(obj.operating_frequency)
        if isinstance(obj, PyDBaseModel):
            for name in type(obj).model_fields:
                child = getattr(obj, name)
                if child is not None:
                    walk(child, hz, name)
        elif isinstance(obj, (list, tuple)):
            for child in obj:
                walk(child, hz, field)

    walk(config)
    return list(found.values())


def _rated_torque(motor: Union[RobstrideMotorConfig, EZMotionMotorConfig]) -> float:
    """Protocol rated torque, in the same units as that motor's torque telemetry."""
    if isinstance(motor, EZMotionMotorConfig):
        return _EZ_RATED_TORQUE_PERMIL
    return float(rob_torque_lim[int(motor.version)])


def _fmt(value: float) -> str:
    return f"{value:.6g}"


def _percentile(ordered: list[float], fraction: float) -> float:
    """Linear percentile. ``ordered`` is sorted ascending."""
    if len(ordered) == 1:
        return ordered[0]
    rank = (len(ordered) - 1) * fraction
    lo = int(rank)
    hi = min(lo + 1, len(ordered) - 1)
    return ordered[lo] * (1 - (rank - lo)) + ordered[hi] * (rank - lo)


def _p99(values: list[float]) -> float:
    return _percentile(sorted(values), 0.99)


def _stats(values: list[float]) -> str:
    ordered = sorted(values)
    parts = {
        "min": ordered[0],
        "avg": sum(ordered) / len(ordered),
        "p95": _percentile(ordered, 0.95),
        "p99": _percentile(ordered, 0.99),
        "max": ordered[-1],
    }
    body = ", ".join(f'"{key}": {_fmt(value)}' for key, value in parts.items())
    return "{" + body + "}"


def _deltas(times: list[float]) -> list[float]:
    ordered = sorted(times)
    return [b - a for a, b in zip(ordered, ordered[1:])]


def _banner(title: str, char: str) -> None:
    line = char * len(title)
    print(f"{line}\n{title}\n{line}")


def _window_start(logs: ParsedLogs) -> Optional[float]:
    """Host time of the test-start notice. Events at or before it are still initialization."""
    start = None
    for event in logs.log_lines:
        if _TEST_START_MSG in event.message:
            start = event.timestamp.to_seconds()
    return start


def _position_ranges(logs: ParsedLogs, motors: list[_Motor]) -> dict[int, tuple[float, float]]:
    """Calibrated travel per motor: last Robstride init range, else config; EZMotion min/max writes."""
    rob: dict[int, tuple[float, float]] = {}
    ez_lo: dict[int, float] = {}
    ez_hi: dict[int, float] = {}
    min_code, max_code = int(EZMotionParamCode.MIN_POSITION_LIMIT), int(EZMotionParamCode.MAX_POSITION_LIMIT)
    for msg in logs.teensy_messages:
        if msg.direction != MessageDirection.SEND:
            continue
        aid = msg.parameters.get("actuator_id")
        if aid is None:
            continue
        aid = int(aid)
        if msg.opcode == TeensyCommandOpcode.CMD_ROB_INITIALIZE_MOTOR:
            lo, hi = msg.parameters.get("cal_range_min"), msg.parameters.get("cal_range_max")
            if lo is not None and hi is not None:
                rob[aid] = (float(lo), float(hi))
        elif msg.opcode == TeensyCommandOpcode.CMD_EZ_MOTION_WRITE_PARAM:
            pcode = msg.parameters.get("pcode")
            if pcode is None:
                continue
            if int(pcode) == min_code:
                ez_lo[aid] = float(msg.parameters["value"])
            elif int(pcode) == max_code:
                ez_hi[aid] = float(msg.parameters["value"])

    ranges: dict[int, tuple[float, float]] = {}
    for motor in motors:
        if motor.kind == "robstride":
            span = rob.get(motor.motor_id, motor.angle_range)
            if span is not None:
                ranges[motor.motor_id] = span
        elif motor.motor_id in ez_lo and motor.motor_id in ez_hi:
            lo, hi = ez_lo[motor.motor_id], ez_hi[motor.motor_id]
            ranges[motor.motor_id] = (min(lo, hi), max(lo, hi))
    return ranges


def _samples(logs: ParsedLogs, motors: list[_Motor], t0: float) -> dict[tuple[int, str], list[float]]:
    """Telemetry values after ``t0``, keyed by (motor id, param name).

    Named updates (``actuator.PARAM``) win. Older logs only have ``channel_N``, which motor-init
    ``telem_inds`` map back to a parameter in pcode order.
    """
    by_name = {motor.name: motor.motor_id for motor in motors}
    channels: dict[int, tuple[int, str]] = {}
    inits = (
        (TeensyCommandOpcode.CMD_ROB_INITIALIZE_MOTOR, RobParamCode),
        (TeensyCommandOpcode.CMD_EZ_MOTION_INITIALIZE_MOTOR, EZMotionParamCode),
    )
    for msg in logs.teensy_messages:
        if msg.direction != MessageDirection.SEND:
            continue
        for opcode, codes in inits:
            if msg.opcode != opcode:
                continue
            aid, inds = msg.parameters.get("actuator_id"), msg.parameters.get("telem_inds")
            if aid is None or not inds:
                continue
            for pcode, tid in enumerate(inds):
                try:
                    channels[int(tid)] = (int(aid), codes(pcode).name)
                except ValueError:
                    continue

    samples: dict[tuple[int, str], list[float]] = defaultdict(list)
    for update in logs.telemetry_updates:
        if update.timestamp.to_seconds() <= t0 or isinstance(update.value, Timestamp):
            continue
        key = None
        if update.actuator_name:
            motor_id = by_name.get(update.actuator_name)
            if motor_id is not None:
                key = (motor_id, update.param_name)
        if key is None:
            key = channels.get(update.tid)
        if key is None:
            continue
        try:
            samples[key].append(float(update.value))
        except (TypeError, ValueError):
            continue
    return samples


def _on_can_bus(frame, motor: _Motor) -> bool:
    if motor.kind == "robstride":
        if not frame.extended:
            return False
        shift = 0 if frame.direction == MessageDirection.SEND else 8
        return (frame.can_id >> shift) & 0xFF == motor.motor_id
    if frame.extended:
        return False
    base = 0x600 if frame.direction == MessageDirection.SEND else 0x580
    return frame.can_id == base | motor.motor_id


def _can_stats(logs: ParsedLogs, motor: _Motor, t0: float) -> tuple[list[float], list[float], int, int]:
    """Response times, feedback timestamps, dropped sends, and total sends.

    Robstride: one outstanding command per bus. A new send, or the end of the log, drops it. Firmware-version frames
    answer a command but are not feedback.

    EZMotion: commands are CANopen SDOs, and a reply carries its request's object (bytes 1-3: index and subindex), so
    each object has its own outstanding command and a reply answers only a request for its object. A new send to the
    same object, or the end of the log, drops it. The torso tick sends two reads at once (position and one state
    parameter, `LinearEZMotionTorsoSystem._request_state`), which one outstanding command per bus counted as a drop
    for every pair: half of its sends.
    """
    by_bus: dict[int, list] = defaultdict(list)
    for frame in logs.candump:
        if frame.timestamp.to_seconds() > t0 and _on_can_bus(frame, motor):
            by_bus[frame.bus].append(frame)

    response_times: list[float] = []
    feedback_times: list[float] = []
    dropped = sent = 0
    for frames in by_bus.values():
        frames.sort(key=lambda frame: frame.timestamp)
        # Send time of each outstanding command: keyed by SDO object for EZMotion, a single None key for Robstride.
        pending: dict[Optional[bytes], float] = {}
        for frame in frames:
            ts = frame.timestamp.to_seconds()
            key = bytes(frame.data[1:4]) if motor.kind == "ezmotion" else None
            if frame.direction == MessageDirection.SEND:
                if key in pending:
                    dropped += 1
                pending[key] = ts
                sent += 1
                continue
            if motor.kind == "robstride":
                op = (frame.can_id >> 24) & 0x1F
                if op not in _ROB_REPLY_OPS:
                    continue
                if op in _ROB_FEEDBACK_OPS and frame.data[:3] != b"\x00\xc4V":
                    feedback_times.append(ts)
            elif bool(frame.data) and frame.data[0] in _EZ_READ_OK:
                feedback_times.append(ts)
            sent_at = pending.get(key)
            if sent_at is not None and ts >= sent_at:
                response_times.append(ts - sent_at)
                del pending[key]
        dropped += len(pending)
    return response_times, feedback_times, dropped, sent


def _request_times(logs: ParsedLogs, motor: _Motor, t0: float) -> list[float]:
    """Timestamps of the commands this motor's control loop sends to ask for feedback."""
    if motor.kind == "ezmotion":
        opcode, pcodes = TeensyCommandOpcode.CMD_EZ_MOTION_READ_PARAM, _EZ_STATE_PCODES
    elif motor.field.startswith("turning"):
        opcode, pcodes = TeensyCommandOpcode.CMD_ROB_WRITE_PARAM, {int(RobParamCode.LOC_REF)}
    elif motor.field.startswith("drive"):
        opcode, pcodes = TeensyCommandOpcode.CMD_ROB_WRITE_PARAM, {int(RobParamCode.SPD_REF)}
    else:
        opcode, pcodes = TeensyCommandOpcode.CMD_ROB_WRITE_PARAM, {int(RobParamCode.CAN_TIMEOUT)}

    times = []
    for msg in logs.teensy_messages:
        if msg.direction != MessageDirection.SEND or msg.opcode != opcode or msg.timestamp.to_seconds() <= t0:
            continue
        aid, pcode = msg.parameters.get("actuator_id"), msg.parameters.get("pcode")
        if aid is not None and pcode is not None and int(aid) == motor.motor_id and int(pcode) in pcodes:
            times.append(msg.timestamp.to_seconds())
    return times


def _error_names(kind: str, values: list[float]) -> list[str]:
    enum = EZMotionError if kind == "ezmotion" else RobMotorError
    known = 0
    for err in enum:
        known |= 1 << int(err)
    seen: list[str] = []
    for value in values:
        flags = int(value)
        if not flags:
            continue
        names = [err.name for err in enum if flags & (1 << int(err))]
        extra = flags & ~known
        if extra:
            names.append(f"0x{extra:X}")
        for name in names or [f"0x{flags:X}"]:
            if name not in seen:
                seen.append(name)
    return seen


def _report_motor(
    logs: ParsedLogs, motor: _Motor, samples: dict, ranges: dict, t0: float, failures: list[str],
) -> None:
    _banner(motor.name, "-")
    series = {label: samples.get((motor.motor_id, param), []) for label, param in _PARAMS[motor.kind].items()}
    for label in ("position", "torque", "speed", "temperature"):
        if series[label]:
            print(f"* {label}: {_stats(series[label])}")
    if series["errors"]:
        names = _error_names(motor.kind, series["errors"])
        print(f"* errors: {'None' if not names else '[' + ', '.join(names) + ']'}")
        if names:
            failures.append(f"{motor.name} errors: [{', '.join(names)}]")

    position, span = series["position"], ranges.get(motor.motor_id)
    if position and span is not None:
        pad = _POSITION_MARGIN * (span[1] - span[0])
        lo_lim, hi_lim = span[0] - pad, span[1] + pad
        lo, hi = min(position), max(position)
        if lo < lo_lim or hi > hi_lim:
            failures.append(
                f"{motor.name} position min {_fmt(lo)} max {_fmt(hi)}, "
                f"allowed [{_fmt(lo_lim)}, {_fmt(hi_lim)}] "
                f"(calibrated [{_fmt(span[0])}, {_fmt(span[1])}] plus 1% on each side)"
            )
    elif position:
        failures.append(f"{motor.name} position has no calibrated range")

    if series["torque"]:
        peak, limit = max(abs(v) for v in series["torque"]), motor.rated_torque * _MARGIN
        if peak > limit:
            failures.append(
                f"{motor.name} torque max abs {_fmt(peak)}, limit {_fmt(limit)} "
                f"(103% of rated {_fmt(motor.rated_torque)})"
            )

    if series["temperature"]:
        floor, peak = min(series["temperature"]), max(series["temperature"])
        limit = _MAX_TEMP_C[motor.kind] * _MARGIN
        if peak > limit:
            failures.append(
                f"{motor.name} temperature max {_fmt(peak)}, limit {_fmt(limit)} "
                f"(103% of {_fmt(_MAX_TEMP_C[motor.kind])})"
            )
        if floor <= _MIN_TEMP_C:
            failures.append(f"{motor.name} temperature min {_fmt(floor)}, must be > {_fmt(_MIN_TEMP_C)}")

    response_times, feedback_times, dropped, sent = _can_stats(logs, motor, t0)
    if response_times:
        print(f"* can response time: {_stats(response_times)}")
        response_p99 = _p99(response_times)
        if response_p99 >= _CAN_LIMIT_S:
            failures.append(
                f"{motor.name} can response time p99 {_fmt(response_p99)}s, limit {_fmt(_CAN_LIMIT_S)}s"
            )
    print(f"* dropped messages: {dropped}")
    drop_limit = _LIFT_DROP_FRACTION if motor.field == "lift_motor" else _DROP_FRACTION
    if sent and dropped / sent > drop_limit:
        failures.append(
            f"{motor.name} dropped messages {dropped}/{sent} ({100.0 * dropped / sent:.3g}%), "
            f"limit <= {100.0 * drop_limit:.3g}%"
        )

    feedback_deltas = _deltas(feedback_times)
    if feedback_deltas:
        print(f"* feedback delay: {_stats(feedback_deltas)}")
        limit = _FEEDBACK_LIMIT_S[motor.kind]
        feedback_p99 = _p99(feedback_deltas)
        if feedback_p99 >= limit:
            failures.append(f"{motor.name} feedback delay p99 {_fmt(feedback_p99)}s, limit {_fmt(limit)}s")
    else:
        failures.append(f"{motor.name} feedback delay: fewer than 2 feedback updates")

    request_deltas = _deltas(_request_times(logs, motor, t0))
    if request_deltas:
        print(f"* time between requests: {_stats(request_deltas)}")
    if motor.op_freq <= 0:
        failures.append(f"{motor.name} time between requests: operating frequency is {motor.op_freq}")
    elif not request_deltas:
        failures.append(f"{motor.name} time between requests: fewer than 2 feedback requests")
    else:
        request_p99 = _p99(request_deltas)
        cycles = _LIFT_CYCLE_LIMIT if motor.field == "lift_motor" else _CYCLE_LIMIT
        limit = cycles / motor.op_freq
        if request_p99 >= limit:
            failures.append(
                f"{motor.name} time between requests p99 {_fmt(request_p99)}s, "
                f"limit {_fmt(limit)}s ({cycles:g} / {_fmt(motor.op_freq)} Hz)"
            )


def _battery_series(logs: ParsedLogs, t0: float) -> dict[str, list[float]]:
    """Gauge samples after ``t0``, keyed by parameter name.

    ``BQ_VOLTAGE`` is millivolts. ``BQ_STATE_OF_CHARGE`` is percent. Current logs name channels
    ``channel_N``, so the SOC init ``telem_inds`` map those back to a parameter in pcode order.
    """
    channels: dict[int, str] = {}
    for msg in logs.teensy_messages:
        if msg.direction != MessageDirection.SEND or msg.opcode != TeensyCommandOpcode.CMD_SOC_INITIALIZE_SOC:
            continue
        inds = msg.parameters.get("telem_inds")
        if not inds:
            continue
        for pcode, tid in enumerate(inds):
            try:
                channels[int(tid)] = SOCParamCode(pcode).name
            except ValueError:
                continue

    wanted = {"BQ_VOLTAGE", "BQ_STATE_OF_CHARGE"}
    series: dict[str, list[float]] = {name: [] for name in wanted}
    for update in logs.telemetry_updates:
        if update.timestamp.to_seconds() <= t0 or isinstance(update.value, Timestamp):
            continue
        name = update.param_name if update.param_name in wanted else channels.get(update.tid)
        if name not in wanted:
            continue
        try:
            series[name].append(float(update.value))
        except (TypeError, ValueError):
            continue
    return series


def _report_battery(logs: ParsedLogs, hz: float, t0: float, failures: list[str]) -> None:
    """Range, step, and poll-rate checks for pack voltage and state of charge."""
    _banner("Battery", "-")
    series = _battery_series(logs, t0)
    signals = (
        ("voltage", [value / 1000.0 for value in series["BQ_VOLTAGE"]],
         _BATTERY_VOLTAGE_RANGE_V, _BATTERY_VOLTAGE_STEP_V, "V", SOCParamCode.BQ_VOLTAGE),
        ("state of charge", series["BQ_STATE_OF_CHARGE"],
         _BATTERY_SOC_RANGE, _BATTERY_SOC_STEP, "%", SOCParamCode.BQ_STATE_OF_CHARGE),
    )
    for label, values, span, step_limit, unit, pcode in signals:
        if values:
            print(f"* {label}: {_stats(values)}")
        steps = [abs(b - a) for a, b in zip(values, values[1:])]
        if steps:
            print(f"* {label} step: {_stats(steps)}")
        if len(values) < 2:
            failures.append(f"battery {label}: fewer than 2 updates")
        else:
            lo, hi = min(values), max(values)
            if lo < span[0] or hi > span[1]:
                failures.append(
                    f"battery {label} min {_fmt(lo)} max {_fmt(hi)} {unit}, "
                    f"allowed [{_fmt(span[0])}, {_fmt(span[1])}] {unit}"
                )
            peak = max(steps)
            if peak > step_limit:
                failures.append(f"battery {label} step max {_fmt(peak)} {unit}, limit {_fmt(step_limit)} {unit}")

        request_times = []
        for msg in logs.teensy_messages:
            if msg.direction != MessageDirection.SEND or msg.opcode != TeensyCommandOpcode.CMD_SOC_READ_PARAM:
                continue
            ts, got = msg.timestamp.to_seconds(), msg.parameters.get("pcode")
            if ts > t0 and got is not None and int(got) == int(pcode):
                request_times.append(ts)
        request_deltas = _deltas(request_times)
        if not request_deltas:
            failures.append(f"battery {label} time between requests: fewer than 2 read requests")
            continue
        print(f"* {label} time between requests: {_stats(request_deltas)}")
        request_p99, limit = _p99(request_deltas), _CYCLE_LIMIT / hz
        if request_p99 >= limit:
            failures.append(
                f"battery {label} time between requests p99 {_fmt(request_p99)}s, "
                f"limit {_fmt(limit)}s ({_CYCLE_LIMIT:g} / {_fmt(hz)} Hz)"
            )


def _teensy_response_times(logs: ParsedLogs, t0: float) -> list[float]:
    pending: dict[int, float] = {}
    times: list[float] = []
    for msg in logs.teensy_messages:
        ts = msg.timestamp.to_seconds()
        if ts <= t0:
            continue
        if msg.direction == MessageDirection.SEND:
            pending[msg.message_id] = ts
        elif msg.message_id in pending and ts >= pending[msg.message_id]:
            times.append(ts - pending.pop(msg.message_id))
    return times


def print_report(
    logs: ParsedLogs,
    config: FeatherRobotConfig,
    test_duration: float,
    torso_misses: Optional[int] = None,
    camera_frames: Optional[tuple[int, int]] = None,
) -> None:
    """Print per-motor, Teensy, and SDK stats, then ``success!`` or ``ERRORS``.

    Every checked event is after the test-start notice, once initialization has finished.
    Calibrated ranges still come from the init commands before that notice.
    When the battery service is enabled, pack voltage and state of charge are checked the same way:
    in range, no large step between samples, and read requests keeping up with the poll rate.
    ``torso_misses`` is the number of torso targets that were still outside the arrival
    window after the travel time plus ``_TORSO_LATE_S``. None means the torso was not commanded.
    ``camera_frames`` is ``(captured, flat)`` when the camera ran, and None when it was disabled.
    A flat frame is one whose sampled pixels are all the same color.
    """
    t0 = _window_start(logs)
    if t0 is None:
        print("Result: ERRORS")
        print(f"* log has no {_TEST_START_MSG!r} message, so initialization never finished")
        return
    motors = _motors(config)
    samples = _samples(logs, motors, t0)
    ranges = _position_ranges(logs, motors)
    failures: list[str] = []

    for index, motor in enumerate(motors):
        if index:
            print()
        _report_motor(logs, motor, samples, ranges, t0, failures)

    battery = config.battery_service_config
    if battery is not None:
        print()
        _report_battery(logs, float(battery.operating_frequency), t0, failures)

    print()
    _banner("Teensy Stats", "*")
    comms = config.comms_manager_config
    print(f"* emulated teensy: {bool(comms is not None and comms.use_emulated_teensy)}")
    teensy_times = _teensy_response_times(logs, t0)
    if teensy_times:
        print(f"* response time: {_stats(teensy_times)}")
        teensy_p99 = _p99(teensy_times)
        if teensy_p99 >= _TEENSY_LIMIT_S:
            failures.append(f"teensy response time p99 {_fmt(teensy_p99)}s, limit {_fmt(_TEENSY_LIMIT_S)}s")
    else:
        failures.append("teensy response time: no matched responses")

    print()
    _banner("SDK-Side Stats", "*")
    telem_deltas = _deltas(sorted({
        update.timestamp.to_seconds() for update in logs.telemetry_updates if update.timestamp.to_seconds() > t0
    }))
    if telem_deltas:
        print(f"* time between telem updates: {_stats(telem_deltas)}")
    if not telem_deltas:
        failures.append("time between telem updates: fewer than 2 telemetry batches")
    else:
        telem_p99 = _p99(telem_deltas)
        if telem_p99 > _TELEM_LIMIT_S:
            failures.append(
                f"time between telem updates p99 {_fmt(telem_p99)}s, limit {_fmt(_TELEM_LIMIT_S)}s"
            )

    lift = next((motor for motor in motors if motor.kind == "ezmotion" and motor.field == "lift_motor"), None)
    if lift is not None:
        heartbeat, sdo, emcy = 0x700 + lift.motor_id, 0x580 + lift.motor_id, 0x80 + lift.motor_id
        counts = {"heartbeat": 0, "abort": 0}
        emcy_groups: dict[bytes, int] = defaultdict(int)
        for frame in logs.candump:
            if frame.timestamp.to_seconds() <= t0:
                continue
            if frame.can_id == heartbeat:
                counts["heartbeat"] += 1
            elif frame.can_id == sdo and frame.data[:1] == b"\x80":
                counts["abort"] += 1
            elif frame.can_id == emcy:
                emcy_groups[frame.data[:2]] += 1
        emcy_body = ", ".join(
            f"{' '.join(f'{byte:02X}' for byte in key)}: {emcy_groups[key]}" for key in sorted(emcy_groups)
        )
        print(f"* num 0x{heartbeat:X} messages: {counts['heartbeat']}")
        print(f"* num 0x{sdo:X} messages: {counts['abort']}")
        print(f"* num 0x{emcy:X} messages: {emcy_body or '0'}")
        if counts["heartbeat"]:
            failures.append(f"num 0x{heartbeat:X} messages {counts['heartbeat']}, limit 0")
        if emcy_groups:
            failures.append(
                f"num 0x{emcy:X} messages {sum(emcy_groups.values())} ({emcy_body}), limit 0"
            )

    n_warn = sum(
        event.level == LoggingLevel.WARNING and event.timestamp.to_seconds() > t0 for event in logs.log_lines
    )
    n_bad = sum(
        event.level in (LoggingLevel.ERROR, LoggingLevel.CRITICAL) and event.timestamp.to_seconds() > t0
        for event in logs.log_lines
    )
    if camera_frames is not None:
        captured, flat = camera_frames
        print(f"* camera frames: {captured}")
        print(f"* camera frames with a flat image: {flat}")
        if captured:
            print(f"* camera image: {_QA_IMG_PATH}")
        if captured == 0:
            failures.append("camera captured no frames")
        elif flat:
            failures.append(f"camera frames with a flat image {flat}, limit 0")

    print(f"* num logging WARNING messages: {n_warn}")
    print(f"* num logging ERROR/CRITICAL messages: {n_bad}")
    if n_warn >= test_duration:
        failures.append(f"num WARNING messages {n_warn}, limit < {_fmt(test_duration)}")
    if n_bad:
        failures.append(f"num ERROR/CRITICAL messages {n_bad}, limit 0")
    if torso_misses is not None:
        print(f"* torso failed to reach position: {torso_misses}")
        if torso_misses > 0:
            failures.append(f"torso failed to reach position {torso_misses}, limit 0")

    print()
    if not failures:
        print("Result: success!")
        return
    print("Result: ERRORS")
    for failure in failures:
        print(f"* {failure}")


def _uniform(rng: random.Random, bounds: tuple[float, float]) -> float:
    low, high = min(bounds), max(bounds)
    return rng.uniform(low, high)


def _hold_velocity(
    nav, vx: float, vy: float, omega: float, seconds: float, stop: threading.Event, orient_only: bool = False,
) -> None:
    nav.set_velocity(vx, vy, omega, orient_only=orient_only)
    end = time.monotonic() + seconds
    while not stop.is_set():
        remaining = end - time.monotonic()
        if remaining <= 0:
            return
        time.sleep(min(0.05, remaining))


def _torso_arrive_limit_s(distance_mm: float) -> float:
    """Seconds allowed to travel ``distance_mm`` at ``_TORSO_SPEED_MM_S``, plus ``_TORSO_LATE_S``."""
    return abs(distance_mm) / _TORSO_SPEED_MM_S + _TORSO_LATE_S


def _move_torso(robot: FeatherRobot, deadline: float, stop: threading.Event, misses: list[int]) -> None:
    """Move the torso until ``deadline``.

    The first target is the bottom of ``_TORSO_MOVE_RANGE_MM``. Later targets are random in that range.
    A target that is still outside ``_TORSO_ARRIVE_MM`` after the travel time plus ``_TORSO_LATE_S``
    is counted in ``misses`` and replaced with a new target. Stopping for the test deadline does not count.
    """
    torso = robot.torso_system
    if torso is None:
        raise RuntimeError("Moving the torso requires the torso system. Do not pass --torso-hz none.")
    rng = random.Random()
    low, high = min(_TORSO_MOVE_RANGE_MM), max(_TORSO_MOVE_RANGE_MM)
    height = low
    counted = 0
    try:
        while time.monotonic() < deadline and not stop.is_set():
            current = torso.get_height()
            torso.go_to(height, velocity=_TORSO_SPEED_MM_S, block=True)
            arrive_by = time.monotonic() + _torso_arrive_limit_s(height - current)
            reached = abs(current - height) <= _TORSO_ARRIVE_MM
            while (
                not reached
                and time.monotonic() < deadline
                and time.monotonic() < arrive_by
                and not stop.is_set()
            ):
                reached = abs(torso.get_height() - height) <= _TORSO_ARRIVE_MM
                if not reached:
                    time.sleep(0.05)
            if not reached and not stop.is_set() and time.monotonic() >= arrive_by:
                reached = abs(torso.get_height() - height) <= _TORSO_ARRIVE_MM
            if not reached and not stop.is_set() and time.monotonic() >= arrive_by:
                counted += 1
            height = rng.uniform(low, high)
    finally:
        misses[0] = counted


def _spin_in_place(nav, rng: random.Random, deadline: float, stop: threading.Event) -> None:
    """Yaw in place. Wheels settle on the spin heading, then the base turns and stops."""
    drive_time = min(_uniform(rng, _BASE_MOVE_TIME_RANGE_S), deadline - time.monotonic() - _BASE_ORIENT_S)
    if drive_time <= 0 or stop.is_set():
        return
    omega = _uniform(rng, _BASE_OMEGA_RANGE_RAD_S) * rng.choice((-1.0, 1.0))
    _hold_velocity(nav, 0.0, 0.0, omega, _BASE_ORIENT_S, stop, orient_only=True)
    if stop.is_set():
        return
    _hold_velocity(nav, 0.0, 0.0, omega, drive_time, stop)
    nav.set_velocity(0.0, 0.0, 0.0)


def _out_and_back(nav, rng: random.Random, deadline: float, stop: threading.Event) -> None:
    """Drive along a random heading, then reverse for the same time so the base returns."""
    leg = min(_uniform(rng, _BASE_MOVE_TIME_RANGE_S), (deadline - time.monotonic() - _BASE_ORIENT_S) / 2.0)
    if leg <= 0 or stop.is_set():
        return
    heading = rng.uniform(-math.pi, math.pi)
    speed = _uniform(rng, _BASE_SPEED_RANGE_M_S)
    vx, vy = speed * math.cos(heading), speed * math.sin(heading)
    _hold_velocity(nav, vx, vy, 0.0, _BASE_ORIENT_S, stop, orient_only=True)
    if stop.is_set():
        return
    _hold_velocity(nav, vx, vy, 0.0, leg, stop)
    if stop.is_set():
        return
    _hold_velocity(nav, -vx, -vy, 0.0, leg, stop)
    nav.set_velocity(0.0, 0.0, 0.0)


def _move_base(robot: FeatherRobot, deadline: float, stop: threading.Event) -> None:
    nav = robot.navigation_system
    if nav is None:
        raise RuntimeError("Moving the base requires the base. Do not pass --wheels-hz none.")
    rng = random.Random()
    try:
        while time.monotonic() < deadline and not stop.is_set():
            if deadline - time.monotonic() <= _BASE_ORIENT_S:
                break
            if rng.random() < _BASE_ROTATE_FRACTION:
                _spin_in_place(nav, rng, deadline, stop)
            else:
                _out_and_back(nav, rng, deadline, stop)
    finally:
        nav.set_velocity(0.0, 0.0, 0.0)


def _command_angle_range(motor: RobstrideMotor) -> tuple[float, float]:
    """Range the Teensy will accept: measured hard stops after calibration, else the config estimate."""
    state = motor.calibration_state
    span = state.calibrated_angle_range if state.calibrated else motor.config.angle_range
    return (float(span[0]), float(span[1]))


def _move_neck(robot: FeatherRobot, deadline: float, stop: threading.Event) -> None:
    """Move the neck to random pitches and yaws inside each motor's calibrated angle range."""
    neck = robot.neck_system
    if neck is None:
        raise RuntimeError("Moving the neck requires the neck system. Do not pass --neck-hz none.")
    rng = random.Random()
    pitch_range = _command_angle_range(neck.pitch_motor)
    yaw_range = _command_angle_range(neck.yaw_motor)
    while time.monotonic() < deadline and not stop.is_set():
        pitch = _uniform(rng, pitch_range)
        yaw = _uniform(rng, yaw_range)
        neck.go_to(pitch=pitch, yaw=yaw, block=True)
        while time.monotonic() < deadline and not stop.is_set():
            pitch_now = neck.pitch_motor.telemetry.get_latest_value(
                neck.pitch_motor.PARAMS.FB_POSITION, default=None
            )
            yaw_now = neck.yaw_motor.telemetry.get_latest_value(neck.yaw_motor.PARAMS.FB_POSITION, default=None)
            if (
                pitch_now is not None
                and yaw_now is not None
                and abs(float(pitch_now) - pitch) <= _NECK_ARRIVE_RAD
                and abs(float(yaw_now) - yaw) <= _NECK_ARRIVE_RAD
            ):
                break
            time.sleep(0.05)


def _move_during_test(robot: FeatherRobot, duration: float, moves: set[str], torso_misses: list[int]) -> None:
    """Run the selected movers until ``duration`` seconds have elapsed.

    ``torso_misses`` receives the number of torso targets that were not reached in time.
    """
    stop = threading.Event()
    deadline = time.monotonic() + duration
    errors: list[BaseException] = []
    jobs = []
    if "torso" in moves:
        jobs.append(("qa_torso_move", lambda: _move_torso(robot, deadline, stop, torso_misses)))
    if "base" in moves:
        jobs.append(("qa_base_move", lambda: _move_base(robot, deadline, stop)))
    if "neck" in moves:
        jobs.append(("qa_neck_move", lambda: _move_neck(robot, deadline, stop)))

    threads = []
    for name, job in jobs:
        def run(job=job) -> None:
            try:
                job()
            except BaseException as exc:
                errors.append(exc)
                stop.set()

        thread = threading.Thread(target=run, name=name, daemon=True)
        thread.start()
        threads.append(thread)
    try:
        while any(thread.is_alive() for thread in threads):
            for thread in threads:
                thread.join(timeout=0.2)
    finally:
        stop.set()
        for thread in threads:
            thread.join()
    if errors:
        raise errors[0]


def _selected_moves(moving: bool, only_torso: bool, only_base: bool, only_neck: bool) -> set[str]:
    chosen = {name for name, enabled in (("torso", only_torso), ("base", only_base), ("neck", only_neck)) if enabled}
    if chosen:
        return chosen
    if moving:
        return {"torso", "base", "neck"}
    return set()


def main(
    config_or_path: Optional[Union[FeatherRobotConfig, PathLike]] = None,
    test_duration: float = 120.0,
    wheels_hz: Optional[float] = None,
    torso_hz: Optional[float] = None,
    neck_hz: Optional[float] = None,
    arms_hz: Optional[float] = None,
    camera_hz: Optional[float] = 30.0,
    battery_hz: Optional[float] = 5.0,
    moving: bool = False,
    only_torso: bool = False,
    only_base: bool = False,
    only_neck: bool = False,
):
    """
    Test that we can communicate at high speeds with all devices.

    Set a hz to None or <= 0 to skip testing that device. Will set that device to None if skipped.
    ``camera_hz`` defaults to 30. Each frame is checked for a flat image, and the first frame
    is written to ``./qa_img.png``.
    ``battery_hz`` defaults to 5. Pack voltage must stay in range and state of charge must stay
    within 0-100%. Neither may jump between samples.
    ``--moving`` moves the torso, base, and neck. ``--only-torso``, ``--only-base``, and
    ``--only-neck`` restrict that to the systems named, and can be combined.
    """
    config = _create_config(config_or_path, wheels_hz, torso_hz, neck_hz, arms_hz, camera_hz, battery_hz)
    robot: FeatherRobot = cast(FeatherRobot, initialize_feather_system(config))
    notice(_TEST_START_MSG)

    torso_misses = [0]
    moved_torso = False
    camera_thread: Optional[FeatherThread[None]] = None
    camera_captured = [0]
    camera_flat = [0]
    try:
        if camera_hz is not None and camera_hz > 0:
            camera = robot.camera_service
            if camera is None:
                raise RuntimeError("Capturing images requires the camera. Do not pass --camera-hz none.")
            camera_thread = FeatherThread(
                step_target=_capture_qa_frame,
                args=(camera, camera_captured, camera_flat),
                name="qa_camera",
                operating_frequency=camera_hz,
            ).start()
        moves = _selected_moves(moving, only_torso, only_base, only_neck)
        moved_torso = "torso" in moves
        if moves:
            _move_during_test(robot, test_duration, moves, torso_misses)
        else:
            time.sleep(test_duration)
        if camera_thread is not None and camera_thread.raised_error():
            camera_thread.reraise_error()
    except KeyboardInterrupt:
        pass
    finally:
        if camera_thread is not None:
            camera_thread.terminate(block=True, timeout=2.0)
        robot.abort()

    flush_logs()
    logs = select_and_parse_logs(-1)
    print_report(
        logs,
        config,
        test_duration,
        torso_misses[0] if moved_torso else None,
        (camera_captured[0], camera_flat[0]) if camera_thread is not None else None,
    )
    logs.dump_all_events(_QA_LOG_PATH)


def _capture_qa_frame(camera: ZedCameraService, captured: list[int], flat: list[int]) -> None:
    """Grab one frame, count a flat image, and write the first frame to ``./qa_img.png``."""
    import cv2

    camera.capture_image()
    captured[0] += 1
    # A broken pipeline fills the frame with one color. Sampling is the camera service's check.
    if camera.detect_broken_pipeline(apply_fix=False):
        flat[0] += 1
    if captured[0] != 1:
        return
    image = camera.image
    if camera.config.color_space == CameraColorSpace.RGB:
        image = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
    if not cv2.imwrite(str(_QA_IMG_PATH), image):
        raise RuntimeError(f"Failed to write camera image to {_QA_IMG_PATH}")


def _optional_hz(value: str) -> Optional[float]:
    """Parse a loop rate. ``none`` or a rate <= 0 disables that system."""
    if value.lower() in {"none", "off"}:
        return None
    try:
        hz = float(value)
    except ValueError as exc:
        raise argparse.ArgumentTypeError(f"expected a number or 'none', got {value!r}") from exc
    if hz <= 0:
        return None
    return hz


def add_arguments(parser: argparse.ArgumentParser) -> None:
    """Attach high-speed comms arguments to a standalone parser or ``feathercli qa`` subparser."""
    parser.add_argument(
        "--config", default=None,
        help="Robot config file or directory. Defaults to the installed configs.",
    )
    parser.add_argument(
        "--duration", type=float, default=120.0,
        help="Seconds to collect traffic after initialization (default: 120).",
    )
    parser.add_argument(
        "--wheels-hz", type=_optional_hz, default=120.0,
        help="Navigation loop rate in Hz. 'none' or <= 0 disables navigation (default: 120).",
    )
    parser.add_argument(
        "--torso-hz", type=_optional_hz, default=60.0,
        help="Torso loop rate in Hz. 'none' or <= 0 disables the torso (default: 60).",
    )
    parser.add_argument(
        "--neck-hz", type=_optional_hz, default=120.0,
        help="Neck loop rate in Hz. 'none' or <= 0 disables the neck (default: 120).",
    )
    parser.add_argument(
        "--arms-hz", type=_optional_hz, default=120.0,
        help="Arm loop rate in Hz. 'none' or <= 0 disables the arms (default: 120).",
    )
    parser.add_argument(
        "--camera-hz", type=_optional_hz, default=30.0,
        help="Camera capture rate in Hz. 'none' or <= 0 disables the camera (default: 30).",
    )
    parser.add_argument(
        "--battery-hz", type=_optional_hz, default=5.0,
        help="Battery poll rate in Hz. 'none' or <= 0 disables the battery (default: 5).",
    )
    low, high = min(_TORSO_MOVE_RANGE_MM), max(_TORSO_MOVE_RANGE_MM)
    parser.add_argument(
        "--moving", action="store_true",
        help=(
            "Move the torso, base, and neck during the test. "
            f"Torso heights are between {low:g} and {high:g} mm."
        ),
    )
    parser.add_argument(
        "--only-torso", action="store_true",
        help="Move only the torso. Combine with --only-base and --only-neck to move several systems.",
    )
    parser.add_argument(
        "--only-base", action="store_true",
        help="Move only the base. Combine with --only-torso and --only-neck to move several systems.",
    )
    parser.add_argument(
        "--only-neck", action="store_true",
        help="Move only the neck. Combine with --only-torso and --only-base to move several systems.",
    )


def run_high_speed_comms(args: argparse.Namespace) -> int:
    """Run the high-speed comms test from parsed arguments (standalone or ``feathercli qa``)."""
    if args.duration <= 0:
        args._parser.error("--duration must be positive")
    main(
        config_or_path=args.config,
        test_duration=args.duration,
        wheels_hz=args.wheels_hz,
        torso_hz=args.torso_hz,
        neck_hz=args.neck_hz,
        arms_hz=args.arms_hz,
        camera_hz=args.camera_hz,
        battery_hz=args.battery_hz,
        moving=args.moving,
        only_torso=args.only_torso,
        only_base=args.only_base,
        only_neck=args.only_neck,
    )
    return 0


def _parse_args(argv: Optional[list[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Test high-speed communication with all devices.")
    add_arguments(parser)
    args = parser.parse_args(argv)
    args._parser = parser
    return args


if __name__ == "__main__":
    run_high_speed_comms(_parse_args())
