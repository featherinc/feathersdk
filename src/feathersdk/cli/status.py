"""``feathercli status``: read actuator and battery telemetry without starting the robot.

Finding and initialization are skipped, and the camera, data monitor, and odometry services are left off.
Each requested device is probed and read once. A device that does not answer is reported, and the command continues.
"""

import argparse

from feathersdk.cli import print_cli
from feathersdk.configs import PyDBaseModel, load_configs
from feathersdk.logging import LoggingConfig
from feathersdk.quill_defs.python_qdefs.ezmotion_qdef import EZMOTION_PARAMS
from feathersdk.quill_defs.python_qdefs.realhand_qdef import REALHAND_PARAMS
from feathersdk.quill_defs.python_qdefs.robstride_qdef import ROB_PARAMS, RobVersion
from feathersdk.quill_defs.python_qdefs.soc_qdef import SOC_PARAMS
from feathersdk.robot.actuators.actuator import ActuatorConfig
from feathersdk.robot.actuators.ezmotion import EZMotionMotor
from feathersdk.robot.actuators.realhand import RealHand, unpack_fingers
from feathersdk.robot.actuators.realhand.realhand import FINGER_NAMES
from feathersdk.robot.actuators.robstride import RobstrideMotor
from feathersdk.robot.comms.comms_manager import TeensyError
from feathersdk.robot.instance_lock import InstanceLockError
from feathersdk.robot.robot import FeatherRobot, FeatherRobotConfig
from feathersdk.utils.constants import get_robot_config_path
from feathersdk.utils.feathertypes import Any, List, Optional, Path, Set, Tuple


_Row = Tuple[str, str]

# Config fields that are whole subsystems. None means that subsystem was left out of this robot.
_SYSTEMS = (
    ("neck", "neck_system_config"),
    ("torso", "torso_system_config"),
    ("navigation", "navigation_system_config"),
    ("arms", "arms_system_config"),
    ("manipulation", "manipulation_system_config"),
    ("soc", "battery_service_config"),
)

_NOT_ENABLED = "not enabled in the configs, not probed"


def add_arguments(parser: argparse.ArgumentParser) -> None:
    """Attach status arguments to a ``feathercli`` subparser."""
    parser.add_argument(
        "-c", "--configs", type=str, default=None,
        help="Path to the configs to use. Defaults to the system configs.",
    )
    parser.add_argument(
        "--devices", type=str, default=None,
        help="Comma-separated actuator names, plus soc, to query. "
             "Default: every actuator in the configs, and the SOC when the battery service is enabled.",
    )
    parser.add_argument(
        "--camera", action="store_true",
        help="Try to open the configured camera and report whether it started.",
    )


def run_status(args: argparse.Namespace) -> int:
    """Load configs, poll the requested devices, and print their status. Returns a process exit code."""
    devices = _parse_devices(args.devices)
    if devices is not None and not devices:
        print_cli("ERROR: --devices did not list any devices.")
        return 1

    try:
        loaded = _load_config(args.configs)
    except Exception as exc:
        print_cli(f"ERROR: could not load configs: {exc}")
        return 1

    names = _actuator_names(loaded)
    if devices is None:
        for label, field in _SYSTEMS:
            if getattr(loaded, field) is None:
                print_cli(f"{label}: {_NOT_ENABLED}")

    query_soc = loaded.battery_service_config is not None and (devices is None or "soc" in devices)
    open_camera = bool(args.camera and loaded.camera_service_config is not None)
    named = set(names)
    have_motor = bool(names) if devices is None else any(name in named for name in devices)
    if not (have_motor or query_soc or open_camera):
        _print_offline(loaded, named, devices, args.camera)
        return 0

    try:
        robot = FeatherRobot(_status_config(loaded, query_soc))
    except InstanceLockError as exc:
        print_cli(f"ERROR: {exc}")
        return 1
    except Exception as exc:
        print_cli(f"could not talk to the motors/soc: {exc}")
        _print_offline(loaded, named, devices, args.camera, exc)
        return 0

    try:
        _report(robot, loaded, devices, args.camera)
    finally:
        robot.abort()
    return 0


def _parse_devices(raw: Optional[str]) -> Optional[List[str]]:
    """``None`` queries everything. Otherwise a de-duplicated list of names, in the order given."""
    if raw is None:
        return None
    seen: Set[str] = set()
    names = []
    for part in raw.split(","):
        name = part.strip()
        if name and name not in seen:
            seen.add(name)
            names.append(name)
    return names


def _load_config(config_path: Optional[str]) -> FeatherRobotConfig:
    """Load the robot config from ``config_path`` or the installed system config."""
    path = Path(config_path) if config_path else get_robot_config_path()
    loaded = load_configs(path)
    if not isinstance(loaded, FeatherRobotConfig):
        raise TypeError(f"{path} did not export a FeatherRobotConfig, got {type(loaded).__name__}")
    return loaded


def _status_config(loaded: FeatherRobotConfig, query_soc: bool) -> FeatherRobotConfig:
    """Copy ``loaded`` so startup is comms plus the actuators we are about to read.

    Camera, data monitor, and odometry stay off. Enable, calibration, and default parameter writes stay off.
    The battery service is included only when SOC will be read, and its polling thread is not started.
    """
    battery = loaded.battery_service_config if query_soc else None
    return loaded.model_copy(update={
        "skip_find_actuators": True,
        "skip_initialization": True,
        "set_atexit_handler": False,
        "set_signal_handlers": False,
        "kill_on_failed_abort": False,
        "data_monitor_service_config": None,
        "camera_service_config": None,
        "odometry_service_config": None,
        "battery_service_config": battery,
        "logging_config": LoggingConfig(disable_file_logging=True, disable_console_logging=True),
    })


def _actuator_names(config: FeatherRobotConfig) -> List[str]:
    """Actuator ``config.name`` values, in the order they appear in the robot config."""
    names: List[str] = []
    seen: Set[int] = set()

    def walk(obj: Any) -> None:
        if isinstance(obj, ActuatorConfig):
            names.append(obj.name)
            return
        if obj is None or isinstance(obj, (str, bytes, int, float, bool, Path)):
            return
        if id(obj) in seen:
            return
        seen.add(id(obj))
        if isinstance(obj, PyDBaseModel):
            for field in type(obj).model_fields:
                walk(getattr(obj, field))
        elif isinstance(obj, (list, tuple)):
            for item in obj:
                walk(item)

    walk(config)
    return names


def _print_offline(
    loaded: FeatherRobotConfig, names: Set[str], devices: Optional[List[str]], camera: bool,
    error: Optional[BaseException] = None,
) -> None:
    """Report names and the camera when we never got a robot to talk to."""
    if devices is not None:
        for name in devices:
            if name == "soc" and loaded.battery_service_config is None:
                print_cli(f"soc: {_NOT_ENABLED}")
            elif name != "soc" and name not in names:
                print_cli(f"{name}: unknown device")
    if not camera:
        return
    if loaded.camera_service_config is None:
        print_cli(f"camera: {_NOT_ENABLED}")
    elif error is not None:
        print_cli(f"camera: could not start ({error})")


def _report(robot: FeatherRobot, loaded: FeatherRobotConfig, devices: Optional[List[str]], camera: bool) -> None:
    """Probe and print each requested device. Each actuator is probed on its own."""
    order = list(robot.actuators_by_name) if devices is None else devices
    if devices is None and loaded.battery_service_config is not None:
        order.append("soc")

    for name in order:
        if name == "soc":
            _print_soc(robot, loaded)
            continue
        actuator = robot.actuators_by_name.get(name)
        if actuator is None:
            print_cli(f"{name}: unknown device")
            continue
        _probe(actuator)
        try:
            rows = _read_actuator(actuator) if actuator.config.has_endpoint() else None
        except Exception:
            rows = None
        if rows:
            _print_rows(name, rows)
        else:
            print_cli(f"{name}: could not talk to motor")

    if camera:
        _print_camera(robot, loaded)


def _probe(actuator: Any) -> None:
    """Find the CAN bus this actuator answers on. A miss leaves it with no endpoint."""
    for endpoint in range(actuator.comms.num_can_endpoints):
        try:
            if actuator._probe_endpoint(endpoint):
                return
        except Exception:
            actuator.config.clear_endpoint()


def _print_rows(name: str, rows: List[_Row]) -> None:
    print_cli(f"{name}:")
    for key, value in rows:
        print_cli(f"  {key}: {value}")


def _read_actuator(actuator: Any) -> Optional[List[_Row]]:
    """Read one actuator's status fields. None when it does not answer."""
    if isinstance(actuator, RobstrideMotor):
        return _read_robstride(actuator)
    if isinstance(actuator, EZMotionMotor):
        return _read_ezmotion(actuator)
    if isinstance(actuator, RealHand):
        return _read_realhand(actuator)
    return None


def _read_robstride(motor: RobstrideMotor) -> Optional[List[_Row]]:
    device_id = motor.read_device_id(block=True)
    firmware = motor.read_firmware_version(block=True)
    if device_id is None or firmware is None:
        return None
    # Position, torque, velocity, and temperature share one feedback frame.
    motor.trigger_feedback_frame(block=True)
    version_name = _rob_version_name(firmware)
    position = float(motor.telemetry[ROB_PARAMS.FB_POSITION, -1])
    torque = float(motor.telemetry[ROB_PARAMS.FB_TORQUE, -1])
    velocity = float(motor.telemetry[ROB_PARAMS.FB_VELOCITY, -1])
    temp = float(motor.telemetry[ROB_PARAMS.FB_TEMP, -1])
    return [
        ("device id", hex(int(device_id))),
        ("version", version_name),
        ("firmware version", firmware),
        ("position", f"{position:.4f} rad"),
        ("torque", f"{torque:.4f} Nm"),
        ("velocity", f"{velocity:.4f} rad/s"),
        ("temp", f"{temp:.1f} C"),
    ]


def _rob_version_name(firmware: str) -> str:
    """``RS02`` from a firmware string ``major.version.minor.micro``."""
    parts = firmware.split(".")
    if len(parts) < 2:
        return "unknown"
    try:
        return RobVersion(int(parts[1])).name
    except ValueError:
        return parts[1]


def _ez_firmware(version: int) -> str:
    """``0x1049`` prints as ``10.49``. The low byte is hex digits, not a decimal number."""
    return f"{(version >> 8) & 0xFF:X}.{(version & 0xFF):02X}"


def _read_ezmotion(motor: EZMotionMotor) -> Optional[List[_Row]]:
    params = (
        EZMOTION_PARAMS.SERIAL_NUMBER, EZMOTION_PARAMS.FIRMWARE_VERSION, EZMOTION_PARAMS.ENCODER_PART_NUMBER,
        EZMOTION_PARAMS.POSITION, EZMOTION_PARAMS.TORQUE, EZMOTION_PARAMS.VELOCITY, EZMOTION_PARAMS.TEMPERATURE,
    )
    got = [motor.read_param(param) for param in params]
    if any(value is None for value in got):
        return None
    serial, firmware, encoder, position, torque, velocity, temp = (int(value) for value in got if value is not None)
    return [
        ("device id", str(serial)),
        ("firmware version", _ez_firmware(firmware)),
        ("encoder part number", f"0x{encoder:04X}"),
        ("position", f"{position} counts"),
        ("torque", f"{torque} per-mil"),
        ("velocity", f"{velocity} counts/s"),
        ("temp", f"{temp} C"),
    ]


def _fingers(packed: int, percent: bool = False) -> str:
    parts = []
    for name, value in zip(FINGER_NAMES, unpack_fingers(int(packed))):
        parts.append(f"{name}={value / 255.0 * 100:.0f}%" if percent else f"{name}={value}")
    return " ".join(parts)


def _read_realhand(hand: RealHand) -> Optional[List[_Row]]:
    position = hand.read_param(REALHAND_PARAMS.POSITION, block=True)
    torque = hand.read_param(REALHAND_PARAMS.TORQUE_LIMIT, block=True)
    temp = hand.read_param(REALHAND_PARAMS.TEMPERATURE, block=True)
    if position is None or torque is None or temp is None:
        return None
    speed = REALHAND_PARAMS.SPEED
    if speed.available_on[int(hand.config.version)]:
        packed = hand.read_param(speed, block=True)
        velocity = None if packed is None else _fingers(packed)
    else:
        velocity = "n/a"
    if velocity is None:
        return None
    return [
        ("position", _fingers(position, percent=True)),
        ("torque", _fingers(torque)),
        ("velocity", velocity),
        ("temp", _fingers(temp)),
    ]


def _print_soc(robot: FeatherRobot, loaded: FeatherRobotConfig) -> None:
    if loaded.battery_service_config is None or robot.battery_service is None:
        print_cli(f"soc: {_NOT_ENABLED}")
        return
    try:
        rows = _read_soc(robot)
    except Exception:
        rows = None
    if rows:
        _print_rows("soc", rows)
    else:
        print_cli("soc: could not talk to soc")


def _read_soc(robot: FeatherRobot) -> Optional[List[_Row]]:
    """Read SOC, voltage, and both capacities from the first bus that answers. Does not start the battery thread.

    BQ34Z100 reports state of charge in percent, voltage in millivolts, and capacity in milliamp-hours.
    """
    battery = robot.battery_service
    if battery is None or robot.comms_manager is None:
        return None
    params = (
        SOC_PARAMS.BQ_STATE_OF_CHARGE, SOC_PARAMS.BQ_VOLTAGE,
        SOC_PARAMS.BQ_REMAINING_CAPACITY, SOC_PARAMS.BQ_FULL_CHARGE_CAPACITY,
    )
    for endpoint in range(robot.comms_manager.num_can_endpoints):
        battery.bus = endpoint
        try:
            values = []
            for param in params:
                battery.read_param(param)
                values.append(int(battery.telemetry[param, -1]))
        except (TimeoutError, TeensyError, OSError, RuntimeError):
            continue
        battery.bus = None
        percent, voltage_mv, remaining, full = values
        return [
            ("soc", f"{percent}%"),
            ("voltage", f"{voltage_mv / 1000.0:.3f} V"),
            ("remaining capacity", f"{remaining} mAh"),
            ("full-charge capacity", f"{full} mAh"),
        ]
    battery.bus = None
    return None


def _print_camera(robot: FeatherRobot, loaded: FeatherRobotConfig) -> None:
    config = loaded.camera_service_config
    if config is None:
        print_cli(f"camera: {_NOT_ENABLED}")
        return
    try:
        from feathersdk.robot.services.camera_service import ZedCameraService
        camera = ZedCameraService(config, robot)
    except Exception as exc:
        print_cli(f"camera: could not start ({exc})")
        return
    # Register it so robot.abort() closes the camera.
    robot.camera_service = camera
    robot.modules[camera.config.module_name] = camera
    print_cli("camera: started")
