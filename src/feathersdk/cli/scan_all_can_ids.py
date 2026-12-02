#!/usr/bin/env python3
"""
Scan Teensy CAN buses for Robstride, EZMotion, RealHand, Damiao and TCHL motors, and for the SOC board.

Every id in ``[0, MAX_NUM_ACTUATORS)`` is initialized on the Teensy, then each bus is probed with a
non-blocking read. A motor is present when that parameter's telemetry timestamp moves.
Pass ``--ids`` to scan only those ids instead of the full range. RealHand ids start at 1.
The SOC board is one device per bus: a read of its INA manufacturer id that updates telemetry.
Damiao motors (the I2RT grippers) are probed by reading their ESC_ID register. They are only found if their MASTER_ID
is their id + DAMIAO_MASTER_ID_OFFSET, which is how the Teensy routes their replies; ids start at 1.
TCHL motors are probed by reading FIRMWARE_VERSION. Id 0 is the control frame's broadcast address, so it is not a
motor, and a reply only counts when the firmware recorded it on the bus being probed.
"""

import argparse
import sys
import time
import multiprocessing as mp

from feathersdk.logging import LoggingConfig
from feathersdk.configs import load_configs
from feathersdk.quill_defs.python_qdefs.teensy_commands_qdef import MAX_NUM_ACTUATORS
from feathersdk.quill_defs.python_qdefs.robstride_qdef import ROB_PARAMS
from feathersdk.quill_defs.python_qdefs.ezmotion_qdef import EZMOTION_PARAMS
from feathersdk.quill_defs.python_qdefs.realhand_qdef import REALHAND_PARAMS
from feathersdk.quill_defs.python_qdefs.damiao_qdef import DAMIAO_PARAMS
from feathersdk.quill_defs.python_qdefs.tchl_qdef import TCHL_MAX_CAN_ID, TCHL_MIN_CAN_ID, TCHL_PARAMS
from feathersdk.quill_defs.python_qdefs.soc_bridge_qdef import SOCBRIDGE_CAN_ID
from feathersdk.quill_defs.python_qdefs.soc_qdef import SOC_PARAMS
from feathersdk.robot.comms.comms_manager import TeensyError
from feathersdk.robot.robot import FeatherRobot, FeatherRobotConfig
from feathersdk.utils.feathertypes import Optional, List, Path, Sequence, Tuple, Union, Set, ensure
from feathersdk.robot.actuators.robstride import RobstrideMotorConfig, RobstrideMotor
from feathersdk.robot.actuators.ezmotion import EZMotionMotorConfig, EZMotionMotor
from feathersdk.robot.actuators.realhand import RealHand, RealHandConfig
from feathersdk.robot.actuators.damiao import DamiaoMotor, DamiaoMotorConfig
from feathersdk.robot.actuators.tchl import TCHLMotor, TCHLMotorConfig
from feathersdk.robot.services.battery_service import BatteryServiceConfig
from feathersdk.utils.constants import get_robot_config_path
from feathersdk.configs.configurable import PyDField
from feathersdk.robot.actuator_systems import ActuatorSystemConfig, ActuatorSystem
from feathersdk.cli import print_cli


def _bus_index(name: str, num_buses: int) -> int:
    """Parse ``canN`` / ``vcanN`` as a Teensy bus index and check it is connected."""
    raw = name.lower()
    if raw.startswith("vcan"):
        raw = raw[len("vcan"):]
    elif raw.startswith("can"):
        raw = raw[len("can"):]
    try:
        bus = int(raw)
    except ValueError as exc:
        raise ValueError(
            f"Cannot parse {name!r} as a Teensy CAN bus. Use names like can0, can1 "
            f"(bus index, not a host SocketCAN device)."
        ) from exc
    if bus < 0 or bus >= num_buses:
        raise ValueError(f"CAN bus {bus} from {name!r} is outside the Teensy's buses 0..{num_buses - 1}")
    return bus


class CustomRobstrideActuatorSystemConfig(ActuatorSystemConfig):
    module_name: str = PyDField(default="custom_robstride_actuator_system")
    actuators: List[RobstrideMotorConfig] = PyDField(default_factory=list)


class CustomRobstrideActuatorSystem(ActuatorSystem[CustomRobstrideActuatorSystemConfig, RobstrideMotor]):
    def __init__(self, config: CustomRobstrideActuatorSystemConfig, robot: FeatherRobot):
        super().__init__(config, robot)
        self.actuators = [RobstrideMotor(motor_config, self) for motor_config in config.actuators]

    def _initialize(self, load_calibration: Optional[bool] = None) -> None:
        pass

    def recalibrate(self, load_calibration: Optional[bool] = None) -> None:
        pass


class CustomEZMotionActuatorSystemConfig(ActuatorSystemConfig):
    module_name: str = PyDField(default="custom_ezmotion_actuator_system")
    actuators: List[EZMotionMotorConfig] = PyDField(default_factory=list)

class CustomEZMotionActuatorSystem(ActuatorSystem[CustomEZMotionActuatorSystemConfig, EZMotionMotor]):
    def __init__(self, config: CustomEZMotionActuatorSystemConfig, robot: FeatherRobot):
        super().__init__(config, robot)
        self.actuators = [EZMotionMotor(motor_config, self) for motor_config in config.actuators]

    def _initialize(self, load_calibration: Optional[bool] = None) -> None:
        pass

    def recalibrate(self, load_calibration: Optional[bool] = None) -> None:
        pass


class CustomRealHandActuatorSystemConfig(ActuatorSystemConfig):
    module_name: str = PyDField(default="custom_realhand_actuator_system")
    actuators: List[RealHandConfig] = PyDField(default_factory=list)

class CustomRealHandActuatorSystem(ActuatorSystem[CustomRealHandActuatorSystemConfig, RealHand]):
    def __init__(self, config: CustomRealHandActuatorSystemConfig, robot: FeatherRobot):
        super().__init__(config, robot)
        self.actuators = [RealHand(motor_config, self) for motor_config in config.actuators]

    def _initialize(self, load_calibration: Optional[bool] = None) -> None:
        pass

    def recalibrate(self, load_calibration: Optional[bool] = None) -> None:
        pass


class CustomDamiaoActuatorSystemConfig(ActuatorSystemConfig):
    module_name: str = PyDField(default="custom_damiao_actuator_system")
    actuators: List[DamiaoMotorConfig] = PyDField(default_factory=list)

class CustomDamiaoActuatorSystem(ActuatorSystem[CustomDamiaoActuatorSystemConfig, DamiaoMotor[DamiaoMotorConfig]]):
    def __init__(self, config: CustomDamiaoActuatorSystemConfig, robot: FeatherRobot):
        super().__init__(config, robot)
        self.actuators = [DamiaoMotor(motor_config, self) for motor_config in config.actuators]

    def _initialize(self, load_calibration: Optional[bool] = None) -> None:
        pass

    def recalibrate(self, load_calibration: Optional[bool] = None) -> None:
        pass


class CustomTCHLActuatorSystemConfig(ActuatorSystemConfig):
    module_name: str = PyDField(default="custom_tchl_actuator_system")
    actuators: List[TCHLMotorConfig] = PyDField(default_factory=list)

class CustomTCHLActuatorSystem(ActuatorSystem[CustomTCHLActuatorSystemConfig, TCHLMotor]):
    def __init__(self, config: CustomTCHLActuatorSystemConfig, robot: FeatherRobot):
        super().__init__(config, robot)
        self.actuators = [TCHLMotor(motor_config, self) for motor_config in config.actuators]

    def _initialize(self, load_calibration: Optional[bool] = None) -> None:
        pass

    def recalibrate(self, load_calibration: Optional[bool] = None) -> None:
        pass


_ScanMotor = Union[RobstrideMotor, EZMotionMotor, RealHand, DamiaoMotor[DamiaoMotorConfig], TCHLMotor]
SCANNABLE_MOTOR_TYPES = ["robstride", "ezmotion", "realhand", "damiao", "tchl", "soc"]


def _scan_timestamp(motor: _ScanMotor) -> float:
    """Timestamp of the parameter this scan watches for a reply."""
    if isinstance(motor, RobstrideMotor):
        return motor.telemetry.get_latest_timestamp(ROB_PARAMS.LIMIT_TORQUE, default=0.0)
    if isinstance(motor, EZMotionMotor):
        return motor.telemetry.get_latest_timestamp(EZMOTION_PARAMS.POSITION, default=0.0)
    if isinstance(motor, DamiaoMotor):
        return motor.telemetry.get_latest_timestamp(DAMIAO_PARAMS.ESC_ID, default=0.0)
    if isinstance(motor, TCHLMotor):
        return motor.telemetry.get_latest_timestamp(TCHL_PARAMS.FIRMWARE_VERSION, default=0.0)
    return motor.telemetry.get_latest_timestamp(REALHAND_PARAMS.POSITION, default=0.0)


def _scan_read(motor: _ScanMotor) -> None:
    """Send the non-blocking read this scan uses to provoke a reply."""
    if isinstance(motor, RobstrideMotor):
        motor.read_param(ROB_PARAMS.LIMIT_TORQUE, block=False)
    elif isinstance(motor, EZMotionMotor):
        motor.read_param(EZMOTION_PARAMS.POSITION, block=False)
    elif isinstance(motor, DamiaoMotor):
        motor.read_param(DAMIAO_PARAMS.ESC_ID, block=False)
    elif isinstance(motor, TCHLMotor):
        motor.read_param(TCHL_PARAMS.FIRMWARE_VERSION, block=False)
    else:
        motor.read_param(REALHAND_PARAMS.POSITION, block=False)


def create_custom_robot(motor_type: str, motor_ids: List[int], config_path: Optional[str] = None) -> FeatherRobot:
    """Create a custom robot with the given motor types."""
    # One slot per id. Keep host and Teensy telemetry rings tiny; the scan only needs the latest sample.
    sys_conf: Optional[ActuatorSystemConfig]
    if motor_type == "robstride":
        sys_conf = CustomRobstrideActuatorSystemConfig(actuators=[
            RobstrideMotorConfig._test_default(name=f"rob{i}", id=i, telemetry_size=1, teensy_telemetry_max_size=5)
            for i in motor_ids
        ])
    elif motor_type == "ezmotion":
        sys_conf = CustomEZMotionActuatorSystemConfig(actuators=[
            EZMotionMotorConfig._test_default(name=f"ez{i}", id=i, telemetry_size=1, teensy_telemetry_max_size=5)
            for i in motor_ids
        ])
    elif motor_type == "realhand":
        # A hand id is the CAN arbitration id, so 0 is not a valid slot.
        hand_ids = [i for i in motor_ids if 0x01 <= i <= MAX_NUM_ACTUATORS - 1]
        if not hand_ids:
            raise ValueError(f"RealHand ids must be in [1, {MAX_NUM_ACTUATORS - 1}]")
        sys_conf = CustomRealHandActuatorSystemConfig(actuators=[
            RealHandConfig._test_default(name=f"hand{i}", id=i, teensy_telemetry_max_size=5)
            for i in hand_ids
        ])
    elif motor_type == "damiao":
        # A Damiao motor replies on id + DAMIAO_MASTER_ID_OFFSET, and id 0 is not a valid ESC_ID.
        dm_ids = [i for i in motor_ids if 0x01 <= i <= MAX_NUM_ACTUATORS - 1]
        if not dm_ids:
            raise ValueError(f"Damiao ids must be in [1, {MAX_NUM_ACTUATORS - 1}]")
        sys_conf = CustomDamiaoActuatorSystemConfig(actuators=[
            DamiaoMotorConfig._test_default(name=f"dm{i}", id=i, teensy_telemetry_max_size=5) for i in dm_ids
        ])
    elif motor_type == "tchl":
        # Id 0 is the control frame's broadcast address, so it cannot be a motor.
        tchl_ids = [i for i in motor_ids if TCHL_MIN_CAN_ID <= i <= TCHL_MAX_CAN_ID]
        if not tchl_ids:
            raise ValueError(f"TCHL ids must be in [{TCHL_MIN_CAN_ID}, {TCHL_MAX_CAN_ID}]")
        sys_conf = CustomTCHLActuatorSystemConfig(actuators=[
            TCHLMotorConfig._test_default(name=f"tchl{i}", id=i, teensy_telemetry_max_size=5) for i in tchl_ids
        ])
    elif motor_type == "soc":
        sys_conf = None
    else:
        raise ValueError(f"Invalid motor type: {motor_type}")

    config = load_configs(Path(config_path) if config_path else get_robot_config_path())
    assert isinstance(config, FeatherRobotConfig)
    return FeatherRobot(FeatherRobotConfig(
        version=config.version,
        skip_find_actuators=True,
        logging_config=LoggingConfig(disable_file_logging=True, disable_console_logging=True),
        comms_manager_config=config.comms_manager_config,
        custom_actuator_system_configs=[sys_conf] if sys_conf is not None else [],
        battery_service_config=BatteryServiceConfig() if motor_type == "soc" else None,
    ))


_ScanResult = Tuple[List[Tuple[str, int, int]], List[int]]


def _probe_soc(robot: FeatherRobot, buses: List[int], attempts: int) -> List[Tuple[str, int, int]]:
    """Read the INA manufacturer id on each bus. A reply means the SOC board is there."""
    battery = ensure(robot.battery_service)
    found: List[Tuple[str, int, int]] = []
    for bus in buses:
        battery.bus = bus
        for _attempt in range(attempts):
            try:
                battery.read_param(SOC_PARAMS.INA_MANUFACTURER_ID)
            except TeensyError as exc:
                if "Failed to send CAN message" not in str(exc):
                    raise
                print_cli(f"CAN bus {bus} is not taking frames ({exc}). Skipping it.")
                break
            except TimeoutError:
                continue
            found.append(("soc", bus, SOCBRIDGE_CAN_ID))
            break
    return found


def _mp_scan(
    motor_type: str,
    ifaces: List[str],
    delay: float,
    wait_time: float,
    config_path: Optional[str],
    attempts: int,
    ids: List[int],
    result_q: 'mp.Queue[_ScanResult]',
) -> None:
    """Scan for motors of the given type on all buses."""
    robot: Optional[FeatherRobot] = None
    try:
        robot = create_custom_robot(motor_type, ids, config_path)
        num_buses = ensure(robot.comms_manager).num_can_endpoints
        iface_names = ifaces if ifaces else [f"can{i}" for i in range(num_buses)]
        buses = [_bus_index(name, num_buses) for name in iface_names]

        found: Set[Tuple[str, int, int]] = set()  # (motor_type, bus, id)

        if motor_type not in SCANNABLE_MOTOR_TYPES:
            raise ValueError(f"Invalid motor type: {motor_type}")

        if motor_type == "soc":
            result_q.put((_probe_soc(robot, buses, attempts), buses))
            return

        system = robot.custom_actuator_systems[0]
        assert isinstance(system, (
            CustomRobstrideActuatorSystem, CustomEZMotionActuatorSystem, CustomRealHandActuatorSystem,
            CustomDamiaoActuatorSystem, CustomTCHLActuatorSystem,
        ))

        for bus in buses:
            for _attempt in range(attempts):
                for motor in system.actuators:
                    motor.config.set_endpoint(bus)
                start_times = [_scan_timestamp(m) for m in system.actuators]

                # EZMotion waits for the Teensy ack. A bus with no wire fills its TX mailboxes and the
                # next write comes back as an error, which would kill the scan. Robstride does not wait,
                # so the same failure is only logged. Skip the rest of an unwired bus and keep going.
                tx_failed = False
                for motor in system.actuators:
                    try:
                        _scan_read(motor)
                    except TeensyError as exc:
                        if "Failed to send CAN message" not in str(exc):
                            raise
                        print_cli(f"CAN bus {bus} is not taking frames ({exc}). Skipping it.")
                        tx_failed = True
                        break
                    time.sleep(delay)

                if tx_failed:
                    break

                time.sleep(wait_time)

                motors: Sequence[_ScanMotor] = system.actuators
                for i, motor in enumerate(motors):
                    if _scan_timestamp(motor) <= start_times[i]:
                        continue
                    # A TCHL reply carries the bus it arrived on. A late reply from the previous bus must not be
                    # counted here.
                    if isinstance(motor, TCHLMotor) \
                            and int(motor.telemetry.get_latest_value(TCHL_PARAMS.BUS, default=-1)) != bus:
                        continue
                    found.add((motor_type, bus, motor.config.id))

        result_q.put((list(found), buses))
    finally:
        # skip_find_actuators returns before FeatherRobot registers its exit handlers.
        if robot is not None:
            robot.abort()


def scan_the_can(
    motor_types: List[str],
    ifaces: List[str],
    delay: float,
    wait_time: float,
    config_path: Optional[str],
    attempts: int = 1,
    ids: Optional[List[int]] = None,
) -> Tuple[List[Tuple[str, int, int]], List[int]]:
    """Scan the CAN buses for the given motor types.

    Args:
        motor_type: The type of motor to scan for.
        ifaces: The CAN interfaces to scan on.
        delay: The delay between sending commands to the motors.
        wait_time: The time to wait for replies after a burst of commands.
        attempts: The number of attempts to make to find the motor.
        ids: Motor ids to probe. ``None`` scans every id in ``[0, MAX_NUM_ACTUATORS)``.

    Returns:
        A Tuple of (`found`, `buses`). `found` is a list of tuples of (`motor_type`, `bus`, `id`), and `buses` is a 
            list of all bus indices that were scanned.
    """
    found: List[Tuple[str, int, int]] = []
    buses: List[int] = []
    ctx = mp.get_context("spawn")
    
    scan_ids = list(range(MAX_NUM_ACTUATORS))
    if ids is not None:
        if len(ids) == 0:
            raise ValueError("Passed an empty list of ids")
        for id_val in ids:
            if id_val < 0 or id_val >= MAX_NUM_ACTUATORS:
                raise ValueError(f"Motor id {id_val} is outside range [0, {MAX_NUM_ACTUATORS - 1}]")
        scan_ids = ids

    for motor_type in motor_types:
        result_q: mp.Queue[_ScanResult] = ctx.Queue()
        mp_args = (motor_type, ifaces, delay, wait_time, config_path, attempts, scan_ids, result_q)
        proc = ctx.Process(target=_mp_scan, args=mp_args)
        proc.start()
        proc.join()

        if proc.exitcode != 0:
            raise RuntimeError(f"{motor_type} scan process exited with code {proc.exitcode}")
        
        scan_found, scan_buses = result_q.get()
        found.extend(scan_found)
        buses.extend(bus for bus in scan_buses if bus not in buses)
    
    buses.sort()
    found.sort(key=lambda x: (x[1], x[2]))
    return found, buses


def run_scancan(args: argparse.Namespace) -> int:
    """Run a scan from already-parsed arguments (standalone or ``feathercli scancan``)."""
    if args.only_robstride:
        motor_types = ["robstride"]
    elif args.only_ezmotion:
        motor_types = ["ezmotion"]
    elif args.only_realhand:
        motor_types = ["realhand"]
    elif args.only_damiao:
        motor_types = ["damiao"]
    elif args.only_tchl:
        motor_types = ["tchl"]
    elif args.only_soc:
        motor_types = ["soc"]
    else:
        motor_types = SCANNABLE_MOTOR_TYPES
    
    if args.ids is None:
        print_cli(f"Scanning for motor types: {motor_types}")
    else:
        print_cli(f"Scanning for motor types: {motor_types} on ids: {args.ids}")

    found, buses = scan_the_can(
        motor_types, args.ifaces, args.delay, args.wait, args.configs, args.attempts, args.ids,
    )

    mt_size = max((len(f[0]) for f in found), default=0)
    print_str = "\n\n"

    for bus in buses:
        print_str += f"CAN Bus {bus}:\n"
        print_str += "-" * (mt_size + 14) + "\n"
        hits = [(motor_type, can_id) for motor_type, bus_idx, can_id in found if bus_idx == bus]
        if len(hits) == 0:
            print_str += "  No motors found\n\n"
            continue
        for motor_type, can_id in hits:
            print_str += f"  {motor_type.rjust(mt_size)}  {str(can_id).rjust(3)} (0x{can_id:02X})\n"
        print_str += "\n"

    print_cli(print_str[:-1])

    return 0


def _parse_ids(value: str) -> List[int]:
    """Parse ``--ids`` as a comma-separated list of decimal or hex motor ids."""
    try:
        return [int(part.strip(), 0) for part in value.split(",")]
    except Exception as e:
        raise argparse.ArgumentTypeError(f"Invalid --ids {value!r}. Expected a comma-separated list of values") from e


def add_arguments(parser: argparse.ArgumentParser) -> None:
    """Attach scancan arguments to a standalone parser or ``feathercli`` subparser."""
    parser.add_argument(
        "ifaces",
        nargs="*",
        metavar="IFACE",
        help="Teensy CAN bus names, e.g. can0 can1. The number is the bus index reported by the Teensy. "
             "Default: every bus the Teensy has.",
    )
    parser.add_argument(
        "-c", "--configs",
        type=str,
        default=None,
        help="Path to the robot config. Defaults to the system robot config.",
    )
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument(
        "--only-robstride",
        action="store_true",
        help="Scan Robstride motors only (LIMIT_TORQUE read).",
    )
    mode.add_argument(
        "--only-ezmotion",
        action="store_true",
        help="Scan EZMotion motors only (POSITION read).",
    )
    mode.add_argument(
        "--only-realhand",
        action="store_true",
        help="Scan RealHand motors only (POSITION read).",
    )
    mode.add_argument(
        "--only-damiao",
        action="store_true",
        help="Scan Damiao motors (I2RT grippers) only (ESC_ID register read).",
    )
    mode.add_argument(
        "--only-tchl",
        action="store_true",
        help="Scan TCHL motors only (FIRMWARE_VERSION register read).",
    )
    mode.add_argument(
        "--only-soc",
        action="store_true",
        help="Scan for the SOC board only (INA manufacturer id read).",
    )
    parser.add_argument(
        "--delay",
        type=float,
        default=0.002,
        help="Seconds to wait between TX frames (default: 0.002)",
    )
    parser.add_argument(
        "--wait",
        type=float,
        default=0.05,
        help="Seconds to wait for replies after a probe burst (default: 0.05)",
    )
    parser.add_argument(
        "--attempts",
        type=int,
        default=1,
        help="Number of attempts to make to find motors on a bus (default: 1)",
    )
    parser.add_argument(
        "--ids",
        type=_parse_ids,
        default=None,
        help="Comma-separated motor ids to scan, decimal or hex (for example --ids=1,4,0x43). "
             "Default: every id in [0, MAX_NUM_ACTUATORS).",
    )


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Scan Teensy CAN buses for Robstride, EZMotion, RealHand, Damiao and TCHL motors, and the SOC "
                    "board.",
    )
    add_arguments(parser)
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    return run_scancan(parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
