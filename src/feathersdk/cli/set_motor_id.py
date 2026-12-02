"""Change a Robstride or Damiao (I2RT gripper) motor's CAN id."""

import argparse
import sys
import time

from feathersdk.cli import print_cli
from feathersdk.cli.scan_all_can_ids import create_custom_robot, scan_the_can
from feathersdk.quill_defs.python_qdefs.teensy_commands_qdef import MAX_NUM_ACTUATORS
from feathersdk.robot.actuators.robstride import RobstrideMotor, ROB_PARAMS
from feathersdk.robot.actuators.damiao import DAMIAO_MASTER_ID_OFFSET, DAMIAO_PARAMS, DamiaoMotor
from feathersdk.robot.robot import FeatherRobot
from feathersdk.utils.feathertypes import List, Optional


_MOTOR_TYPE_NAMES = {"robstride": "Robstride", "damiao": "Damiao"}
"""`--type` value -> name used in messages."""


def _check_damiao_id(name: str, value: int) -> None:
    """Damiao ids start at 1, and the reply id (id + `DAMIAO_MASTER_ID_OFFSET`) must stay in the range the Teensy routes."""
    if not 1 <= value <= MAX_NUM_ACTUATORS - 1:
        raise ValueError(f"Damiao {name} {value} is outside range [1, {MAX_NUM_ACTUATORS - 1}]")


def run_set_motor_id(args: argparse.Namespace) -> int:
    """Set a motor's id from already-parsed arguments (standalone or ``feathercli set-motor-id``).

    Without `--type`, both motor types are scanned and the type that answers at `old_id` is used.
    """
    old_id = args.old_id
    new_id = args.new_id
    forced_type: Optional[str] = getattr(args, "type", None)
    if old_id == new_id:
        raise ValueError(f"old_id and new_id are both {old_id}")
    if forced_type == "damiao":
        _check_damiao_id("old_id", old_id)
        _check_damiao_id("new_id", new_id)

    if forced_type is not None:
        scan_types = [forced_type]
    else:
        # Damiao ids start at 1, so an old id of 0 can only be a Robstride motor.
        scan_types = ["robstride", "damiao"] if old_id >= 1 else ["robstride"]
    type_names = " / ".join(_MOTOR_TYPE_NAMES[t] for t in scan_types)

    ifaces = [args.iface] if args.iface else []
    where = f" on {args.iface}" if args.iface else ""
    print_cli(
        f"Scanning for {type_names} ids {old_id} (0x{old_id:02X}) and {new_id} (0x{new_id:02X}){where}...",
        flush=True,
    )

    found, _ = scan_the_can(scan_types, ifaces, 0.002, 0.150, args.configs, 1, [old_id, new_id])

    old_hits = [(motor_type, bus) for motor_type, bus, can_id in found if can_id == old_id]
    if not old_hits:
        print_cli(f"No {type_names} motor with id {old_id} (0x{old_id:02X}) found")
        if "damiao" in scan_types:
            print_cli(f"Damiao motors are only found if their MASTER_ID is their id + 0x{DAMIAO_MASTER_ID_OFFSET:X}.")
        return 1
    if len(old_hits) > 1:
        seen = ", ".join(f"{_MOTOR_TYPE_NAMES[t]} on can{b}" for t, b in old_hits)
        raise ValueError(f"Id {old_id} (0x{old_id:02X}) answered more than once ({seen}). "
                         f"Pass --iface and/or --type to choose one.")

    motor_type, bus = old_hits[0]
    if motor_type == "damiao":
        _check_damiao_id("new_id", new_id)
    taken = [t for t, b, can_id in found if can_id == new_id and b == bus]
    if taken:
        raise ValueError(f"{_MOTOR_TYPE_NAMES[taken[0]]} id {new_id} (0x{new_id:02X}) is already on can{bus}. "
                         f"Refusing to change {old_id} (0x{old_id:02X}) to that id.")
    print_cli(f"Found {_MOTOR_TYPE_NAMES[motor_type]} {old_id} (0x{old_id:02X}) on can{bus}. "
              f"Setting id to {new_id} (0x{new_id:02X}).")

    if motor_type == "damiao":
        return _set_damiao_id(old_id, new_id, bus, args.configs)

    robot: Optional[FeatherRobot] = None
    try:
        robot = create_custom_robot("robstride", [old_id, new_id], args.configs)
        old_motor = robot.actuators_by_id[old_id]
        new_motor = robot.actuators_by_id[new_id]
        assert isinstance(old_motor, RobstrideMotor) and isinstance(new_motor, RobstrideMotor)
        old_motor.config.set_endpoint(bus)
        new_motor.config.set_endpoint(bus)

        old_motor._admin.set_id(new_id)
        time.sleep(0.05)

        try:
            new_motor.read_param(ROB_PARAMS.LIMIT_TORQUE, block=True)
        except TimeoutError:
            print_cli(f"Motor did not answer on new id {new_id} (0x{new_id:02X})")
            return 1

        print_cli(f"Motor now answers as {new_id} (0x{new_id:02X}) on can{bus}")
        return 0
    finally:
        # skip_find_actuators returns before FeatherRobot registers its exit handlers.
        if robot is not None:
            robot.abort()


def _set_damiao_id(old_id: int, new_id: int, bus: int, config_path: Optional[str]) -> int:
    """Change a Damiao motor's id to `new_id` and its reply id to `new_id` + `DAMIAO_MASTER_ID_OFFSET`, then save them to flash.

    The motor answers from its new ids at once, so both registers are read back on the new id before saving. Nothing is
    saved if they don't match, and a power cycle then restores the old ids.
    """
    new_master = new_id + DAMIAO_MASTER_ID_OFFSET
    robot: Optional[FeatherRobot] = None
    try:
        robot = create_custom_robot("damiao", [old_id, new_id], config_path)
        old_motor = robot.actuators_by_id[old_id]
        new_motor = robot.actuators_by_id[new_id]
        assert isinstance(old_motor, DamiaoMotor) and isinstance(new_motor, DamiaoMotor)
        old_motor.config.set_endpoint(bus)
        new_motor.config.set_endpoint(bus)

        old_motor.disable(block=True)  # the motor only saves to flash while disabled

        try:
            old_motor.write_param(DAMIAO_PARAMS.MASTER_ID, new_master, block=True)
        except TimeoutError:
            print_cli(f"Motor did not acknowledge MASTER_ID 0x{new_master:02X}. Nothing was saved; "
                      f"power-cycle it to restore its old ids.")
            return 1
        # The motor listens on the new id as soon as this lands, so its acknowledgement comes from the new id.
        old_motor.write_param(DAMIAO_PARAMS.ESC_ID, new_id, block=False)
        time.sleep(0.05)

        try:
            read_id = int(new_motor.read_param_await(DAMIAO_PARAMS.ESC_ID))
            read_master = int(new_motor.read_param_await(DAMIAO_PARAMS.MASTER_ID))
        except TimeoutError:
            print_cli(f"Motor did not answer on new id {new_id} (0x{new_id:02X}). Nothing was saved; "
                      f"power-cycle it to restore its old ids.")
            return 1
        if read_id != new_id or read_master != new_master:
            print_cli(f"Id change not confirmed (ESC_ID 0x{read_id:02X}, MASTER_ID 0x{read_master:02X}). Nothing was "
                      f"saved; power-cycle the motor to restore its old ids.")
            return 1

        new_motor.save_params()
        time.sleep(0.2)  # give the flash write time to finish before anything else talks to the motor

        print_cli(f"Motor now answers as {new_id} (0x{new_id:02X}), replying on 0x{new_master:02X}, on can{bus}. "
                  f"Saved to flash.")
        print_cli(f"Power-cycle it, then confirm with: feathercli scancan can{bus} --only-damiao --ids 0x{new_id:02X}")
        print_cli("If it is an I2RT gripper, update its id in the robot config (manipulation_system_conf.py).")
        return 0
    finally:
        # skip_find_actuators returns before FeatherRobot registers its exit handlers.
        if robot is not None:
            robot.abort()


def add_arguments(parser: argparse.ArgumentParser) -> None:
    """Attach set-motor-id arguments to a standalone parser or ``feathercli`` subparser."""

    def parse_motor_id(value: str) -> int:
        try:
            motor_id = int(value.strip(), 0)
        except ValueError:
            raise argparse.ArgumentTypeError(f"Invalid motor id `{value!r}`")
        if motor_id < 0 or motor_id >= MAX_NUM_ACTUATORS:
            raise argparse.ArgumentTypeError(f"Motor id {value!r} is outside range [0, {MAX_NUM_ACTUATORS - 1}]")
        return motor_id

    parser.add_argument(
        "old_id",
        type=parse_motor_id,
        help="Current motor id, decimal or hex (for example 3 or 0x15).",
    )
    parser.add_argument(
        "new_id",
        type=parse_motor_id,
        help="Id to assign, decimal or hex. Must not already be used by another motor.",
    )
    parser.add_argument(
        "--type",
        choices=sorted(_MOTOR_TYPE_NAMES),
        default=None,
        help="Motor type (`robstride`, or `damiao` for the I2RT grippers). Default: detected by scanning for both.",
    )
    parser.add_argument(
        "--iface",
        type=str,
        default=None,
        metavar="IFACE",
        help="Teensy CAN bus to scan, e.g. can0. Default: every bus the Teensy has.",
    )
    parser.add_argument(
        "-c", "--configs",
        type=str,
        default=None,
        help="Path to the robot config. Defaults to the system robot config.",
    )


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Set a Robstride or Damiao (I2RT gripper) motor's CAN id.")
    add_arguments(parser)
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    return run_set_motor_id(parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
