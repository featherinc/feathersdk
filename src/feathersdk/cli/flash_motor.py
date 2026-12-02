"""Flash motor firmware"""

import argparse
import sys
from urllib.request import urlretrieve

from feathersdk.cli import print_cli
from feathersdk.cli.scan_all_can_ids import scan_the_can, create_custom_robot
from feathersdk.robot.actuators.robstride import RobstrideMotor
from feathersdk.robot.actuators.robstride.admin import _BIN_VERSION_LOC
from feathersdk.quill_defs.python_qdefs.teensy_commands_qdef import MAX_NUM_ACTUATORS
from feathersdk.utils.feathertypes import List, Optional, Path


BIN_DIR = Path.home() / ".cache" / "feathersdk" / "rob_bins"
BIN_URLS = {
    0: "https://github.com/RobStride/Product_Information/releases/download/V26.05.19/rs00-0.0.3.32.bin",
    1: "https://github.com/RobStride/Product_Information/releases/download/V26.05.19/rs01-0.1.3.18.bin",
    2: "https://github.com/RobStride/Product_Information/releases/download/V26.05.19/rs02-0.2.3.34.bin",
    3: "https://github.com/RobStride/Product_Information/releases/download/V26.05.19/rs03-0.3.1.42.bin",
    4: "https://github.com/RobStride/Product_Information/releases/download/V26.05.19/rs04-0.4.1.32.bin",
    5: "https://github.com/RobStride/Product_Information/releases/download/V26.05.19/rs05_0.5.0.14.bin",
    6: "https://github.com/RobStride/Product_Information/releases/download/V26.05.19/rs06_0.6.0.12.bin",
}


def _get_bin_firmware_path(version: int) -> Path:
    """Get the path to the bin file for the given firmware version."""
    return BIN_DIR / BIN_URLS[version].split("/")[-1]


def download_rob_bins(output_dir: Path = BIN_DIR) -> None:
    """Download RobStride bins to the cache directory."""
    output_dir.mkdir(parents=True, exist_ok=True)
    
    for version, url in BIN_URLS.items():
        bin_path = _get_bin_firmware_path(version)
        if not bin_path.exists():
            print_cli(f"Downloading {url} to {bin_path}...")
            urlretrieve(url, bin_path)


def _get_bin_firmware_version(bin_path: Path) -> str:
    """Get the firmware version of the bin file."""
    with open(bin_path, "rb") as f:
        f.seek(_BIN_VERSION_LOC + 1)
        return '.'.join(map(str, tuple(f.read(8))[2:6]))


def run_flash_motor(args: argparse.Namespace) -> int:
    """Flash Robstride motors selected by ``args`` (standalone or ``feathercli flash-motor``)."""
    download_rob_bins()
    print_cli(f"Scanning for motors...", flush=True)
    found, _ = scan_the_can(['robstride'], [], 0.002, 0.150, args.configs, 1, args.ids)
    found_dict = {f[2]: (f[0], f[1]) for f in found}  # motor_id -> (motor_type, bus)

    if len(found_dict) == 0:
        print_cli("No motors found")
        return 1

    # Check if we are only going to flash a subset of the found motors
    if args.ids is not None and len(args.ids) > 0:
        for motor_id in args.ids:
            if motor_id not in found_dict:
                raise ValueError(f"Motor id `{motor_id}` not found")
        found_dict = {motor_id: info for motor_id, info in found_dict.items() if motor_id in args.ids}
    
    if args.progress:
        try:
            import tqdm
        except ImportError:
            raise ImportError("tqdm is required for progress bars. Install with `pip install tqdm`, or pass "
                              "`--progress=False` to disable it.")

    # Flash the motors. Ezmotion ids are recorded by the scan and are not flashed.
    robstride_ids = [motor_id for motor_id, (motor_type, _bus) in found_dict.items() if motor_type == "robstride"]
    if len(robstride_ids) == 0:
        print_cli("No Robstride motors found")
        return 1
    robot = create_custom_robot("robstride", robstride_ids, args.configs)
    for motor_id, (motor_type, bus) in found_dict.items():
        if motor_type == "robstride":
            motor = robot.actuators_by_id[motor_id]
            assert isinstance(motor, RobstrideMotor)
            motor.config.set_endpoint(bus)
            
            version = motor.get_firmware_version()
            bin_path = _get_bin_firmware_path(int(version.split(".")[1]))
            print_cli(f"Flashing motor {str(motor_id).rjust(3)} ({hex(motor_id)}) [current firmware: {version}] with "
                      f"new firmware version {_get_bin_firmware_version(bin_path)} from {bin_path}", flush=True)
            
            success = motor._admin.flash_firmware(str(bin_path), force_flash=args.force, progressbar=args.progress)
            if not success:
                print_cli(f"Motor {str(motor_id).rjust(3)} ({hex(motor_id)}) already had correct firmware", flush=True)
        elif motor_type == "ezmotion":
            pass
        else:
            raise ValueError(f"Invalid motor type: {motor_type}")
    
    return 0


def add_arguments(parser: argparse.ArgumentParser) -> None:
    """Attach flash-motor arguments to a standalone parser or ``feathercli`` subparser."""

    def parse_motor_id(value: str) -> int:
        try:
            motor_id = int(value.strip(), 0)
        except ValueError:
            raise argparse.ArgumentTypeError(f"Invalid motor id `{value!r}`")
        if motor_id < 0 or motor_id >= MAX_NUM_ACTUATORS:
            raise argparse.ArgumentTypeError(f"Motor id {value!r} is outside range [0, {MAX_NUM_ACTUATORS - 1}]")
        return motor_id

    def parse_bool(value: str) -> bool:
        if value.lower().strip() in ["true", "false"]:
            return value.lower().strip() == "true"
        raise argparse.ArgumentTypeError(f"--progress must be `True` or `False`, got `{value!r}`")
    
    parser.add_argument(
        "ids",
        nargs="*",
        type=parse_motor_id,
        metavar="ID",
        help="Motor ids to flash, decimal or hex (for example 3 0x15 77). "
             "Default: every Robstride motor that answers on the Teensy CAN buses.",
    )
    parser.add_argument(
        "--force",
        action="store_true",
        help="Flash even when the motor already has this firmware version.",
    )
    parser.add_argument(
        "--progress",
        type=parse_bool,
        default=True,
        metavar="True|False",
        help="Show a progress bar while flashing. Default: True. Pass --progress=False to hide it.",
    )
    parser.add_argument(
        "-c", "--configs",
        type=str,
        default=None,
        help="Path to the robot config. Defaults to the system robot config.",
    )


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Flash known-good Robstride motor firmware.")
    add_arguments(parser)
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    return run_flash_motor(parse_args(argv))


if __name__ == "__main__":
    sys.exit(main())
