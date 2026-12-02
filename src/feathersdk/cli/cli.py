"""Command-line interface for the Feather SDK."""

import argparse
import sys

from feathersdk import __version__
from feathersdk.utils.feathertypes import List, Optional
from feathersdk.cli.install import install, AVAILABLE_VERSIONS, _SYSTEM_PACKAGES
from feathersdk.cli.flash_motor import add_arguments as add_flash_motor_arguments, run_flash_motor
from feathersdk.cli.qa.high_speed_comms import (
    add_arguments as add_high_speed_comms_arguments,
    run_high_speed_comms,
)
from feathersdk.cli.scan_all_can_ids import add_arguments as add_scancan_arguments, run_scancan
from feathersdk.cli.set_motor_id import add_arguments as add_set_motor_id_arguments, run_set_motor_id
from feathersdk.cli.status import add_arguments as add_status_arguments
from feathersdk.cli import print_cli


def build_parser() -> argparse.ArgumentParser:
    """Build the top-level ``feathercli`` parser and its subcommands."""
    parser = argparse.ArgumentParser(prog="feathercli", description="Feather SDK command-line tool.")
    parser.add_argument(
        "--version",
        action="version",
        version=f"feathercli/feathersdk {__version__}",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    # `feathercli install` subcommand
    install_p = sub.add_parser("install", help="Install Feather onto the system.")
    install_p.add_argument("-a", "--all", action="store_true", help="Install everything.")
    install_p.add_argument("-c", "--configs", action="store_true", help="Install the configs.")
    install_p.add_argument("--no-install-configs", action="store_true", help="Do not install the configs.")
    install_p.add_argument(
        "--install-urdf",
        action="store_true",
        help="Download the URDF for --version into the urdf directory.",
    )
    install_p.add_argument("--no-install-urdf", action="store_true", help="Do not download the URDF.")
    install_p.add_argument("-o", "--output", type=str, default=None, help="Directory into which we install Feather.")
    install_p.add_argument("-v", "--version", type=str, default=None, choices=AVAILABLE_VERSIONS, 
                           help="The Feather robot version to install.")
    install_p.add_argument("-f", "--force", action="store_true", help="Force-overwrite anything already installed.")
    install_p.add_argument("--install-conda", action="store_true", help="Install conda if not already installed.")
    install_p.add_argument("--no-install-conda", action="store_true", help="Do not install conda.")
    install_p.add_argument(
        "--install-system-packages",
        action="store_true",
        help=f"Install required system packages {_SYSTEM_PACKAGES} if they are missing.",
    )
    install_p.add_argument(
        "--no-install-system-packages",
        action="store_true",
        help="Do not install system packages.",
    )
    install_p.add_argument(
        "--install-apt-hold",
        action="store_true",
        help="Hold installed nvidia-l4t-* packages so apt will not upgrade them.",
    )
    install_p.add_argument(
        "--no-install-apt-hold",
        action="store_true",
        help="Do not hold nvidia-l4t packages.",
    )
    install_p.add_argument(
        "--install-setup-ethernet",
        action="store_true",
        help="Configure the Jetson ethernet link to the Teensy. "
             "If a DHCP server answers, the port stays a client. "
             "Otherwise the Jetson serves DHCP for a directly connected Teensy.",
    )
    install_p.add_argument(
        "--no-install-setup-ethernet",
        action="store_true",
        help="Do not configure the ethernet link.",
    )
    install_p.add_argument(
        "--install-teensy-build",
        action="store_true",
        help="Install the toolchain used to build Teensy firmware from source "
             "(arduino-cli, Teensy core, QNEthernet, teensy-loader-cli).",
    )
    install_p.add_argument(
        "--no-install-teensy-build",
        action="store_true",
        help="Do not install the Teensy firmware build toolchain.",
    )
    install_p.add_argument(
        "--install-zed",
        action="store_true",
        help="Install the ZED SDK for this machine's JetPack version.",
    )
    install_p.add_argument(
        "--no-install-zed",
        action="store_true",
        help="Do not install the ZED SDK.",
    )
    install_p.add_argument("--verify", action="store_true", 
                           help="Verify that the system is installed correctly. Does not install anything.")
    install_p.set_defaults(func=_cmd_install, _parser=install_p)

    # `feathercli setup-ethernet` subcommand
    ethernet_p = sub.add_parser(
        "setup-ethernet",
        help="Configure the Jetson ethernet link to the Teensy. "
             "A DHCP server on the port leaves the Jetson as a client. "
             "No answer makes the Jetson the DHCP server for a directly connected Teensy.",
    )
    ethernet_p.set_defaults(func=_cmd_setup_ethernet, _parser=ethernet_p)

    # `feathercli control` subcommand
    control_p = sub.add_parser("control", help="Control the robot from the command line.")
    control_p.add_argument(
        "control_method",
        choices=["k", "keyboard", "ps4"],
        help='How to control the robot: "k"/"keyboard" or "ps4".',
    )
    control_p.add_argument(
        "-c", "--configs",
        type=str,
        default=None,
        help="Path to the configs to use. Defaults to the system configs.",
    )
    control_p.add_argument(
        "--pair",
        action="store_true",
        help="Pair a PS4 controller before teleop (ps4 only). "
             "Hold Share + PS until the light bar blinks.",
    )
    control_p.set_defaults(func=_cmd_control, _parser=control_p)

    # `feathercli example` subcommand
    example_p = sub.add_parser("example", help="Copy the Feather SDK example notebook.")
    example_p.add_argument(
        "-o", "--output",
        type=str,
        default=None,
        help="Destination path. Defaults to `./feathersdk_example.ipynb`. "
             "If an existing directory, copies into it with the default filename.",
    )
    example_p.set_defaults(func=_cmd_example, _parser=example_p)

    # `feathercli scancan` subcommand
    scancan_p = sub.add_parser(
        "scancan",
        help="Scan CAN interfaces for Robstride, EZMotion, RealHand, Damiao and TCHL motors, and the SOC board.",
    )
    add_scancan_arguments(scancan_p)
    scancan_p.set_defaults(func=_cmd_scancan, _parser=scancan_p)

    # `feathercli flash-motor` subcommand
    flash_p = sub.add_parser(
        "flash-motor",
        help="Flash known-good Robstride firmware onto motors found on the CAN buses.",
    )
    add_flash_motor_arguments(flash_p)
    flash_p.set_defaults(func=_cmd_flash_motor, _parser=flash_p)

    # `feathercli set-motor-id` subcommand
    set_id_p = sub.add_parser(
        "set-motor-id",
        help="Change a Robstride or Damiao (I2RT gripper) motor's CAN id.",
    )
    add_set_motor_id_arguments(set_id_p)
    set_id_p.set_defaults(func=_cmd_set_motor_id, _parser=set_id_p)

    # `feathercli qa <test>` subcommand. Each test is its own parser so it can take that test's arguments.
    qa_p = sub.add_parser("qa", help="Run a QA test.")
    qa_sub = qa_p.add_subparsers(dest="qa_test", required=True, metavar="TEST")
    hsc_p = qa_sub.add_parser(
        "high_speed_comms",
        aliases=["hsc"],
        help="Test high-speed communication with all devices.",
    )
    add_high_speed_comms_arguments(hsc_p)
    hsc_p.set_defaults(func=run_high_speed_comms, _parser=hsc_p)

    # `feathercli status` subcommand
    status_p = sub.add_parser(
        "status",
        help="Print actuator telemetry and battery state of charge without initializing the robot.",
    )
    add_status_arguments(status_p)
    status_p.set_defaults(func=_cmd_status, _parser=status_p)

    # `feathercli system-specs` subcommand
    specs_p = sub.add_parser("system-specs", help="Print the current machine specs.")
    specs_p.set_defaults(func=_cmd_system_specs, _parser=specs_p)

    return parser


def _install_enabled(all_selected: bool, enable: bool, disable: bool, enable_flag: str, disable_flag: str) -> bool:
    """Whether one install step should run.

    ``--all`` turns the step on. ``--no-install-*`` turns it back off. Passing both the enable flag and the matching
    ``--no-install-*`` flag is an error.
    """
    if enable and disable:
        raise ValueError(f"Cannot pass both {enable_flag} and {disable_flag}.")
    if disable:
        return False
    return all_selected or enable


def _cmd_install(args: argparse.Namespace) -> int:
    steps = dict(
        install_configs=_install_enabled(
            args.all, args.configs, args.no_install_configs, "--configs", "--no-install-configs",
        ),
        install_urdf=_install_enabled(
            args.all, args.install_urdf, args.no_install_urdf, "--install-urdf", "--no-install-urdf",
        ),
        install_conda=_install_enabled(
            args.all, args.install_conda, args.no_install_conda, "--install-conda", "--no-install-conda",
        ),
        install_system_packages=_install_enabled(
            args.all, args.install_system_packages, args.no_install_system_packages,
            "--install-system-packages", "--no-install-system-packages",
        ),
        install_apt_hold=_install_enabled(
            args.all, args.install_apt_hold, args.no_install_apt_hold,
            "--install-apt-hold", "--no-install-apt-hold",
        ),
        install_setup_ethernet=_install_enabled(
            args.all, args.install_setup_ethernet, args.no_install_setup_ethernet,
            "--install-setup-ethernet", "--no-install-setup-ethernet",
        ),
        install_teensy_build=_install_enabled(
            args.all, args.install_teensy_build, args.no_install_teensy_build,
            "--install-teensy-build", "--no-install-teensy-build",
        ),
        install_zed=_install_enabled(
            args.all, args.install_zed, args.no_install_zed, "--install-zed", "--no-install-zed",
        ),
    )
    # Without this, a bare `feathercli install` creates the root directory, installs nothing, and exits 0.
    if not args.verify and not any(steps.values()):
        args._parser.error("nothing selected to install. Pass --all to install everything, or a step flag "
                           "(EG: --configs).")

    # Expected user mistakes get a one-line error and exit 1. Anything else keeps its full traceback.
    try:
        return install(version=args.version, root_dir=args.output, verify=args.verify, force=args.force, **steps)
    except PermissionError as e:
        print_cli(f"ERROR: Permission denied: `{e.filename}`. Run the install with sudo, EG: "
                  f"`sudo feathercli install --all -v <version>`.")
        return 1
    except FileExistsError as e:
        print_cli(f"ERROR: {e} Feather is already installed there, possibly by an earlier run that stopped partway.")
        return 1


def _cmd_setup_ethernet(args: argparse.Namespace) -> int:
    from feathersdk.cli.setup_ethernet import setup_ethernet
    return setup_ethernet()


def _cmd_control(args: argparse.Namespace) -> int:
    if args.pair and args.control_method.lower() != "ps4":
        args._parser.error("--pair is only valid with `feathercli control ps4`")
    if args.control_method.lower() in ["k", "keyboard"]:
        from feathersdk.cli.control.keyboard import control_keyboard
        control_keyboard(args.configs)
    elif args.control_method.lower() == "ps4":
        from feathersdk.cli.control.ps4 import control_ps4
        return control_ps4(args.configs, pair=args.pair)
    else:
        raise ValueError(f"Invalid control method: {args.control_method}")
    return 0


def _cmd_example(args: argparse.Namespace) -> int:
    from feathersdk.cli.example import copy_example
    copy_example(args.output)
    return 0


def _cmd_scancan(args: argparse.Namespace) -> int:
    return run_scancan(args)


def _cmd_flash_motor(args: argparse.Namespace) -> int:
    return run_flash_motor(args)


def _cmd_set_motor_id(args: argparse.Namespace) -> int:
    return run_set_motor_id(args)


def _cmd_status(args: argparse.Namespace) -> int:
    from feathersdk.cli.status import run_status
    return run_status(args)


def _cmd_system_specs(args: argparse.Namespace) -> int:
    from feathersdk.cli.system_specs import run_system_specs
    return run_system_specs()


def main(argv: Optional[List[str]] = None) -> int:
    """Parse ``argv`` (or ``sys.argv``) and run the selected subcommand."""
    args = build_parser().parse_args(argv)
    return int(args.func(args))


if __name__ == "__main__":
    sys.exit(main())
