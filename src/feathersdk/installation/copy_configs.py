"""Copy the configs for the robot to the given directory."""

from pathlib import Path
from shutil import copytree
import argparse


CURRENT_VERSIONS = ["v0.4.0", "v0.4.0_o-shaft", "v0.5.1"]


def copy_configs(location: str, version: str) -> None:
    """Copy the configs for the robot to the given directory."""
    if version not in CURRENT_VERSIONS:
        raise ValueError(f"Invalid version: {version}. Must be one of {CURRENT_VERSIONS}")
    
    copytree(Path(__file__).parent / "user_configs" / version, location)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("location", type=str, help="The location to copy the configs to.")
    parser.add_argument("version", type=str, help="The version of the configs to copy.", choices=CURRENT_VERSIONS)
    args = parser.parse_args()

    copy_configs(args.location, args.version)
