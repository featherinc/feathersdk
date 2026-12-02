#!/usr/bin/env python3
"""Fill the Arduino-Pico linker script and set the flash origin.

The core's prelink step only substitutes the flash length. Images have to be
linked at their slot, so this replaces that step and also moves FLASH origin.
"""

import argparse
import re
import sys
from pathlib import Path


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--template", required=True)
    parser.add_argument("--out", required=True)
    parser.add_argument("--origin", required=True)
    parser.add_argument("--length", required=True)
    parser.add_argument("--eeprom", required=True)
    parser.add_argument("--fs-start", required=True)
    parser.add_argument("--fs-end", required=True)
    parser.add_argument("--ram", required=True)
    parser.add_argument("--psram", required=True)
    args = parser.parse_args()

    text = Path(args.template).read_text()
    substitutions = {
        "__FLASH_LENGTH__": args.length,
        "__EEPROM_START__": args.eeprom,
        "__FS_START__": args.fs_start,
        "__FS_END__": args.fs_end,
        "__RAM_LENGTH__": args.ram,
        "__PSRAM_LENGTH__": args.psram,
    }
    for token, value in substitutions.items():
        updated, count = re.subn(token, value, text)
        if count == 0 and token != "__PSRAM_LENGTH__":
            sys.exit("linker script is missing %s" % token)
        text = updated

    origin = "ORIGIN = 0x10000000"
    if origin not in text:
        sys.exit("linker script has no default flash origin")
    text = text.replace(origin, "ORIGIN = %s" % args.origin, 1)
    Path(args.out).write_text(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
