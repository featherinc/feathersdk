#!/usr/bin/env python3
"""Write compile_commands.json so the editor uses the RP2040 core.

Same idea as the Teensy tree: one compilation database, with the real
compiler and the core's include path, for the sources in this folder.
"""

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CACHE = Path.home() / ".cache" / "arduino" / "sketches"
SOURCES = [
    "shared/boot_store.cpp",
    "shared/rp2040_flash.cpp",
    "src/boot_service.cpp",
    "src/soc_helper.c",
    "src/soc_bridge.ino",
    "bootloader/bootloader.ino",
    "bootloader/src/bootloader.cpp",
    "bootloader/src/flash.cpp",
    "bootloader/src/can_boot.cpp",
]


def newest_command():
    newest = None
    for path in CACHE.glob("*/compile_commands.json"):
        try:
            db = json.loads(path.read_text())
        except (OSError, json.JSONDecodeError):
            continue
        for entry in db:
            blob = " ".join(entry.get("arguments", []))
            if entry.get("file", "").endswith("boot_store.cpp") and "soc_bridge" in blob:
                if newest is None or path.stat().st_mtime > newest[0]:
                    newest = (path.stat().st_mtime, entry)
    if newest is None:
        sys.exit("no SOC-bridge build found; run make compile first")
    return newest[1]


def expand(args):
    prefix = ""
    out = []
    for arg in args:
        if arg.startswith("-iprefix"):
            prefix = arg[len("-iprefix"):]
            continue
        if arg.startswith("@"):
            for line in Path(arg[1:]).read_text().splitlines():
                line = line.strip()
                if not line:
                    continue
                if line.startswith("-iwithprefixbefore"):
                    out.append("-I" + prefix + line[len("-iwithprefixbefore"):])
                else:
                    out.append(line)
            continue
        out.append(arg)
    return out


def system_includes(compiler: str):
    """Header dirs the arm compiler searches. Clang does not infer them from the driver name."""
    probe = subprocess.run(
        [compiler, "-E", "-v", "-x", "c++", "-march=armv6-m", "-mcpu=cortex-m0plus", "-mthumb", "-"],
        input="",
        capture_output=True,
        text=True,
    )
    lines = (probe.stderr or "").splitlines()
    includes = []
    collecting = False
    for line in lines:
        if line.startswith("#include <...> search starts here"):
            collecting = True
            continue
        if line.startswith("End of search list"):
            break
        if collecting:
            includes.append(line.strip())
    return includes


def flags_for(source: Path, template, system):
    args = []
    skip_output = False
    for arg in expand(template):
        if skip_output:
            skip_output = False
            continue
        if arg == "-o":
            skip_output = True
            continue
        if arg.endswith((".cpp", ".c", ".ino", ".ino.cpp")):
            continue
        args.append(arg)
    if source.suffix in {".c", ".ino"}:
        args.append("-x")
        args.append("c++")
    for path in system:
        args.extend(["-isystem", path])
    args.append(str(source))
    return args


def main() -> int:
    template = newest_command()["arguments"]
    system = system_includes(template[0])
    if not system:
        sys.exit("could not read system include paths from %s" % template[0])
    directory = str(ROOT)
    db = [
        {"directory": directory, "file": str(ROOT / rel), "arguments": flags_for(ROOT / rel, template, system)}
        for rel in SOURCES
        if (ROOT / rel).is_file()
    ]
    dest = ROOT / "compile_commands.json"
    dest.write_text(json.dumps(db, indent=1) + "\n")
    print("wrote %s (%d files)" % (dest, len(db)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
