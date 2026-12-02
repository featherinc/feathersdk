#!/usr/bin/env python3
"""Pre-publish certification for the Sphinx build.

Run after ``make build``, before rsync. Exits non-zero if any check fails so
the publish script refuses to copy a broken build into featherdocs_v1.

Layered checks:
  1. Required core pages (index, search, guides, changelog) exist and are
     not near-empty.
  2. Required API pages exist for critical SDK entry points. If a module
     shim is dropped or autodoc finds nothing (no docstring / skip hook),
     this catches it.
  3. Total page count is at or above a sane floor; catches autodoc silently
     producing almost nothing.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Iterable

REQUIRED_PAGES: tuple[str, ...] = (
    "index.html",
    "search.html",
    "genindex.html",
    "py-modindex.html",
    "changelog.html",
    "overview.html",
    "feathercli.html",
    "_static/feather_docs_meta.js",
    "_static/version-dropdown.js",
)

# Critical SDK entry points from the overview / API toctree. If a module
# shim is removed or its docstring disappears under undoc-members=False,
# this catches it before publish.
REQUIRED_SYMBOLS: tuple[str, ...] = (
    "api/feathersdk.html",
    "api/feathersdk.cli.html",
    "api/feathersdk.configs.html",
    "api/feathersdk.logging.html",
    "api/feathersdk.quill_defs.html",
    "api/feathersdk.ros2.html",
    "api/feathersdk.utils.html",
    "api/feathersdk.robot.html",
    "api/feathersdk.robot.robot.html",
    "api/feathersdk.robot.robot_module.html",
    "api/feathersdk.robot.actuator_systems.html",
    "api/feathersdk.robot.actuator_systems.actuator_system.html",
    "api/feathersdk.robot.actuator_systems.navigation_system.html",
    "api/feathersdk.robot.actuator_systems.torso_system.html",
    "api/feathersdk.robot.actuator_systems.neck_system.html",
    "api/feathersdk.robot.actuator_systems.arms_system.html",
    "api/feathersdk.robot.actuator_systems.manipulation_system.html",
    "api/feathersdk.robot.comms.comms_manager.html",
    "api/feathersdk.robot.services.html",
    "api/feathersdk.robot.services.battery_service.html",
    "api/feathersdk.robot.services.camera_service.html",
    "api/feathersdk.robot.services.data_monitor_service.html",
)

# Heuristic: anything under 256 bytes is almost certainly an empty stub.
MIN_PAGE_BYTES = 256


def _fail(msg: str) -> None:
    print(f"FAIL: {msg}", file=sys.stderr)


def check_files_exist(build: Path, paths: Iterable[str], category: str) -> int:
    failed = 0
    for rel in paths:
        full = build / rel
        if not full.exists():
            _fail(f"{category}: missing {rel}")
            failed += 1
            continue
        size = full.stat().st_size
        if rel.endswith(".html") and size < MIN_PAGE_BYTES:
            _fail(f"{category}: {rel} is suspiciously small ({size}B)")
            failed += 1
        elif size == 0:
            _fail(f"{category}: {rel} is empty")
            failed += 1
    return failed


def check_min_pages(build: Path, minimum: int) -> int:
    count = sum(1 for _ in build.rglob("*.html"))
    if count < minimum:
        _fail(f"page count {count} < expected minimum {minimum}")
        return 1
    print(f"  ok: {count} HTML pages generated")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("build_dir", type=Path, help="path to _build/html")
    parser.add_argument(
        "--min-pages",
        type=int,
        default=40,
        help="minimum HTML pages expected (default: 40)",
    )
    args = parser.parse_args()

    build: Path = args.build_dir
    if not build.is_dir():
        _fail(f"build dir not found: {build}")
        return 2

    failed = 0
    print(f"Verifying Sphinx output in {build} ...")
    failed += check_files_exist(build, REQUIRED_PAGES, "core page")
    failed += check_files_exist(build, REQUIRED_SYMBOLS, "API reference")
    failed += check_min_pages(build, args.min_pages)

    if failed:
        print(f"\n{failed} check(s) failed. Refusing to publish.", file=sys.stderr)
        return 1
    print("\nAll checks passed. Build is publishable.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
