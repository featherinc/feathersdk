#!/usr/bin/env python3
"""Stage an Arduino sketch folder.

The application and the bootloader share sources that live beside both sketch
trees. Arduino only compiles files inside the sketch, so this copies them in
and keeps the relative includes used in the repo.
"""

import argparse
import shutil
import sys
from pathlib import Path

SKIP = {"emulated.h"}


def rewrite(path: Path, old: str, new: str) -> None:
    if path.suffix not in {".h", ".hpp", ".c", ".cpp", ".ino"}:
        return
    text = path.read_text()
    if old not in text:
        return
    path.write_text(text.replace(old, new))


def copy_source(src: Path, dest: Path) -> None:
    if src.suffix == ".c":
        dest = dest.with_suffix(".cpp")
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy2(src, dest)


def copy_tree(src: Path, dest: Path) -> None:
    for path in sorted(src.rglob("*")):
        if path.is_symlink() or not path.is_file():
            continue
        if path.name in SKIP or path.suffix == ".ino":
            continue
        copy_source(path, dest / path.relative_to(src))


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--dest", type=Path, required=True)
    parser.add_argument("--ino", type=Path, required=True)
    parser.add_argument("--ino-include", default="")
    parser.add_argument("--src", type=Path, action="append", default=[])
    parser.add_argument("--flat-src", action="store_true")
    parser.add_argument("--shared", type=Path)
    parser.add_argument("--qdefs", type=Path)
    args = parser.parse_args()

    if args.dest.exists():
        shutil.rmtree(args.dest)
    args.dest.mkdir(parents=True)

    ino = args.ino.read_text()
    if args.ino_include:
        old, new = args.ino_include.split("=", 1)
        if old not in ino:
            sys.exit("sketch include %s was not found in %s" % (old, args.ino))
        ino = ino.replace(old, new, 1)
    (args.dest / args.ino.name).write_text(ino)

    src_root = args.dest / "src"
    for src in args.src:
        if args.flat_src:
            for path in sorted(src.iterdir()):
                if path.is_file() and path.suffix in {".c", ".cpp", ".h", ".hpp"}:
                    copy_source(path, src_root / path.name)
        else:
            copy_tree(src, src_root)

    if args.qdefs is not None:
        copy_tree(args.qdefs, src_root / "qdefs")
    if args.shared is not None:
        # Arduino compiles sources under src/ and ignores other sketch subfolders.
        # The repo includes are written for shared/ beside src/, so the staged
        # copies point at src/shared and src/qdefs instead.
        shared_dest = src_root / "shared"
        copy_tree(args.shared, shared_dest)
        for path in src_root.rglob("*"):
            if not path.is_file() or shared_dest in path.parents:
                continue
            rewrite(path, "../shared/", "shared/")
        for path in shared_dest.rglob("*"):
            if path.is_file():
                rewrite(path, "../src/qdefs/", "../qdefs/")
    return 0


if __name__ == "__main__":
    sys.exit(main())
