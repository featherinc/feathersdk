"""Rebuild/flash Teensy firmware when sources change.

Tracks a content hash embedded in ``src/teensy_source_hash.h`` (and thus in the
built ``teensy.ino.elf`` / ``emulated_teensy`` binary). Real builds run
``make build-noquill`` (compile + OTA flash, using the qdefs already on disk); emulated builds run ``make emulated``.
"""

import hashlib
import os
import subprocess
import time
from pathlib import Path

from filelock import FileLock, Timeout as FileLockTimeout

from feathersdk.cli import print_cli
from feathersdk.logging import debug, error, info
from feathersdk.utils import currtime, timediff
from feathersdk.utils.feathertypes import List, Optional, Tuple, Union


_LIB_DIR = Path(__file__).resolve().parent
_LIB_BIN_EM = _LIB_DIR / "bin" / "emulated_teensy"
_LIB_BIN_REAL = _LIB_DIR / "bin" / "teensy.ino.elf"
_LIB_HASH_FILE = _LIB_DIR / "src" / "teensy_source_hash.h"
_LIB_LOCK = _LIB_DIR / ".libteensy.so.lock"
_LIB_COMPILE_TIMEOUT_SECONDS = float(os.getenv("TEENSY_COMPILE_TIMEOUT", "300.0"))

_START_SO_HASH_STR = b"__FEATHER_SOURCE_HASH__"
_END_SO_HASH_STR = b"__END_FEATHER_SOURCE_HASH__"

# Source trees that affect the firmware / emulator binary. Exclude bin/ and tests/.
_HASH_ROOTS = (_LIB_DIR / "src", _LIB_DIR / "emulator")
_HASH_SUFFIXES = {".h", ".c", ".ino"}


class CompilationFailedError(Exception):
    pass


def _as_text(data: Optional[Union[str, bytes]]) -> Optional[str]:
    """Decode captured subprocess output. TimeoutExpired leaves it as bytes even in text mode."""
    if data is None:
        return None
    if isinstance(data, bytes):
        return data.decode("utf-8", errors="replace")
    return data


def _log_subprocess_output(
    stdout: Optional[Union[str, bytes]], stderr: Optional[Union[str, bytes]], *, failed: bool = False
) -> None:
    """Route captured make stdout/stderr through feathersdk logging."""
    log = error if failed else info
    stdout_text = _as_text(stdout)
    stderr_text = _as_text(stderr)
    if stdout_text and stdout_text.strip():
        log("teensy make stdout:\n" + stdout_text.rstrip())
    if stderr_text and stderr_text.strip():
        log("teensy make stderr:\n" + stderr_text.rstrip())


def _get_files_to_hash() -> List[Path]:
    """Firmware/emulator sources whose edits should trigger a rebuild."""
    files: List[Path] = []
    for root in _HASH_ROOTS:
        if not root.is_dir():
            continue
        for path in root.rglob("*"):
            if path.suffix in _HASH_SUFFIXES and path.resolve() != _LIB_HASH_FILE.resolve():
                files.append(path)
    return files


def _hash_file(path: Path) -> str:
    data = path.read_bytes()
    return hashlib.md5(data).hexdigest()


def _get_source_hash() -> str:
    """Stable hash of current sources (order-independent sum of per-file MD5s)."""
    return str(sum(int(_hash_file(f), 16) for f in _get_files_to_hash()))


def _get_binary_stored_hash(lib_bin: Path) -> Optional[str]:
    data = lib_bin.read_bytes()
    if _START_SO_HASH_STR not in data or _END_SO_HASH_STR not in data:
        return None
    return data.split(_START_SO_HASH_STR)[1].split(_END_SO_HASH_STR)[0].decode("ascii")


def _needs_recompile(source_hash: str, lib_bin: Path) -> bool:
    if not lib_bin.exists():
        debug(f"Library {lib_bin} doesn't exist, recompiling")
        return True
    so_hash_str = _get_binary_stored_hash(lib_bin)
    if so_hash_str is None:
        debug(f"Library {lib_bin} doesn't have hash string")
        return True
    debug(f"Library {lib_bin} hash value: {so_hash_str}, new hash value: {source_hash}")
    return source_hash != so_hash_str


def _write_source_hash(hash_str: str) -> None:
    data = _LIB_HASH_FILE.read_bytes()
    start, rest = data.split(_START_SO_HASH_STR)
    _, end = rest.split(_END_SO_HASH_STR)
    _LIB_HASH_FILE.write_bytes(start + _START_SO_HASH_STR + hash_str.encode("ascii") + _END_SO_HASH_STR + end)


def _compile_lib(hash_str: str, lib_bin: Path) -> None:
    """Update the embedded hash, then build (and OTA-flash for the real target)."""
    info(f"Recompiling teensy code with new hash value: {hash_str}")
    _write_source_hash(hash_str)

    if lib_bin == _LIB_BIN_EM:
        cmd = ["make", "emulated"]
    elif lib_bin == _LIB_BIN_REAL:
        cmd = ["make", "build-noquill"]
    else:
        raise ValueError(f"Invalid library binary: {lib_bin}")

    debug(f"Compiling library {lib_bin} with command: {' '.join(cmd)}")
    if lib_bin == _LIB_BIN_REAL:
        print_cli("Flashing the Teensy. This can take a few minutes.", flush=True)
    try:
        result = subprocess.run(
            cmd,
            check=True,
            timeout=_LIB_COMPILE_TIMEOUT_SECONDS,
            cwd=_LIB_DIR,
            capture_output=True,
            text=True,
        )
        _log_subprocess_output(result.stdout, result.stderr)
    except subprocess.TimeoutExpired as e:
        _log_subprocess_output(e.stdout, e.stderr, failed=True)
        raise CompilationFailedError(
            f"Compilation timed out after {_LIB_COMPILE_TIMEOUT_SECONDS}s"
        ) from e
    except subprocess.CalledProcessError as e:
        _log_subprocess_output(e.stdout, e.stderr, failed=True)
        raise CompilationFailedError(f"Compilation failed with exit code {e.returncode}. Stderr: {e.stderr}") from e

    if not lib_bin.exists():
        raise CompilationFailedError(f"Library {lib_bin} didn't exist after compilation")
    info(f"Library {lib_bin} compiled successfully")


def _wait_for_peer_build(lib_bin: Path) -> None:
    """Another process holds the lock; wait until ``lib_bin`` is present and stable."""
    if lib_bin == _LIB_BIN_REAL:
        print_cli("Waiting for another process to finish flashing the Teensy.", flush=True)
    start_time = currtime()
    while timediff(start_time) < _LIB_COMPILE_TIMEOUT_SECONDS:
        if lib_bin.exists():
            size1 = lib_bin.stat().st_size
            time.sleep(0.05)
            size2 = lib_bin.stat().st_size
            if size1 == size2 and size1 > 0:
                return
        time.sleep(0.1)
    raise CompilationFailedError(
        f"Library was not compiled within {_LIB_COMPILE_TIMEOUT_SECONDS} seconds"
    )


def recompile_if_needed(emulated: bool) -> Tuple[Path, str]:
    """Rebuild/flash if the binary is missing or sources changed; return its path and source hash string."""
    lib_bin = _LIB_BIN_EM if emulated else _LIB_BIN_REAL

    try:
        with FileLock(_LIB_LOCK, timeout=_LIB_COMPILE_TIMEOUT_SECONDS, mode=0o666):
            source_hash = _get_source_hash()
            if _needs_recompile(source_hash, lib_bin):
                _compile_lib(source_hash, lib_bin)
    except FileLockTimeout:
        _wait_for_peer_build(lib_bin)
        source_hash = _get_source_hash()

    return lib_bin, _START_SO_HASH_STR.decode("ascii") + source_hash + _END_SO_HASH_STR.decode("ascii")
