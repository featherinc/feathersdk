#!/usr/bin/env python3
"""OTA-flash a Teensy Intel HEX over Ethernet (CMD_FLASH_TEENSY).

Sequence (see ``handle_flash_teensy`` / ``prepare_teensy_flash``):
  1. TCP connect to the Teensy command server
  2. Send ``CMD_FLASH_TEENSY`` (empty payload)
  3. Wait for ``RESP_SUCCESS`` (staging flash erased; board ready for hex)
  4. Stream the Intel HEX file as ASCII lines
  5. Wait for ``RESP_SUCCESS`` (board about to reboot into the new image)
  6. Wait until the command port accepts connections again, bouncing the Jetson NIC every 5 seconds

The host is ``feather-teensy.local``. Port matches ``IP_PORT``.
"""

import argparse
import re
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path
from feathersdk.utils.feathertypes import Optional, List, Tuple
from feathersdk.utils.system import detect_ethernet_interface

# Keep in sync with all_commands.h / comms.h / ethernet.h (TEENSY_HOSTNAME, TEENSY_MAC_ADDR, IP_PORT)
_HEADER = struct.Struct("<III")  # msg_id, opcode, payload_size
_CMD_FLASH, _RESP_OK, _RESP_ERR = 18, 0, 1
_TEENSY_MDNS_HOST = "feather-teensy.local"
_TEENSY_MAC = "04:e9:e5:00:00:01"
_DEFAULT_PORT = 6613
_DEFAULT_REBOOT_WAIT = 60.0
_LINK_BOUNCE_DELAY = 11.0
_LINK_IFACE = "end0"
_PROBE_INTERVAL = 0.25
_RESOLVE_INTERVAL = 2.0
_MAC_RE = re.compile(r"[0-9a-f]{2}(?::[0-9a-f]{2}){5}")


def _recv_exact(sock: socket.socket, n: int) -> bytes:
    buf = bytearray()
    while len(buf) < n:
        chunk = sock.recv(n - len(buf))
        if not chunk:
            raise ConnectionError("Teensy closed the connection while receiving")
        buf.extend(chunk)
    return bytes(buf)


def _recv_frame(sock: socket.socket) -> Tuple[int, int, bytes]:
    msg_id, opcode, size = _HEADER.unpack(_recv_exact(sock, _HEADER.size))
    if size > 4096:
        raise RuntimeError("implausible response payload size: %s" % size)
    return msg_id, opcode, _recv_exact(sock, size) if size else b""


def _expect_success(sock: socket.socket, msg_id: int, what: str) -> None:
    got_id, opcode, payload = _recv_frame(sock)
    if opcode == _RESP_ERR:
        raise RuntimeError("%s: %s" % (what, payload.decode(errors="replace")))
    if got_id != msg_id or opcode != _RESP_OK:
        raise RuntimeError("%s: unexpected response id=%s opcode=%s" % (what, got_id, opcode))


def _neighbor_mac(ip: str) -> str:
    """MAC from the neighbor table after one ping, or "" if it cannot be read."""
    try:
        subprocess.run(
            ["ping", "-c", "1", "-W", "1", ip],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2,
        )
        result = subprocess.run(["ip", "neigh", "show", ip], capture_output=True, text=True, timeout=2)
    except (OSError, subprocess.TimeoutExpired):
        return ""
    match = _MAC_RE.search(result.stdout.lower())
    return match.group(0) if match else ""


def resolve_teensy_host() -> Optional[str]:
    """IPv4 from ``feather-teensy.local`` when that host is the Teensy, else None.

    A resolved name with no neighbor entry is still used: the MAC check only rejects a different device.
    ``libnss-mdns`` has to be installed for the ``.local`` name to resolve.
    """
    try:
        infos = socket.getaddrinfo(_TEENSY_MDNS_HOST, None, socket.AF_INET, socket.SOCK_STREAM)
    except socket.gaierror:
        return None
    if not infos:
        return None
    ip = infos[0][4][0]
    if not isinstance(ip, str):
        return None
    mac = _neighbor_mac(ip)
    if mac and mac != _TEENSY_MAC:
        return None
    return ip


def _bounce_jetson_link(host: str) -> None:
    """Restart negotiation on the Jetson NIC that reaches ``host`` after the Teensy PHY resets.

    ``nvethernet`` does not restart autonegotiation when the Teensy reboots. These two commands are
    covered by a passwordless sudo rule.
    """
    iface = detect_ethernet_interface(host)
    if iface == "lo":
        return
    print("Bouncing %s..." % iface)
    subprocess.run(["sudo", "ip", "link", "set", iface, "down"], check=True)
    subprocess.run(["sudo", "ip", "link", "set", iface, "up"], check=True)


def _wait_until_up(port: int, reboot_wait: float) -> bool:
    """Return True once TCP connect succeeds, False if ``reboot_wait`` elapses.

    Looks up ``feather-teensy.local`` again every couple of seconds so a new DHCP address after reboot is used.
    Bounces the Jetson NIC every 5 seconds until the command port accepts a connection.
    """
    deadline = time.monotonic() + reboot_wait
    host: Optional[str] = None
    next_resolve = time.monotonic()
    next_bounce = time.monotonic() + _LINK_BOUNCE_DELAY
    while time.monotonic() < deadline:
        if time.monotonic() >= next_resolve:
            host = resolve_teensy_host()
            next_resolve = time.monotonic() + _RESOLVE_INTERVAL
        if host is None:
            time.sleep(_PROBE_INTERVAL)
            continue
        try:
            with socket.create_connection((host, port), timeout=_PROBE_INTERVAL):
                return True
        except OSError:
            if time.monotonic() >= next_bounce:
                _bounce_jetson_link(host)
                next_bounce = time.monotonic() + _LINK_BOUNCE_DELAY
            else:
                time.sleep(_PROBE_INTERVAL)
    return False


def _invalidate_build(hex_path: Path) -> None:
    """Drop the sibling .elf so callers treat the build as unsuccessful."""
    elf = hex_path.with_suffix(".elf")
    if elf.is_file():
        elf.unlink()
        print("Removed %s after reboot wait failure." % elf, file=sys.stderr)


def flash_ota(
    hex_path: Path,
    port: int = _DEFAULT_PORT,
    timeout: float = 120.0,
    reboot_wait: float = _DEFAULT_REBOOT_WAIT,
) -> None:
    """Flash ``hex_path`` via Ethernet OTA, then wait for the board to come back up."""
    data = hex_path.read_bytes()
    if not data.strip().startswith(b":"):
        raise ValueError("not an Intel HEX file: %s" % hex_path)

    host = resolve_teensy_host()
    if host is None:
        raise RuntimeError("%s did not resolve" % _TEENSY_MDNS_HOST)
    print("Connecting to %s:%s..." % (host, port))
    with socket.create_connection((host, port), timeout=timeout) as sock:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(timeout)

        msg_id = 1
        sock.sendall(_HEADER.pack(msg_id, _CMD_FLASH, 0))

        # Board erases the staging region before the first success — can take a while.
        print("Waiting for Teensy to prepare flash staging area...")
        _expect_success(sock, msg_id, "prepare failed")

        print("Sending %s (%s bytes)..." % (hex_path.name, "{:,}".format(len(data))))
        sock.sendall(data if data.endswith((b"\n", b"\r")) else data + b"\n")

        print("Waiting for flash confirmation...")
        _expect_success(sock, msg_id, "flash failed")

    print("OTA flash complete; waiting up to %.1fs for Teensy to reboot..." % reboot_wait)
    if not _wait_until_up(port, reboot_wait):
        _invalidate_build(hex_path)
        raise TimeoutError(
            "Teensy did not accept connections at %s:%s within %.1fs" % (host, port, reboot_wait)
        )
    print("Teensy is back up.")


def main(argv: Optional[List[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("hex", type=Path, help="path to the compiled .hex (e.g. bin/teensy.ino.hex)")
    p.add_argument("--port", type=int, default=_DEFAULT_PORT, help="command port (default %s)" % _DEFAULT_PORT)
    p.add_argument("--timeout", type=float, default=120.0, help="socket timeout during flash (seconds)")
    p.add_argument(
        "--reboot-wait",
        type=float,
        default=_DEFAULT_REBOOT_WAIT,
        help="max seconds to wait for the board after reboot (default %.0f). 0 to use default" % _DEFAULT_REBOOT_WAIT,
    )
    args = p.parse_args(argv)

    if not args.hex.is_file():
        print("error: hex file not found: %s" % args.hex, file=sys.stderr)
        return 1
    try:
        flash_ota(
            args.hex,
            port=args.port,
            timeout=args.timeout,
            reboot_wait=_DEFAULT_REBOOT_WAIT if args.reboot_wait == 0 else args.reboot_wait,
        )
    except Exception as exc:
        print("error: %s" % exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
