#!/usr/bin/env python3
"""Send ``CMD_REBOOT`` to the Teensy over Ethernet, then exit.

Sequence (see ``handle_reboot``):
  1. TCP connect to the Teensy command server
  2. Send ``CMD_REBOOT`` (empty payload)
  3. Wait for ``RESP_SUCCESS`` (board about to reset)
  4. Exit (does not wait for the board to come back up)

The host is ``feather-teensy.local``. Port matches ``IP_PORT``.
"""

import argparse
import socket
import sys
from feathersdk.utils.feathertypes import Optional, Sequence
from feathersdk.robot.comms.teensy.teensy_flash import (
    _DEFAULT_PORT,
    _TEENSY_MDNS_HOST,
    _HEADER,
    _expect_success,
    resolve_teensy_host,
)

_CMD_REBOOT = 19


def reboot_teensy(port: int = _DEFAULT_PORT, timeout: float = 5.0) -> None:
    """Connect, send ``CMD_REBOOT``, wait for the success ack, then return."""
    host = resolve_teensy_host()
    if host is None:
        raise RuntimeError("%s did not resolve" % _TEENSY_MDNS_HOST)
    print("Connecting to %s:%s..." % (host, port))
    with socket.create_connection((host, port), timeout=timeout) as sock:
        sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        sock.settimeout(timeout)

        msg_id = 1
        sock.sendall(_HEADER.pack(msg_id, _CMD_REBOOT, 0))
        try:
            _expect_success(sock, msg_id, "reboot failed")
        except (ConnectionError, OSError, TimeoutError):
            # The board resets immediately after the ack; the link may drop first.
            pass
    print("Reboot command sent.")


def main(argv: Optional[Sequence[str]] = None) -> int:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--port", type=int, default=_DEFAULT_PORT, help="command port (default %s)" % _DEFAULT_PORT)
    p.add_argument("--timeout", type=float, default=5.0, help="socket timeout (seconds)")
    args = p.parse_args(argv)

    try:
        reboot_teensy(port=args.port, timeout=args.timeout)
    except Exception as exc:
        print("error: %s" % exc, file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
