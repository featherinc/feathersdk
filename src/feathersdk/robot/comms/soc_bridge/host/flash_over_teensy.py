#!/usr/bin/env python3
"""Flash a SOC-bridge image through the Teensy.

The Teensy sends the bootloader frames and waits for each reply. This talks to
feather-teensy.local, or to an emulated Teensy on 127.0.0.1 when --emulated is set.
The image has to be linked for the slot it is written to.
"""

import argparse
import re
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

from soc_image import (
    BOOT_ACTIVE,
    BOOT_AWAIT,
    BOOT_BACKUP,
    BOOT_NAMES,
    crc32,
    image_can_launch,
    load_layout,
)

# Opcode numbers and payload layouts match the generated Teensy command headers.
_HEADER = struct.Struct("<III")
_RESP_OK = 0
_RESP_ERR = 1
_RESP_NUM_CAN = 7
_CMD_NUM_CAN = 21
_CMD_STATE = 63
_CMD_REBOOT = 64
_CMD_INFO = 65
_CMD_DATA = 66
_CMD_END = 67

_STATE = struct.Struct("@B")
_STATE_RESP = struct.Struct("@I")
_REBOOT = struct.Struct("@B3xI")
_INFO = struct.Struct("@B3xIII")
_DATA = struct.Struct("@B3xIB192B3x")
_END = struct.Struct("@B")
_NUM_CAN = struct.Struct("@I")
_CHUNK = 192

_TEENSY_MDNS = "feather-teensy.local"
_TEENSY_MAC = "04:e9:e5:00:00:01"
_TEENSY_PORT = 6613
_MAC_RE = re.compile(r"[0-9a-f]{2}(?::[0-9a-f]{2}){5}")


class FlashFailed(Exception):
    pass


def resolve_teensy_host():
    """IPv4 of feather-teensy.local when that host is the Teensy.

    A resolved name with no neighbor entry is still used. A neighbor with a
    different MAC is rejected. Same rule as teensy_flash.resolve_teensy_host.
    """
    try:
        infos = socket.getaddrinfo(_TEENSY_MDNS, None, socket.AF_INET, socket.SOCK_STREAM)
    except socket.gaierror:
        return None
    if not infos:
        return None
    ip = infos[0][4][0]
    try:
        subprocess.run(
            ["ping", "-c", "1", "-W", "1", ip],
            stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2,
        )
        result = subprocess.run(["ip", "neigh", "show", ip], capture_output=True, text=True, timeout=2)
    except (OSError, subprocess.TimeoutExpired):
        return ip
    match = _MAC_RE.search(result.stdout.lower())
    if match and match.group(0) != _TEENSY_MAC:
        return None
    return ip


class TeensyLink:
    def __init__(self, host):
        self.host = host
        self.sock = socket.create_connection((host, _TEENSY_PORT), 5.0)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.msg_id = 0

    def close(self):
        self.sock.close()

    def _recv_exact(self, n):
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise FlashFailed("Teensy closed the connection")
            buf.extend(chunk)
        return bytes(buf)

    def call(self, opcode, payload, timeout):
        self.msg_id = (self.msg_id + 1) & 0xFFFFFFFF
        self.sock.settimeout(timeout)
        try:
            self.sock.sendall(_HEADER.pack(self.msg_id, opcode, len(payload)) + payload)
            msg_id, got, size = _HEADER.unpack(self._recv_exact(_HEADER.size))
            body = self._recv_exact(size) if size else b""
        except socket.timeout as error:
            raise FlashFailed("Teensy did not answer") from error
        except OSError as error:
            raise FlashFailed("Teensy connection failed (%s)" % error) from error
        if got == _RESP_ERR:
            text = body.decode(errors="replace")
            if "Unknown command" in text or "not implemented" in text:
                text += ". Flash the Teensy firmware that has the SOC flash commands."
            raise FlashFailed(text)
        if msg_id != self.msg_id or got not in (_RESP_OK, _RESP_NUM_CAN):
            raise FlashFailed("unexpected Teensy response id=%s opcode=%s" % (msg_id, got))
        return body

    def num_can_lines(self):
        body = self.call(_CMD_NUM_CAN, b"", 2.0)
        if len(body) < _NUM_CAN.size:
            raise FlashFailed("Teensy did not report its CAN lines")
        return _NUM_CAN.unpack_from(body)[0]

    def boot_state(self, bus):
        body = self.call(_CMD_STATE, _STATE.pack(bus), 3.0)
        if len(body) < _STATE_RESP.size:
            raise FlashFailed("boot state response was short")
        return _STATE_RESP.unpack_from(body)[0]

    def reboot_into(self, bus, state):
        self.call(_CMD_REBOOT, _REBOOT.pack(bus, state), 8.0)

    def flash_info(self, bus, state, image):
        # The Teensy waits out the staging erase inside this call.
        self.call(_CMD_INFO, _INFO.pack(bus, state, len(image), crc32(image)), 100.0)

    def flash_data(self, bus, offset, chunk):
        padded = chunk.ljust(_CHUNK, b"\x00")
        self.call(_CMD_DATA, _DATA.pack(bus, offset, len(chunk), *padded), 15.0)

    def flash_end(self, bus):
        self.call(_CMD_END, _END.pack(bus), 130.0)


class Emulator:
    def __init__(self, path):
        binary = Path(path)
        if not binary.is_file():
            raise FlashFailed("emulated Teensy binary is missing: %s" % binary)
        self.proc = subprocess.Popen([str(binary)])

    def wait_until_listening(self):
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            if self.proc.poll() is not None:
                raise FlashFailed("emulated Teensy exited before it listened")
            try:
                sock = socket.create_connection(("127.0.0.1", _TEENSY_PORT), 0.2)
            except OSError:
                time.sleep(0.05)
                continue
            sock.close()
            return
        raise FlashFailed("emulated Teensy did not open port %d. Is a SocketCAN interface up?" % _TEENSY_PORT)

    def close(self):
        if self.proc.poll() is not None:
            return
        self.proc.terminate()
        try:
            self.proc.wait(timeout=2.0)
        except subprocess.TimeoutExpired:
            self.proc.kill()


def find_bus(link, prefer):
    count = link.num_can_lines()
    if count <= 0:
        raise FlashFailed("Teensy reported no CAN buses")
    buses = [prefer] if prefer is not None else list(range(count))
    if prefer is not None and (prefer < 0 or prefer >= count):
        raise FlashFailed("CAN bus %d is outside 0..%d" % (prefer, count - 1))
    last_error = None
    for bus in buses:
        try:
            state = link.boot_state(bus)
        except FlashFailed as error:
            last_error = error
            continue
        print("bootloader answered on CAN bus %d (%s)" % (bus, BOOT_NAMES.get(state, state)))
        return bus, state
    if last_error is not None and prefer is not None:
        raise last_error
    raise FlashFailed("bootloader did not answer on CAN %s" % ", ".join("bus %d" % bus for bus in buses))


def ensure_await(link, bus):
    deadline = time.monotonic() + 40.0
    next_reboot = 0.0
    while time.monotonic() < deadline:
        try:
            state = link.boot_state(bus)
        except FlashFailed:
            state = None
        if state == BOOT_AWAIT:
            print("bootloader is waiting for an image")
            return
        now = time.monotonic()
        if now >= next_reboot:
            where = BOOT_NAMES.get(state, "no reply" if state is None else str(state))
            print("requesting the bootloader (currently %s)" % where)
            try:
                link.reboot_into(bus, BOOT_AWAIT)
            except FlashFailed as error:
                print("reboot request failed (%s)" % error)
            next_reboot = now + 8.0
            time.sleep(0.8)
        else:
            time.sleep(0.2)
    raise FlashFailed("bootloader did not enter AwaitFlash")


def flash_image(link, bus, image, state):
    link.flash_info(bus, state, image)
    offset = 0
    while offset < len(image):
        chunk = image[offset:offset + _CHUNK]
        link.flash_data(bus, offset, chunk)
        offset += len(chunk)
        if offset % 4096 < len(chunk) or offset == len(image):
            print("sent %d / %d" % (offset, len(image)))
    link.flash_end(bus)
    print("stored %d bytes in %s, crc %08x" % (len(image), BOOT_NAMES[state], crc32(image)))


def main(argv=None):
    parser = argparse.ArgumentParser(description="Flash a SOC-bridge image through the Teensy")
    parser.add_argument("bin", type=Path)
    parser.add_argument("--slot", choices=("active", "backup"), default="active")
    parser.add_argument("--bus", type=int, default=None, help="CAN bus index. Default: whichever answers")
    parser.add_argument("--emulated", action="store_true", help="start the emulated Teensy and flash through it")
    parser.add_argument("--emulator", type=Path, default=None, help="path to the emulated_teensy binary")
    parser.add_argument("--no-run", action="store_true", help="store the image and leave the boot state unchanged")
    args = parser.parse_args(argv)

    layout = load_layout()
    state, link_base = (BOOT_ACTIVE, layout["ACTIVE_ADDR"]) if args.slot == "active" else (BOOT_BACKUP, layout["BACKUP_ADDR"])
    image = args.bin.read_bytes()
    try:
        image_can_launch(image, link_base, layout)
    except ValueError as error:
        raise SystemExit(str(error))
    print("image linked at 0x%08X, %d bytes, crc %08x" % (link_base, len(image), crc32(image)))

    emulator = None
    if args.emulated:
        binary = args.emulator or Path(__file__).resolve().parents[2] / "teensy" / "bin" / "emulated_teensy"
        emulator = Emulator(binary)
        emulator.wait_until_listening()
        host = "127.0.0.1"
        print("connected to the emulated Teensy")
    else:
        host = resolve_teensy_host()
        if host is None:
            raise SystemExit("feather-teensy.local did not resolve. Check the Ethernet link, or pass EMULATED_TEENSY=true.")
        print("connected to the Teensy at %s" % host)

    link = TeensyLink(host)
    try:
        bus, _ = find_bus(link, args.bus)
        for attempt in range(3):
            try:
                ensure_await(link, bus)
                flash_image(link, bus, image, state)
                break
            except FlashFailed as error:
                if attempt == 2:
                    raise
                print("flash interrupted (%s), starting again" % error)
        if args.no_run:
            print("image stored; boot state left unchanged")
            return 0
        link.reboot_into(bus, state)
        print("rebooting into %s" % BOOT_NAMES[state])
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            time.sleep(0.5)
            try:
                seen = link.boot_state(bus)
            except FlashFailed:
                continue
            if seen == state:
                print("image answered on CAN")
                return 0
        print("image was stored but did not answer; it may still be starting")
        return 0
    except FlashFailed as error:
        raise SystemExit(str(error))
    finally:
        link.close()
        if emulator is not None:
            emulator.close()


if __name__ == "__main__":
    sys.exit(main() or 0)
