#!/usr/bin/env python3
"""Flash a SOC-bridge image over CAN, or check that a bin is linked for its slot.

The board has to be in the bootloader (AwaitFlash). This sends RebootInto once
when the running image still answers, then waits. It does not keep resetting
the board while a reboot is already in progress.
"""

import argparse
import socket
import struct
import sys
import time
from pathlib import Path

from soc_image import (
    BOOT_ACTIVE,
    BOOT_AWAIT,
    BOOT_BACKUP,
    BOOT_NAMES,
    CAN_ID,
    OPCODE_ACK,
    OPCODE_DATA,
    OPCODE_END,
    OPCODE_ERROR,
    OPCODE_GET_STATE,
    OPCODE_INFO,
    OPCODE_REBOOT,
    OPCODE_RESP_STATE,
    STATUS_ALREADY,
    STATUS_OK,
    crc32,
    image_can_launch,
    load_layout,
)

CAN_FRAME = struct.Struct("=IB3x8s")
CAN_ERR_FLAG = 0x20000000
CAN_RTR_FLAG = 0x40000000
CAN_EFF_FLAG = 0x80000000
STATUS_NAMES = {
    2: "bad DLC",
    3: "bad opcode",
    4: "bad state",
    5: "bad size",
    6: "bad offset",
    7: "already stored",
    8: "incomplete",
    9: "bad CRC",
    10: "bad image",
    11: "flash failed",
    12: "not in bootloader",
    13: "no flash session",
    14: "bad sequence",
}


class FlashFailed(Exception):
    pass


class CanBoot:
    def __init__(self, iface: str):
        self.sock = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            self.sock.bind((iface,))
        except OSError as error:
            raise FlashFailed("cannot bind %s (%s)" % (iface, error)) from error
        self.iface = iface
        self.sock.setsockopt(
            socket.SOL_CAN_RAW,
            socket.CAN_RAW_FILTER,
            struct.pack("=II", CAN_ID, 0x7FF),
        )

    def close(self):
        self.sock.close()

    def send(self, data: bytes):
        frame = CAN_FRAME.pack(CAN_ID, len(data), data.ljust(8, b"\x00"))
        self.sock.send(frame)

    def recv(self, timeout: float):
        # A gs_usb interface echoes each command it transmits. The echo has
        # status CmdSent (byte 1 == 0), so it is not a bootloader reply. Ending
        # the wait on that echo made the caller send again immediately, and the
        # transmit queue filled before the real reply was read.
        if timeout <= 0:
            return None
        deadline = time.monotonic() + timeout
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            self.sock.settimeout(remaining)
            try:
                raw = self.sock.recv(CAN_FRAME.size)
            except socket.timeout:
                return None
            if len(raw) < CAN_FRAME.size:
                continue
            can_id, dlc, data = CAN_FRAME.unpack(raw)
            if can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG | CAN_EFF_FLAG):
                continue
            if (can_id & 0x7FF) != CAN_ID or dlc < 2 or data[1] == 0:
                continue
            return data[:dlc]

    def exchange(self, payload: bytes, opcode: int, tag: int, timeout: float, attempts: int = 4):
        """Send one command and wait for the reply that echoes `tag`.

        A stale reply from an earlier retry is ignored. Resends happen only
        after a quiet period, and a matching late reply still counts.
        """
        # `attempts` is the number of times the command may be sent. A command
        # that erases flash uses one attempt and waits out the whole timeout,
        # because a second copy of it would arrive while the first is still running.
        deadline = time.monotonic() + timeout
        self.send(payload)
        sends_left = attempts
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise FlashFailed("no reply to opcode %d" % opcode)
            wait = remaining if sends_left <= 1 else min(0.4, remaining)
            frame = self.recv(wait)
            if frame is None:
                sends_left -= 1
                if sends_left <= 0:
                    raise FlashFailed("no reply to opcode %d" % opcode)
                self.send(payload)
                continue
            if frame[0] not in (OPCODE_ACK, OPCODE_ERROR) or frame[2] != opcode:
                continue
            got = frame[3] | (frame[4] << 8) | (frame[5] << 16)
            if got != tag:
                continue
            if frame[0] == OPCODE_ERROR and frame[1] not in (STATUS_ALREADY,):
                name = STATUS_NAMES.get(frame[1], "status %d" % frame[1])
                raise FlashFailed("%s" % name)
            return frame

    def boot_state(self, timeout=2.0):
        # The state sits where an ack would echo the opcode, so this cannot share exchange().
        deadline = time.monotonic() + timeout
        self.send(bytes([OPCODE_GET_STATE, 0]))
        while time.monotonic() < deadline:
            frame = self.recv(min(0.3, deadline - time.monotonic()))
            if frame is None:
                self.send(bytes([OPCODE_GET_STATE, 0]))
                continue
            if frame[0] == OPCODE_RESP_STATE and frame[1] == STATUS_OK and len(frame) >= 6:
                return struct.unpack_from("<I", frame, 2)[0]
        raise FlashFailed("no reply to opcode %d" % OPCODE_GET_STATE)

    def ensure_await(self):
        deadline = time.monotonic() + 40.0
        next_reboot = 0.0
        while time.monotonic() < deadline:
            try:
                state = self.boot_state(timeout=1.5)
            except FlashFailed:
                state = None
            if state == BOOT_AWAIT:
                print("bootloader is waiting for an image")
                return
            now = time.monotonic()
            if now >= next_reboot:
                where = BOOT_NAMES.get(state, "no reply" if state is None else str(state))
                print("requesting the bootloader (currently %s)" % where)
                payload = bytes([OPCODE_REBOOT, 0]) + struct.pack("<I", BOOT_AWAIT)
                self.send(payload)
                # One reset at a time. GetBootState is the only traffic until it answers.
                next_reboot = now + 8.0
                time.sleep(0.8)
            else:
                time.sleep(0.2)
        raise FlashFailed("bootloader did not enter AwaitFlash")

    def flash(self, image: bytes, state: int):
        info0 = bytes([OPCODE_INFO, 0, 0, state]) + struct.pack("<I", len(image))
        self.exchange(info0, OPCODE_INFO, 0, timeout=2.0)
        info1 = bytes([OPCODE_INFO, 0, 1]) + struct.pack("<I", crc32(image)) + b"\x00"
        # Erasing the staging slot is one long command. Do not pipeline data behind it.
        self.exchange(info1, OPCODE_INFO, 1, timeout=90.0, attempts=1)

        offset = 0
        while offset < len(image):
            # The bootloader already on the board stores a chunk into one 256-byte
            # page. A 3-byte chunk that crosses that boundary is written past the
            # page and the stored image fails its CRC. Stop at the page end.
            room = 256 - (offset % 256)
            chunk = image[offset:offset + min(3, room)]
            payload = bytes([OPCODE_DATA, 0, offset & 0xFF, (offset >> 8) & 0xFF, (offset >> 16) & 0xFF]) + chunk
            self.exchange(payload, OPCODE_DATA, offset, timeout=2.0, attempts=6)
            offset += len(chunk)
            if offset % 4096 < len(chunk):
                print("sent %d / %d" % (offset, len(image)))

        self.exchange(bytes([OPCODE_END, 0]), OPCODE_END, 0, timeout=120.0, attempts=1)
        print("stored %d bytes in %s, crc %08x" % (len(image), BOOT_NAMES[state], crc32(image)))

    def reboot_into(self, state: int):
        payload = bytes([OPCODE_REBOOT, 0]) + struct.pack("<I", state)
        self.exchange(payload, OPCODE_REBOOT, 0, timeout=3.0, attempts=2)


def up_can_interfaces():
    """SocketCAN interfaces that are administratively up, in name order."""
    root = Path("/sys/class/net")
    names = []
    if not root.is_dir():
        return names
    for entry in sorted(root.iterdir()):
        try:
            if int((entry / "type").read_text()) != 280:
                continue
            if (int((entry / "flags").read_text(), 16) & 1) == 0:
                continue
        except (OSError, ValueError):
            continue
        names.append(entry.name)
    return names


def connect(iface):
    """Open the requested interface, or the one the bootloader answers on."""
    if iface:
        return CanBoot(iface)
    names = up_can_interfaces()
    if not names:
        raise FlashFailed("no CAN interface is up")
    for name in names:
        board = CanBoot(name)
        try:
            board.boot_state(timeout=0.8)
        except FlashFailed:
            board.close()
            continue
        print("bootloader answered on %s" % name)
        return board
    raise FlashFailed("bootloader did not answer on %s" % ", ".join(names))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Check or CAN-flash a SOC-bridge image")
    parser.add_argument("bin", type=Path)
    parser.add_argument("--check", action="store_true", help="validate the image and do not send it")
    parser.add_argument("--slot", choices=("active", "backup"), default="active")
    parser.add_argument("--iface", default=None, help="SocketCAN interface. Default: whichever the bootloader answers on")
    parser.add_argument("--no-run", action="store_true", help="store the image and leave the boot state unchanged")
    args = parser.parse_args(argv)

    layout = load_layout()
    state, link = (BOOT_ACTIVE, layout["ACTIVE_ADDR"]) if args.slot == "active" else (BOOT_BACKUP, layout["BACKUP_ADDR"])
    image = args.bin.read_bytes()
    try:
        image_can_launch(image, link, layout)
    except ValueError as error:
        sys.exit(str(error))
    print("image linked at 0x%08X, %d bytes, crc %08x" % (link, len(image), crc32(image)))
    if args.check:
        return 0

    board = connect(args.iface)
    try:
        for attempt in range(3):
            try:
                board.ensure_await()
                board.flash(image, state)
                break
            except FlashFailed as error:
                if attempt == 2:
                    raise
                print("flash interrupted (%s), starting again" % error)
        if args.no_run:
            print("image stored; boot state left unchanged")
            return 0
        board.reboot_into(state)
        print("rebooting into %s" % BOOT_NAMES[state])
        deadline = time.monotonic() + 15.0
        while time.monotonic() < deadline:
            time.sleep(0.5)
            try:
                seen = board.boot_state(timeout=1.0)
            except FlashFailed:
                continue
            if seen == state:
                print("image answered on CAN")
                return 0
        print("image was stored but did not answer; it may still be starting")
        return 0
    except FlashFailed as error:
        sys.exit(str(error))
    finally:
        board.close()


if __name__ == "__main__":
    sys.exit(main())
