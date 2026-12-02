#!/usr/bin/env python3
"""On-board SOC bootloader test. From soc_bridge/, with the board and CAN up:

    make test-bootloader

USB-flashes the bootloader, then walks one ordered scenario over CAN and the
USB serial log. Closes the serial monitor first; this opens the port itself.
A soak is three SOC_CAN_POLL_TIMEOUT_MS intervals. During a soak, GetBootState
must get no reply and the image keeps printing.

Tests, in order:
    preamble. Reach the flasher and reset metadata.
    1.  Clean boot, empty slots, and the flasher waiting.
    2.  GetBootState, unknown opcode, truncated command, ignored short frame,
        ignored non-command, and a frame on another CAN id.
    3.  Flash commands with no session, and short frames.
    4.  Bad FlashInfo values.
    5.  Good FlashInfo for Active.
    6.  Bad FlashData on an open session, then the cursor still advances.
    7.  Non-flash commands still work with a session open.
    8.  Part of an image, early FlashEnd, and a bad FlashInfo leaves the session.
    9.  Reboot to AwaitFlash drops the session.
    10. Good FlashInfo for Active again.
    11. One small good chunk.
    12. FlashInfo for Backup resets the cursor.
    13. All the dummy bytes, with the CRC from step 12.
    14. FlashEnd fails the CRC and clears the session.
    15. Matching CRC with a bad vector table, then an Active image sent to Backup.
    16. Reboot into Backup with nothing stored.
    17. Reboot into Active, then Backup also fails.
    18. A software reboot does not consume an attempt.
    19. Active watchdog exhaustion with an empty Backup.
    20. Backup watchdog exhaustion does not launch Active.
    21. Active fails three times, then Backup fails three times.
    22. Active fails, Backup runs through a soak.
    23. RebootInto AwaitFlash returns to the flasher.
    24. No CAN poll fails Active three times, then Backup runs.
    25. RebootInto AwaitFlash, flash active_good, and soak.
    26. An image that polled, then stopped, returns to the flasher on the next pet.

Not ported from the Teensy Ethernet scenario, because this bus has no equivalent:
    DHCP, mDNS, and adopting an IPv4 address.
    UDP payload-size mismatches and a claimed length shorter than the datagram.
    A datagram shorter than a UDP header. DLC < 2 is the frame that is ignored.
    The RCVR magic packet with an extra byte. Recovery is RebootInto(AwaitFlash).
    One combined "CRC or IVT" error. BadCrc and BadImage are separate, and the
    vector table plus the fw_socbridge marker stand in for the IVT.
"""

import os
import re
import select
import socket
import struct
import subprocess
import sys
import termios
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from flash_can import (  # noqa: E402
    CAN_FRAME,
    CanBoot,
    FlashFailed,
    connect,
    up_can_interfaces,
)
from soc_image import (  # noqa: E402
    BOOT_ACTIVE,
    BOOT_AWAIT,
    BOOT_BACKUP,
    OPCODE_ACK,
    OPCODE_DATA,
    OPCODE_END,
    OPCODE_GET_STATE,
    OPCODE_INFO,
    OPCODE_REBOOT,
    STATUS_OK,
    crc32,
    image_can_launch,
    load_layout,
)

ROOT = Path(__file__).resolve().parents[1]
IMAGE_DIR = ROOT / "bin" / "test-images"
OPCODE_META = 8
OPCODE_RESP_META = 9
OPCODE_RESET = 10
BAD_DLC = 2
BAD_OPCODE = 3
BAD_STATE = 4
BAD_SIZE = 5
BAD_OFFSET = 6
ALREADY = 7
INCOMPLETE = 8
BAD_CRC = 9
BAD_IMAGE = 10
NO_SESSION = 13
BAD_SEQ = 14


def macro(name):
    text = (ROOT / "src" / "qdefs" / "socboot_qdef.h").read_text()
    match = re.search(r"#define %s (\d+)" % name, text)
    if match is None:
        sys.exit("src/qdefs/socboot_qdef.h has no %s; run make qdefs" % name)
    return int(match.group(1))


class TestFail(Exception):
    pass


class SerialLog:
    def __init__(self, port):
        self.port = port
        self.lines = []
        self.lock = threading.Lock()
        self.stop = False
        self.fd = None
        self.thread = threading.Thread(target=self.run, daemon=True)

    def start(self):
        self.thread.start()

    def close(self):
        self.stop = True
        self.thread.join(timeout=2)
        if self.fd is not None:
            os.close(self.fd)
            self.fd = None

    def mark(self):
        with self.lock:
            return len(self.lines)

    def count(self, needle, start):
        with self.lock:
            return sum(needle in line for line in self.lines[start:])

    def wait_for(self, needle, timeout, start):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if self.count(needle, start):
                return True
            time.sleep(0.05)
        return False

    def absent_for(self, needle, duration, start):
        deadline = time.monotonic() + duration
        while time.monotonic() < deadline:
            if self.count(needle, start):
                return False
            time.sleep(0.05)
        return self.count(needle, start) == 0

    def tail(self, count=40):
        with self.lock:
            return "\n".join(self.lines[-count:])

    def port_moved(self):
        if self.fd is None:
            return False
        try:
            current = os.stat(self.port)
            held = os.fstat(self.fd)
        except OSError:
            return True
        return current.st_ino != held.st_ino or current.st_rdev != held.st_rdev

    def drop_port(self, poll):
        if self.fd is None:
            return
        try:
            poll.unregister(self.fd)
        except (KeyError, ValueError):
            pass
        os.close(self.fd)
        self.fd = None

    def run(self):
        # poll timing out means the port is idle. A zero-length read means the
        # device is gone; leaving that fd open misses every later line.
        pending = b""
        poll = select.poll()
        while not self.stop:
            if self.fd is None:
                try:
                    self.fd = open_serial(self.port)
                    poll.register(self.fd, select.POLLIN | select.POLLERR | select.POLLHUP)
                except OSError:
                    time.sleep(0.2)
                    continue
            events = poll.poll(200)
            if not events:
                # The old fd stays quiet across a re-enumeration. If the by-id
                # node now points somewhere else, this fd will never see the image.
                if self.port_moved():
                    self.drop_port(poll)
                continue
            try:
                chunk = os.read(self.fd, 4096)
            except BlockingIOError:
                continue
            except OSError:
                self.drop_port(poll)
                continue
            if chunk == b"":
                self.drop_port(poll)
                continue
            pending += chunk
            while b"\n" in pending:
                line, pending = pending.split(b"\n", 1)
                text = line.decode("utf-8", "replace").strip("\r")
                with self.lock:
                    self.lines.append(text)


def open_serial(path):
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL | termios.B115200
    if hasattr(termios, "HUPCL"):
        attrs[2] &= ~termios.HUPCL
    attrs[3] = 0
    attrs[4] = termios.B115200
    attrs[5] = termios.B115200
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    return fd


def find_port():
    chosen = os.environ.get("PORT")
    if chosen:
        return os.path.realpath(chosen)
    by_id = Path("/dev/serial/by-id")
    if by_id.is_dir():
        for link in sorted(by_id.iterdir()):
            name = link.name.lower()
            if "waveshare" in name or "rp2040" in name or "pico" in name:
                return str(link)
    nodes = sorted(Path("/dev").glob("ttyACM*"))
    if nodes:
        return str(nodes[0])
    raise TestFail("no RP2040 serial port")


def wait_port():
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        try:
            return find_port()
        except TestFail:
            time.sleep(0.3)
    raise TestFail("serial port did not come back after USB flash")


def tag_of(frame):
    return frame[3] | (frame[4] << 8) | (frame[5] << 16)


def data_frame(offset, chunk):
    return bytes([
        OPCODE_DATA, 0,
        offset & 0xFF, (offset >> 8) & 0xFF, (offset >> 16) & 0xFF,
    ]) + chunk


class Board:
    def __init__(self, can, serial, poll_s):
        self.can = can
        self.serial = serial
        self.poll_s = poll_s
        self.step_name = "setup"

    def fail(self, why):
        raise TestFail(self.step_name + ": " + why)

    def step(self, name):
        self.step_name = name
        print(name, flush=True)

    def call(self, payload, timeout=2.0, attempts=4, tag=None):
        opcode = payload[0]
        deadline = time.monotonic() + timeout
        self.can.send(payload)
        sends_left = attempts
        while True:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return None
            wait = remaining if sends_left <= 1 else min(0.4, remaining)
            frame = self.can.recv(wait)
            if frame is None:
                sends_left -= 1
                if sends_left <= 0:
                    return None
                self.can.send(payload)
                continue
            if opcode == OPCODE_META and frame[0] == OPCODE_RESP_META:
                return frame
            if len(frame) < 6 or frame[2] != opcode:
                continue
            if tag is not None and tag_of(frame) != tag:
                continue
            return frame

    def expect(self, payload, status, timeout=2.0, attempts=4, tag=None):
        frame = self.call(payload, timeout, attempts, tag)
        if frame is None:
            self.fail("no reply, wanted status %d" % status)
        if frame[1] != status:
            self.fail("status %d, wanted %d, frame %s" % (frame[1], status, frame.hex()))
        return frame

    def expect_ack(self, payload, timeout=2.0, attempts=4, tag=0):
        frame = self.expect(payload, STATUS_OK, timeout, attempts, tag)
        if frame[0] != OPCODE_ACK:
            self.fail("expected ack, got opcode %d" % frame[0])
        return frame

    def expect_quiet(self, payload, timeout=0.4):
        if self.call(payload, timeout=timeout, attempts=1) is not None:
            self.fail("got a reply to a frame the bootloader should ignore")

    def expect_state(self, state):
        try:
            got = self.can.boot_state(timeout=2.0)
        except FlashFailed as error:
            self.fail(str(error))
        if got != state:
            self.fail("boot state %s, wanted %s" % (got, state))

    def expect_line(self, needle, seconds, start):
        if not self.serial.wait_for(needle, seconds, start):
            self.fail("missing serial: " + needle)

    def count_since(self, needle, start):
        return self.serial.count(needle, start)

    def reboot_into(self, state):
        try:
            self.can.reboot_into(state)
        except FlashFailed as error:
            self.fail(str(error))

    def flash_info(self, slot, size, crc):
        info0 = bytes([OPCODE_INFO, 0, 0, slot]) + struct.pack("<I", size)
        self.expect_ack(info0, tag=0)
        info1 = bytes([OPCODE_INFO, 0, 1]) + struct.pack("<I", crc) + b"\x00"
        self.expect_ack(info1, timeout=90, attempts=1, tag=1)

    def write_bytes(self, image, offset, count):
        end = offset + count
        while offset < end:
            room = 256 - (offset % 256)
            chunk = image[offset:offset + min(3, room, end - offset)]
            self.expect_ack(data_frame(offset, chunk), attempts=6, tag=offset)
            offset += len(chunk)
            if offset % 4096 < len(chunk):
                print("  staged %d / %d" % (offset, len(image)), flush=True)
        return offset

    def store(self, name, slot):
        image = (IMAGE_DIR / (name + ".bin")).read_bytes()
        state = BOOT_ACTIVE if slot == "active" else BOOT_BACKUP
        print("  storing %s (%d bytes)" % (name, len(image)), flush=True)
        try:
            self.can.ensure_await()
            self.can.flash(image, state)
        except FlashFailed as error:
            self.fail(str(error))

    def force_recover(self):
        start = self.serial.mark()
        self.reboot_into(BOOT_AWAIT)
        self.expect_line("Waiting for an image", 40, start)
        self.expect_state(BOOT_AWAIT)

    def soak(self, line):
        start = self.serial.mark()
        deadline = time.monotonic() + 3 * self.poll_s
        replied = False
        while time.monotonic() < deadline:
            try:
                self.can.boot_state(timeout=0.5)
                replied = True
                break
            except FlashFailed:
                pass
        if replied:
            self.fail("a running image answered GetBootState")
        if self.count_since("bootloader_start", start):
            self.fail("rebooted during soak")
        if self.count_since("Launching image", start):
            self.fail("launched during soak")
        if self.count_since(line, start) < 4:
            self.fail("printing stopped during soak")


def info_frame(slot, size):
    return bytes([OPCODE_INFO, 0, 0, slot]) + struct.pack("<I", size)


def load_bin(name):
    path = IMAGE_DIR / (name + ".bin")
    if not path.is_file():
        sys.exit("missing %s; run make test-bootloader" % path)
    return path.read_bytes()


def scenario(board, layout):
    dummy_size = layout["APP_VECTOR_OFFSET"] + 32
    slot_size = layout["SLOT_SIZE"]
    dummy = bytes([0xA5]) * dummy_size

    board.step("preamble: reach the flasher and reset metadata")
    try:
        board.can.ensure_await()
    except FlashFailed as error:
        board.fail(str(error))
    start = board.serial.mark()
    board.expect_ack(bytes([OPCODE_RESET, 0]), timeout=3, attempts=2)
    board.expect_line("bootloader_start", 40, start)
    board.expect_line("Waiting for an image", 40, start)
    board.expect_state(BOOT_AWAIT)

    board.step("1. clean boot, empty slots, and the flasher waiting")
    start = board.serial.mark()
    board.reboot_into(BOOT_ACTIVE)
    board.expect_line("Active image size is unusable", 40, start)
    board.expect_line("Backup image size is unusable", 40, start)
    board.expect_line("Bootloader listening on CAN", 40, start)
    board.expect_state(BOOT_AWAIT)

    board.step("2. GetBootState, unknown opcode, truncated command, ignored frames")
    board.expect_state(BOOT_AWAIT)
    board.expect(bytes([0x20, 0]), BAD_OPCODE)
    board.expect(bytes([OPCODE_REBOOT, 0, 0, 0]), BAD_DLC)
    board.expect(bytes([OPCODE_META, 0]), BAD_DLC)
    board.expect_quiet(bytes([OPCODE_GET_STATE]))
    board.expect_quiet(bytes([OPCODE_GET_STATE, STATUS_OK]))
    other = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    other.bind((board.can.iface,))
    other.send(CAN_FRAME.pack(0x123, 2, bytes([OPCODE_GET_STATE, 0]).ljust(8, b"\x00")))
    other.close()
    if board.can.recv(0.4) is not None:
        board.fail("a frame on another id got a boot reply")
    board.expect_state(BOOT_AWAIT)

    board.step("3. flash commands with no session, and short frames")
    board.expect(data_frame(0, b"\xA5"), NO_SESSION)
    board.expect(bytes([OPCODE_END, 0]), INCOMPLETE)
    board.expect(bytes([OPCODE_INFO, 0, 0]), BAD_DLC)
    board.expect(bytes([OPCODE_DATA, 0, 0, 0, 0]), BAD_DLC)
    board.expect(bytes([OPCODE_REBOOT, 0]) + struct.pack("<I", 99), BAD_STATE)
    board.expect(bytes([OPCODE_REBOOT, 0]) + struct.pack("<I", 3), BAD_STATE)
    board.expect_state(BOOT_AWAIT)

    board.step("4. bad FlashInfo values")
    board.expect(info_frame(BOOT_ACTIVE, 0), BAD_SIZE)
    board.expect(info_frame(BOOT_ACTIVE, layout["APP_VECTOR_OFFSET"] + 7), BAD_SIZE)
    board.expect(info_frame(BOOT_ACTIVE, slot_size + 1), BAD_SIZE)
    board.expect(info_frame(BOOT_AWAIT, dummy_size), BAD_STATE)
    board.expect(info_frame(3, dummy_size), BAD_STATE)
    board.expect(bytes([OPCODE_INFO, 0, 2]) + b"\x00" * 5, BAD_SEQ)
    board.expect(bytes([OPCODE_INFO, 0, 1]) + struct.pack("<I", 0) + b"\x00", BAD_SEQ)

    board.step("5. good FlashInfo for Active")
    start = board.serial.mark()
    board.flash_info(BOOT_ACTIVE, dummy_size, 0)
    board.expect_line("Erasing staging for Active", 20, start)

    board.step("6. bad FlashData on an open session, then the cursor still advances")
    board.expect(bytes([OPCODE_DATA, 0, 0, 0, 0]), BAD_DLC)
    board.expect(data_frame(3, b"\xA5"), BAD_OFFSET)
    board.expect_ack(data_frame(0, dummy[:3]), tag=0)
    board.expect(data_frame(0, dummy[:3]), ALREADY, tag=0)
    board.expect(data_frame(6, b"\xA5"), BAD_OFFSET)
    cursor = board.write_bytes(dummy, 3, dummy_size - 2 - 3)
    board.expect(data_frame(cursor, b"\xA5\xA5\xA5"), BAD_SIZE)
    cursor = board.write_bytes(dummy, cursor, dummy_size - cursor)
    if cursor != dummy_size:
        board.fail("dummy cursor did not reach the end")

    board.step("7. non-flash commands still work with a session open")
    board.expect_state(BOOT_AWAIT)
    board.expect(bytes([0x20, 0]), BAD_OPCODE)
    meta = board.expect(bytes([OPCODE_META, 0, 0, 0]), STATUS_OK)
    if meta[0] != OPCODE_RESP_META or struct.unpack_from("<I", meta, 4)[0] != 0x534F4342:
        board.fail("GetBootMeta did not return the magic")
    board.expect(bytes([OPCODE_META, 0, 1, 0]), BAD_OFFSET)

    board.step("8. part of an image, early FlashEnd, bad FlashInfo leaves the session")
    board.flash_info(BOOT_ACTIVE, dummy_size, 0)
    cursor = board.write_bytes(dummy, 0, 256)
    board.expect(bytes([OPCODE_END, 0]), INCOMPLETE)
    board.expect(info_frame(BOOT_ACTIVE, 10), BAD_SIZE)
    board.expect_ack(data_frame(cursor, dummy[cursor:cursor + 3]), tag=cursor)

    board.step("9. reboot to AwaitFlash drops the session")
    start = board.serial.mark()
    board.reboot_into(BOOT_AWAIT)
    board.expect_line("Waiting for an image", 40, start)
    board.expect(data_frame(0, b"\xA5"), NO_SESSION)

    board.step("10. good FlashInfo for Active again")
    board.flash_info(BOOT_ACTIVE, dummy_size, 0)

    board.step("11. one small good chunk")
    board.expect_ack(data_frame(0, dummy[:3]), tag=0)

    board.step("12. FlashInfo for Backup resets the cursor")
    start = board.serial.mark()
    board.flash_info(BOOT_BACKUP, dummy_size, 0x12345678)
    board.expect_line("Erasing staging for Backup", 20, start)
    board.expect(data_frame(16, b"\xA5"), BAD_OFFSET)

    board.step("13. all the dummy bytes, with the CRC from step 12")
    board.write_bytes(dummy, 0, dummy_size)

    board.step("14. FlashEnd fails the CRC and clears the session")
    board.expect(bytes([OPCODE_END, 0]), BAD_CRC, timeout=60, attempts=1)
    board.expect(data_frame(0, b"\xA5"), NO_SESSION)

    board.step("15. matching CRC with a bad vector table, then an Active image sent to Backup")
    board.flash_info(BOOT_ACTIVE, dummy_size, crc32(dummy))
    board.write_bytes(dummy, 0, dummy_size)
    board.expect(bytes([OPCODE_END, 0]), BAD_IMAGE, timeout=60, attempts=1)
    board.expect(data_frame(0, b"\xA5"), NO_SESSION)
    linked = load_bin("active_bad")
    board.flash_info(BOOT_BACKUP, len(linked), crc32(linked))
    board.write_bytes(linked, 0, len(linked))
    board.expect(bytes([OPCODE_END, 0]), BAD_IMAGE, timeout=60, attempts=1)
    board.expect(data_frame(0, b"\xA5"), NO_SESSION)

    board.step("16. reboot into Backup with nothing stored")
    start = board.serial.mark()
    board.reboot_into(BOOT_BACKUP)
    board.expect_line("Backup image size is unusable", 40, start)
    board.expect_state(BOOT_AWAIT)

    board.step("17. reboot into Active, then Backup also fails")
    start = board.serial.mark()
    board.reboot_into(BOOT_ACTIVE)
    board.expect_line("Active image size is unusable", 40, start)
    board.expect_line("Backup image size is unusable", 40, start)
    board.expect_state(BOOT_AWAIT)

    board.step("18. a software reboot does not consume an attempt")
    board.store("active_good", "active")
    start = board.serial.mark()
    board.reboot_into(BOOT_ACTIVE)
    board.expect_line("hello world", 60, start)
    board.force_recover()
    second = board.serial.mark()
    board.reboot_into(BOOT_ACTIVE)
    board.expect_line("hello world", 60, second)
    if board.count_since("Launching image", start) != 2:
        board.fail("expected two launches")
    if board.count_since("watchdog failures", start) or board.count_since("CAN poll failures", start):
        board.fail("attempt was consumed")
    board.force_recover()

    board.step("19. Active watchdog exhaustion with an empty Backup")
    board.store("active_bad", "active")
    start = board.serial.mark()
    board.reboot_into(BOOT_ACTIVE)
    board.expect_line("Active image watchdog failures: 3", 120, start)
    board.expect_line("Backup image size is unusable", 40, start)
    # "Launching image" is printed in the packet this USB controller drops when
    # the jump disconnects. The next boot's watchdog line is the attempt count.
    if board.count_since("Watchdog reset the image", start) != 2:
        board.fail("expected two watchdog resets before the third failure")
    if board.count_since("hello world", start) < 1:
        board.fail("active_bad did not print")
    board.expect_state(BOOT_AWAIT)

    board.step("20. Backup watchdog exhaustion does not launch Active")
    board.store("backup_bad", "backup")
    start = board.serial.mark()
    board.reboot_into(BOOT_BACKUP)
    board.expect_line("Backup image watchdog failures: 3", 120, start)
    board.expect_line("Bootloader listening on CAN", 40, start)
    if board.count_since("Watchdog reset the image", start) != 2:
        board.fail("expected two watchdog resets before the third failure")
    if board.count_since("goodbye world", start) < 1:
        board.fail("backup_bad did not print")
    if board.count_since("hello world", start) != 0:
        board.fail("Active was launched")
    board.expect_state(BOOT_AWAIT)

    board.step("21. Active fails three times, then Backup fails three times")
    board.store("backup_bad", "backup")
    board.store("active_bad", "active")
    start = board.serial.mark()
    board.reboot_into(BOOT_ACTIVE)
    board.expect_line("Active image watchdog failures: 3", 120, start)
    board.expect_line("Backup image watchdog failures: 3", 180, start)
    board.expect_line("Bootloader listening on CAN", 40, start)
    if board.count_since("Watchdog reset the image", start) != 4:
        board.fail("expected four watchdog resets")
    board.expect_state(BOOT_AWAIT)

    board.step("22. Active fails, Backup runs through a soak")
    board.store("backup_good", "backup")
    board.store("active_bad", "active")
    start = board.serial.mark()
    board.reboot_into(BOOT_ACTIVE)
    board.expect_line("Active image watchdog failures: 3", 120, start)
    board.expect_line("goodbye world", 60, start)
    board.soak("goodbye world")

    board.step("23. RebootInto AwaitFlash returns to the flasher")
    board.force_recover()

    board.step("24. no CAN poll fails Active three times, then Backup runs")
    board.store("active_nocan", "active")
    start = board.serial.mark()
    board.reboot_into(BOOT_ACTIVE)
    board.expect_line("Active image CAN poll failures: 3", 90, start)
    if board.count_since("CAN poll timed out", start) < 2:
        board.fail("missing poll-timeout attempts")
    board.expect_line("goodbye world", 60, start)
    stable = board.serial.mark()
    if not board.serial.absent_for("bootloader_start", 10, stable):
        board.fail("backup did not stay up")

    board.step("25. RebootInto AwaitFlash, flash active_good, and soak")
    board.force_recover()
    board.store("active_good", "active")
    start = board.serial.mark()
    board.reboot_into(BOOT_ACTIVE)
    board.expect_line("hello world", 60, start)
    board.soak("hello world")

    board.step("26. an image that polled, then stopped, returns to the flasher")
    board.force_recover()
    board.store("active_dropcan", "active")
    start = board.serial.mark()
    board.reboot_into(BOOT_ACTIVE)
    board.expect_line("CAN poll timed out", 40, start)
    board.expect_line("Waiting for an image", 40, start)
    if board.count_since("CAN poll failures", start):
        board.fail("a poll that had been running consumed an attempt")
    if board.count_since("Watchdog reset the image", start):
        board.fail("the hardware watchdog fired instead of the poll check")
    board.expect_state(BOOT_AWAIT)


def open_bootloader():
    """Find the bootloader, asking a running image to reboot into it once."""
    requested = os.environ.get("CAN_IFACE") or None
    try:
        return connect(requested)
    except FlashFailed:
        pass
    names = [requested] if requested else up_can_interfaces()
    payload = bytes([OPCODE_REBOOT, 0]) + struct.pack("<I", BOOT_AWAIT)
    for name in names:
        board = CanBoot(name)
        try:
            board.exchange(payload, OPCODE_REBOOT, 0, timeout=2.0, attempts=1)
            time.sleep(1.0)
            board.boot_state(timeout=2.0)
        except FlashFailed:
            board.close()
            continue
        print("bootloader answered on %s" % name, flush=True)
        return board
    raise FlashFailed("bootloader did not answer")


def main():
    if crc32(b"123456789") != 0xCBF43926:
        sys.exit("host crc32 does not match the bootloader")
    poll_ms = macro("SOC_CAN_POLL_TIMEOUT_MS")
    if poll_ms >= macro("SOC_WATCHDOG_TIMEOUT_MS"):
        sys.exit("SOC_CAN_POLL_TIMEOUT_MS must be shorter than the watchdog")
    layout = load_layout()
    for name, base in (
        ("active_good", layout["ACTIVE_ADDR"]),
        ("active_bad", layout["ACTIVE_ADDR"]),
        ("active_nocan", layout["ACTIVE_ADDR"]),
        ("active_dropcan", layout["ACTIVE_ADDR"]),
        ("backup_good", layout["BACKUP_ADDR"]),
        ("backup_bad", layout["BACKUP_ADDR"]),
    ):
        image_can_launch(load_bin(name), base, layout)
    try:
        image_can_launch(load_bin("active_bad"), layout["BACKUP_ADDR"], layout)
    except ValueError:
        pass
    else:
        sys.exit("active_bad is launchable at the Backup address")
    if not up_can_interfaces() and not os.environ.get("CAN_IFACE"):
        sys.exit("no CAN interface is up")

    print("USB-flashing the bootloader", flush=True)
    env = os.environ.copy()
    for key in ("MAKEFLAGS", "MAKELEVEL", "MFLAGS"):
        env.pop(key, None)
    subprocess.run(["make", "bl-build"], cwd=str(ROOT), env=env, check=True)
    port = wait_port()
    serial = SerialLog(port)
    serial.start()
    print("serial %s" % port, flush=True)
    try:
        can = open_bootloader()
    except FlashFailed as error:
        serial.close()
        sys.exit("%s\n--- serial ---\n%s" % (error, serial.tail()))
    board = Board(can, serial, poll_ms / 1000.0)
    try:
        scenario(board, layout)
    except TestFail as error:
        print("FAIL %s\n--- serial ---\n%s" % (error, serial.tail()), file=sys.stderr)
        return 1
    except FlashFailed as error:
        print("FAIL %s\n--- serial ---\n%s" % (error, serial.tail()), file=sys.stderr)
        return 1
    finally:
        can.close()
        serial.close()
    print("\nPASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
