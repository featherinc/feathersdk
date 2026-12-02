#!/usr/bin/env python3
"""Image, metadata, and UF2 helpers for the SOC CAN bootloader.

Layout numbers are read from flash_layout.hpp so a slot move fails here
instead of flashing a binary linked at the old address.
"""

import argparse
import binascii
import re
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
LAYOUT_HPP = ROOT / "shared" / "flash_layout.hpp"

FW_MARKER = b"fw_socbridge"
META_FMT = "<IIQQIIIQIIII64sI"
META_SIZE = struct.calcsize(META_FMT)

BOOT_ACTIVE = 0
BOOT_BACKUP = 1
BOOT_AWAIT = 2
BOOT_NAMES = {BOOT_ACTIVE: "active", BOOT_BACKUP: "backup", BOOT_AWAIT: "await"}

CAN_ID = 0x610
OPCODE_ERROR = 0
OPCODE_ACK = 1
OPCODE_GET_STATE = 2
OPCODE_RESP_STATE = 3
OPCODE_REBOOT = 4
OPCODE_INFO = 5
OPCODE_DATA = 6
OPCODE_END = 7

STATUS_OK = 1
STATUS_ALREADY = 7

UF2_MAGIC_START0 = 0x0A324655
UF2_MAGIC_START1 = 0x9E5D5157
UF2_MAGIC_END = 0x0AB16F30
UF2_FLAG_FAMILY = 0x00002000
UF2_FAMILY_RP2040 = 0xE48BFF56

SRAM_BASE = 0x20000000
SRAM_END = 0x20042000


def load_layout(path=LAYOUT_HPP):
    text = path.read_text()
    found = {}
    for name, value in re.findall(r"static_assert\((\w+) == (0x[0-9A-Fa-f]+)u", text):
        found[name] = int(value, 16)
    required = (
        "FLASH_BASE", "BOOTLOADER_SIZE", "APP_VECTOR_OFFSET", "META_ADDR",
        "BACKUP_ADDR", "ACTIVE_ADDR", "STAGING_ADDR", "SLOT_SIZE", "EEPROM_ADDR",
    )
    missing = [name for name in required if name not in found]
    if missing:
        raise ValueError("flash_layout.hpp is missing %s" % ", ".join(missing))
    marker = re.search(r'FW_MARKER\[\] = "([^"]+)"', text)
    if marker is None or marker.group(1).encode() != FW_MARKER:
        raise ValueError("firmware marker in flash_layout.hpp changed")
    return found


def crc32(data: bytes) -> int:
    return binascii.crc32(data) & 0xFFFFFFFF


def image_can_launch(image: bytes, link_base: int, layout) -> None:
    """Raise ValueError unless `image` can be launched at `link_base`."""
    vector = layout["APP_VECTOR_OFFSET"]
    slot = layout["SLOT_SIZE"]
    if len(image) < vector + 8 or len(image) > slot:
        raise ValueError("image length %d is outside the slot" % len(image))
    sp, reset = struct.unpack_from("<II", image, vector)
    if sp & 3 or sp < SRAM_BASE + 0x100 or sp > SRAM_END:
        raise ValueError("stack pointer 0x%08X is not usable" % sp)
    if (reset & 1) == 0:
        raise ValueError("reset vector 0x%08X is not thumb" % reset)
    entry = reset & ~1
    if entry < link_base + vector or entry >= link_base + len(image):
        raise ValueError("reset entry 0x%08X is outside the image linked at 0x%08X" % (entry, link_base))
    if FW_MARKER not in image:
        raise ValueError("image is missing the %s marker" % FW_MARKER.decode())


def pack_meta(*, state, active_size=0, active_crc=0, backup_size=0, backup_crc=0,
              message="factory image", seq=1, bootloader_version=0x0000000000010000):
    """Build one 128-byte boot record. `seq` is stored as given; the device assigns the next one."""
    msg = message.encode("ascii")[:63]
    raw = struct.pack(
        META_FMT,
        0x534F4342,
        seq,
        bootloader_version,
        0,
        active_size,
        active_crc,
        0,
        0,
        backup_size,
        backup_crc,
        0,
        state,
        msg,
        0,
    )
    if len(raw) != 128:
        raise AssertionError("boot record is %d bytes" % len(raw))
    sealed = raw[:-4] + struct.pack("<I", crc32(raw[:-4]))
    return sealed


def unpack_meta(raw: bytes):
    if len(raw) < META_SIZE:
        raise ValueError("boot record is short")
    fields = struct.unpack(META_FMT, raw[:META_SIZE])
    names = (
        "magic", "seq", "bootloader_version", "active_version", "active_size", "active_crc",
        "active_attempts", "backup_version", "backup_size", "backup_crc", "backup_attempts",
        "boot_state", "last_boot_msg", "meta_crc",
    )
    meta = dict(zip(names, fields))
    meta["last_boot_msg"] = meta["last_boot_msg"].split(b"\x00", 1)[0].decode("ascii", "replace")
    meta["crc_ok"] = crc32(raw[:META_SIZE - 4]) == meta["meta_crc"] and meta["magic"] == 0x534F4342
    return meta


def _uf2_block(address: int, chunk: bytes, index: int, count: int) -> bytes:
    if len(chunk) > 256:
        raise ValueError("UF2 payload is larger than 256 bytes")
    block = bytearray(512)
    struct.pack_into(
        "<IIIIIIII",
        block,
        0,
        UF2_MAGIC_START0,
        UF2_MAGIC_START1,
        UF2_FLAG_FAMILY,
        address,
        256,
        index,
        count,
        UF2_FAMILY_RP2040,
    )
    block[32:32 + len(chunk)] = chunk
    if len(chunk) < 256:
        block[32 + len(chunk):32 + 256] = b"\xFF" * (256 - len(chunk))
    struct.pack_into("<I", block, 508, UF2_MAGIC_END)
    return bytes(block)


def build_uf2(segments) -> bytes:
    """`segments` is a list of (flash address, bytes), concatenated in order."""
    pages = []
    for address, blob in segments:
        if address % 256:
            raise ValueError("UF2 segment 0x%08X is not page aligned" % address)
        for offset in range(0, len(blob), 256):
            pages.append((address + offset, blob[offset:offset + 256]))
    return b"".join(_uf2_block(addr, chunk, i, len(pages)) for i, (addr, chunk) in enumerate(pages))


def build_factory(boot: bytes, app: bytes, layout) -> bytes:
    """UF2 with the bootloader, a BootActive record, and the app."""
    boot_limit = layout["BOOTLOADER_SIZE"]
    if not boot or len(boot) > boot_limit:
        raise ValueError("bootloader is %d bytes; the reservation is %d" % (len(boot), boot_limit))
    # Pad the reservation so a USB install erases every sector the bootloader owns.
    boot = boot + (b"\xFF" * (boot_limit - len(boot)))
    image_can_launch(app, layout["ACTIVE_ADDR"], layout)
    meta = pack_meta(
        state=BOOT_ACTIVE,
        active_size=len(app),
        active_crc=crc32(app),
        message="factory image",
    )
    # The second metadata sector is left erased so only this record is valid.
    meta_bytes = meta + (b"\xFF" * (4096 - len(meta))) + (b"\xFF" * 4096)
    return build_uf2((
        (layout["FLASH_BASE"], boot),
        (layout["META_ADDR"], meta_bytes),
        (layout["ACTIVE_ADDR"], app),
    ))


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Build a USB factory image: bootloader, boot record, and Active app")
    parser.add_argument("--boot", type=Path, required=True)
    parser.add_argument("--app", type=Path, required=True)
    parser.add_argument("--uf2", type=Path, required=True)
    args = parser.parse_args(argv)
    uf2 = build_factory(args.boot.read_bytes(), args.app.read_bytes(), load_layout())
    args.uf2.parent.mkdir(parents=True, exist_ok=True)
    args.uf2.write_bytes(uf2)
    print("wrote %s (%d bytes)" % (args.uf2, len(uf2)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
