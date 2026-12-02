#!/usr/bin/env python3
"""Checks the host packer against the firmware's boot-record layout."""

import struct
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

HOST = Path(__file__).resolve().parent
sys.path.insert(0, str(HOST))

from soc_image import (  # noqa: E402
    FW_MARKER,
    META_SIZE,
    UF2_FAMILY_RP2040,
    UF2_MAGIC_END,
    UF2_MAGIC_START0,
    build_factory,
    build_uf2,
    crc32,
    image_can_launch,
    load_layout,
    unpack_meta,
)


class SocImageTest(unittest.TestCase):
    def test_layout_and_marker(self):
        layout = load_layout()
        self.assertEqual(layout["ACTIVE_ADDR"], 0x100C1000)
        self.assertEqual(layout["BACKUP_ADDR"], 0x10022000)
        self.assertEqual(layout["SLOT_SIZE"], 0x9F000)
        self.assertLessEqual(layout["BOOTLOADER_SIZE"], layout["META_ADDR"] - layout["FLASH_BASE"])

    def test_firmware_record_matches_python(self):
        binary = HOST.parent / "bin" / "test_boot_rules"
        source = HOST / "test_boot_rules.cpp"
        binary.parent.mkdir(exist_ok=True)
        subprocess.check_call([
            "g++", "-std=c++17", "-Wall", "-Wextra", "-Werror",
            "-I", str(HOST.parent / "shared"),
            str(source), "-o", str(binary),
        ])
        with tempfile.TemporaryDirectory() as tmp:
            record_path = Path(tmp) / "meta.bin"
            subprocess.check_call([str(binary), str(record_path)])
            meta = unpack_meta(record_path.read_bytes())
        self.assertTrue(meta["crc_ok"])
        self.assertEqual(meta["seq"], 7)
        self.assertEqual(meta["active_size"], 0x1234)
        self.assertEqual(meta["active_crc"], 0xAABBCCDD)
        self.assertEqual(meta["boot_state"], 0)
        self.assertEqual(meta["last_boot_msg"], "factory")
        self.assertEqual(meta["bootloader_version"], 0x10000)

    def test_image_rules_and_factory_uf2(self):
        layout = load_layout()
        vector = layout["APP_VECTOR_OFFSET"]
        image = bytearray(b"\xFF" * (vector + 64))
        struct.pack_into("<II", image, vector, 0x20042000, (layout["ACTIVE_ADDR"] + vector + 8) | 1)
        image[vector + 16:vector + 16 + len(FW_MARKER)] = FW_MARKER
        image = bytes(image)
        image_can_launch(image, layout["ACTIVE_ADDR"], layout)
        with self.assertRaises(ValueError):
            image_can_launch(image, layout["BACKUP_ADDR"], layout)

        boot = b"\x00" * 256
        uf2 = build_factory(boot, image, layout)
        self.assertEqual(len(uf2) % 512, 0)
        self.assertEqual(struct.unpack_from("<I", uf2, 0)[0], UF2_MAGIC_START0)
        self.assertEqual(struct.unpack_from("<I", uf2, 28)[0], UF2_FAMILY_RP2040)
        self.assertEqual(struct.unpack_from("<I", uf2, 508)[0], UF2_MAGIC_END)
        # Metadata page carries a CRC the firmware will accept.
        meta_off = None
        pages = len(uf2) // 512
        for index in range(pages):
            block = uf2[index * 512:(index + 1) * 512]
            address = struct.unpack_from("<I", block, 12)[0]
            if address == layout["META_ADDR"]:
                meta_off = block[32:32 + META_SIZE]
                break
        self.assertIsNotNone(meta_off)
        meta = unpack_meta(meta_off)
        self.assertTrue(meta["crc_ok"])
        self.assertEqual(meta["active_size"], len(image))
        self.assertEqual(meta["active_crc"], crc32(image))
        self.assertEqual(meta["boot_state"], 0)

    def test_uf2_rejects_a_short_page_address(self):
        with self.assertRaises(ValueError):
            build_uf2([(0x10000001, b"\x00" * 16)])


if __name__ == "__main__":
    unittest.main()
