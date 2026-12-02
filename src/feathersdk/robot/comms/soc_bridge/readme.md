# SOC Bridge

Firmware on the Waveshare RP2040-Zero that bridges CAN to the SOC board I2C bus (INA + BQ),
and optionally drives a `GATE` pin for remote power disable.

## Communication Protocol

CAN ID: `0x601` (commands and responses use the same standard 11-bit ID)  
Bitrate: 1 Mbit

| Direction | Layout |
|-----------|--------|
| Command   | `[cmd, status, …]` with `status = 0` (`CMD_SENT`) |
| Response  | `[cmd, status, …]` — `status = 1` (`OK`), or `> 1` for an error |

Command DLC may be any length **≥ the minimum for that command**; extra bytes are ignored.
Response DLC is always **8**, with unused bytes set to `0`.
Responses echo the request `cmd`. Frames with `status != 0` are ignored (so TX loopback is not re-handled).

Opcode and status values are defined in `quill_defs/defs/soc_bridge.py` (and generated headers under `src/qdefs/`).

### Commands

**`READ_REGISTER` (0)** — read 2 bytes from an I2C slave register  
- Min DLC: 4  
- cmd: `[0, 0, slave_addr, reg_addr]`  
- resp: `[0, status, slave_addr, reg_addr, val_a, val_b, 0, 0]`

**`WRITE_REGISTER` (1)** — write 2 bytes to an I2C slave register  
- Min DLC: 6  
- cmd: `[1, 0, slave_addr, reg_addr, val_a, val_b]`  
- resp: `[1, status, slave_addr, reg_addr, val_a, val_b, 0, 0]`

**`GATE_SET` (2)** — set gate output  
- Min DLC: 3  
- cmd: `[2, 0, gate_state]`  
- resp: `[2, status, 0, 0, 0, 0, 0, 0]`  
- Any `gate_state > 0` becomes enable (`1`); `0` is disable.

**`GATE_GET` (3)** — read gate output  
- Min DLC: 2  
- cmd: `[3, 0]`  
- resp: `[3, status, gate_state, 0, 0, 0, 0, 0]`

### Status codes

| Value | Name |
|------:|------|
| 0 | `CMD_SENT` (commands only) |
| 1 | `OK` |
| 2 | `BAD_DLC` |
| 3 | `BAD_OPERATION` |
| 4 | `I2C_DATA_TOO_LONG` |
| 5 | `I2C_ADDRESS_NACK` |
| 6 | `I2C_DATA_NACK` |
| 7 | `I2C_OTHER_ERROR` |
| 8 | `I2C_SHORT_READ` |

### Notes

* Firmware does not validate slave addresses or register numbers — do that on the host.
* `val_a` / `val_b` are the first/second bytes on the I2C wire (endianness is device-specific).
* Struct layouts: `feathersdk/quill_defs/defs/soc_bridge.py`.
* Host bring-up script: `soc_test.py` (SocketCAN).

## CAN bootloader

The bootloader is USB-flashed once and then stays at the start of flash. Application updates go over CAN, on standard ID `0x610` at 1 Mbit, using the same 8-byte `[opcode, status, …]` shape as the bridge. The bridge protocol stays on `0x601`. A running application answers `GetBootState`, `GetBootMeta`, and `RebootInto` on `0x610`, and refuses flash commands with `NotInBootloader`.

`make bl-build` USB-flashes the bootloader only and does not write an application. `make build` compiles the Active image and sends it over SocketCAN (the interface the bootloader answers on, or `CAN_IFACE` when set). `make build-backup` links that application for the Backup slot and sends it the same way. USB-flashing an application linked at `0x10000000` erases the bootloader.

```
0x10000000  128KB  bootloader (USB only; CAN flash never erases this)
0x10020000    8KB  two metadata sectors; the newer valid record wins
0x10022000  636KB  Backup image, linked for this address
0x100C1000  636KB  Active image, linked for this address
0x10160000  636KB  staging
0x101FF000    4KB  EEPROM, never erased
```

The bootloader jumps to the vector table at slot `+0x3000`. It does not run the image's boot2 or the Arduino OTA stub. An image is launched only when its CRC matches, its stack pointer and reset vector are inside the slot it was linked for, and the bytes contain `fw_socbridge`. A CRC failure falls back immediately. A watchdog reset counts as an attempt; the third failure of Active selects Backup, and the third failure of Backup waits for a new image. The watchdog is 8 seconds. The application re-arms it from a constructor and on every loop. A requested reboot is a software reset, so it is not counted as an attempt.

Download goes to staging. The destination slot is erased only after the staged CRC and vector check pass, and the boot record is written only after the copy matches that CRC. Losing power while staging is filling leaves the previous slot bootable. Losing power during the copy leaves the other slot, or the bootloader waiting for another transfer. The boot record is written to the inactive 4KB sector and checked by readback before the old sector is eligible to be replaced.

Flash commands are stop-and-wait. `FlashInfo` is two frames (slot and size, then CRC). The CRC frame erases staging and its reply can take several seconds; the host waits for that reply instead of sending it again. `FlashData` carries 1–3 bytes plus a 24-bit offset. Responses echo that offset, or the `FlashInfo` sequence, so a late retry is not mistaken for the next chunk. A retry of a chunk that is already stored is acknowledged and is not programmed again.

| Opcode | Value | Use |
|-------:|------:|-----|
| RespError | 0 | `[0, status, opcode, tag0, tag1, tag2, 0, 0]` |
| RespAck | 1 | `[1, 1, opcode, tag0, tag1, tag2, 0, 0]` |
| GetBootState | 2 | response `[3, 1, state u32, …]` |
| RebootInto | 4 | `[4, 0, state u32]` then reboot |
| FlashInfo | 5 | seq 0: `[5, 0, 0, slot, size u32]`; seq 1: `[5, 0, 1, crc u32, 0]` |
| FlashData | 6 | `[6, 0, off0, off1, off2, data…]` |
| FlashEnd | 7 | commit the staged image; does not reboot |
| GetBootMeta | 8 | `[8, 0, offset u16]` reads 4 bytes of the record |
| ResetBootMeta | 10 | bootloader only; fresh AwaitFlash record, then reboot |

`slot` / boot state: Active `0`, Backup `1`, AwaitFlash `2`. Status codes are in `quill_defs/defs/socboot.py`. Gate pin 6 is held high while the bootloader runs, so robot power stays on during a flash. The bootloader does not reboot the board because CAN is quiet.
