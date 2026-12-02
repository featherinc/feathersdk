#pragma once

#include <stdint.h>

// Flash map for the Waveshare RP2040-Zero (2MB, executes from 0x10000000).
//
//   0x10000000  128KB  bootloader, including boot2. USB-flashed. Never erased here.
//   0x10020000    8KB  boot metadata, two 4KB sectors, newest valid record wins.
//   0x10022000  636KB  Backup image. Linked for this address and executed here.
//   0x100C1000  636KB  Active image. Linked for this address and executed here.
//   0x10160000  636KB  Staging. Download target, copied to Active or Backup after it checks out.
//   0x101FF000    4KB  EEPROM reservation. Arduino-Pico owns this. Never erased here.
//
// The application vector table is not at the start of a slot. Arduino-Pico places
// boot2, a 12KB OTA stub, and a partition record first, and the vectors at +0x3000.
// The bootloader jumps to that table and does not run the image's boot2 or OTA stub.
// The stub in a relocated image would jump to 0x10003000, which is the bootloader.

constexpr uint32_t FLASH_BASE = 0x10000000u;
constexpr uint32_t FLASH_SIZE = 0x00200000u;
constexpr uint32_t SECTOR_SIZE = 0x1000u;
constexpr uint32_t PAGE_SIZE = 0x100u;

constexpr uint32_t EEPROM_SIZE = 0x1000u;
constexpr uint32_t BOOTLOADER_SIZE = 0x00020000u;
constexpr uint32_t META_SIZE = 0x2000u;

constexpr uint32_t EEPROM_ADDR = FLASH_BASE + FLASH_SIZE - EEPROM_SIZE;
constexpr uint32_t META_ADDR = FLASH_BASE + BOOTLOADER_SIZE;
constexpr uint32_t BACKUP_ADDR = META_ADDR + META_SIZE;

// 477 sectors remain, which divides evenly into three slots.
constexpr uint32_t IMAGE_AREA = EEPROM_ADDR - BACKUP_ADDR;
constexpr uint32_t SLOT_SECTORS = IMAGE_AREA / SECTOR_SIZE / 3u;
constexpr uint32_t SLOT_SIZE = SLOT_SECTORS * SECTOR_SIZE;
constexpr uint32_t ACTIVE_ADDR = BACKUP_ADDR + SLOT_SIZE;
constexpr uint32_t STAGING_ADDR = ACTIVE_ADDR + SLOT_SIZE;
constexpr uint32_t STAGING_SIZE = EEPROM_ADDR - STAGING_ADDR;

constexpr uint32_t APP_VECTOR_OFFSET = 0x3000u;

// Initial stack pointer is allowed to be this address. The stack grows down from it.
// Named so they do not collide with the Pico SDK's SRAM_BASE and SRAM_END macros.
constexpr uint32_t IMAGE_SRAM_BASE = 0x20000000u;
constexpr uint32_t IMAGE_SRAM_END = 0x20042000u;

// Present in every application image. A vector table alone is not enough: erased
// flash and a partial copy must not look launchable.
constexpr char FW_MARKER[] = "fw_socbridge";

static_assert(FLASH_BASE == 0x10000000u, "flash base changed");
static_assert(BOOTLOADER_SIZE == 0x20000u, "bootloader reservation changed; relink both images");
static_assert(APP_VECTOR_OFFSET == 0x3000u, "application vector offset changed");
static_assert(SLOT_SECTORS == 159u, "slot sector count changed");
static_assert(SLOT_SIZE == 0x9F000u, "slot size changed; relink the application");
static_assert(SLOT_SIZE % SECTOR_SIZE == 0u, "slot size must be whole sectors");
static_assert(SLOT_SIZE % PAGE_SIZE == 0u, "slot size must be whole flash pages");
static_assert(META_SIZE == 2u * SECTOR_SIZE, "metadata must be two sectors");
static_assert(META_ADDR == 0x10020000u, "metadata origin changed");
static_assert(BACKUP_ADDR == 0x10022000u, "backup origin changed; relink the application");
static_assert(ACTIVE_ADDR == 0x100C1000u, "active origin changed; relink the application");
static_assert(STAGING_ADDR == 0x10160000u, "staging origin changed");
static_assert(STAGING_SIZE == SLOT_SIZE, "staging and the image slots diverged");
static_assert(EEPROM_ADDR == 0x101FF000u, "eeprom reservation changed");
static_assert(STAGING_ADDR + STAGING_SIZE == EEPROM_ADDR, "staging must end at the EEPROM reservation");
static_assert(BACKUP_ADDR + SLOT_SIZE == ACTIVE_ADDR, "backup must end where active starts");
static_assert(APP_VECTOR_OFFSET % 256u == 0u, "vector table must be 256-byte aligned for VTOR");
static_assert(sizeof(FW_MARKER) == 13u, "marker length changed");
