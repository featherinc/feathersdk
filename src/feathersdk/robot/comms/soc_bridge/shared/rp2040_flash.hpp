#pragma once

#include "flash_layout.hpp"

#include <stdint.h>

// Erase and program flash outside the bootloader. Both refuse a range that
// touches the bootloader or the EEPROM sector. Program pads a short tail to a
// 256-byte page with 0xFF and checks the programmed bytes by reading them back.
bool rp_flash_erase(uint32_t addr, uint32_t size);
bool rp_flash_program(uint32_t addr, const uint8_t* data, uint32_t size);
