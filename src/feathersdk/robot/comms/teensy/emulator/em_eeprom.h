#pragma once

#include <stdint.h>

// Emulated EEPROM writing. Currently does nothing.
void eepromemu_flash_write(void* addr, const void* data, uint32_t len);

// Emulated EEPROM erasing. Currently does nothing.
void eepromemu_flash_erase_sector(void* addr);

// Get the emulated flash base address, malloc'ed on first call
uintptr_t get_emulated_flash_base_addr(void);

// Get the emulated reboot address, malloc'ed on first call
uintptr_t get_emulated_reboot_addr(void);
