#include "rp2040_flash.hpp"

#include <Arduino.h>
#include <hardware/flash.h>
#include <hardware/sync.h>
#include <string.h>

static_assert(FLASH_PAGE_SIZE == PAGE_SIZE, "flash page size changed");
static_assert(FLASH_SECTOR_SIZE == SECTOR_SIZE, "flash sector size changed");
static_assert(XIP_BASE == FLASH_BASE, "XIP base changed");

static bool inside(uint32_t base, uint32_t len, uint32_t addr, uint32_t size) {
    return size != 0u && size <= len && addr >= base && (addr - base) <= (len - size);
}

// True when [addr, addr + size) sits entirely in metadata or in the three image slots.
static bool flash_range_allowed(uint32_t addr, uint32_t size) {
    if (inside(META_ADDR, META_SIZE, addr, size)) return true;
    return inside(BACKUP_ADDR, EEPROM_ADDR - BACKUP_ADDR, addr, size);
}

bool rp_flash_erase(uint32_t addr, uint32_t size) {
    if ((addr % SECTOR_SIZE) != 0u || (size % SECTOR_SIZE) != 0u) return false;
    if (!flash_range_allowed(addr, size)) return false;

    const uint32_t end = addr + size;
    for (uint32_t at = addr; at < end;) {
        uint32_t chunk = SECTOR_SIZE;
        // One block erase is much faster than sixteen sector erases, and doing
        // it as its own call lets interrupts run between blocks.
        if ((at % FLASH_BLOCK_SIZE) == 0u && at + FLASH_BLOCK_SIZE <= end) chunk = FLASH_BLOCK_SIZE;
        const uint32_t irq = save_and_disable_interrupts();
        flash_range_erase(at - XIP_BASE, chunk);
        restore_interrupts(irq);
        at += chunk;
    }

    const volatile uint32_t* const head = reinterpret_cast<const volatile uint32_t*>(addr);
    const volatile uint32_t* const tail = reinterpret_cast<const volatile uint32_t*>(end - sizeof(uint32_t));
    return *head == 0xFFFFFFFFu && *tail == 0xFFFFFFFFu;
}

bool rp_flash_program(uint32_t addr, const uint8_t* data, uint32_t size) {
    if (data == nullptr || size == 0u || (addr % PAGE_SIZE) != 0u) return false;
    const uint32_t padded = (size + PAGE_SIZE - 1u) & ~(PAGE_SIZE - 1u);
    if (!flash_range_allowed(addr, padded)) return false;

    static uint8_t ram[PAGE_SIZE] __attribute__((aligned(4)));
    for (uint32_t off = 0; off < size; off += PAGE_SIZE) {
        uint32_t chunk = size - off;
        if (chunk > PAGE_SIZE) chunk = PAGE_SIZE;
        memset(ram, 0xFF, PAGE_SIZE);
        memcpy(ram, data + off, chunk);

        const uint32_t at = addr + off;
        const uint32_t irq = save_and_disable_interrupts();
        flash_range_program(at - XIP_BASE, ram, PAGE_SIZE);
        restore_interrupts(irq);
        if (memcmp(reinterpret_cast<const void*>(at), ram, PAGE_SIZE) != 0) return false;
    }
    return true;
}
