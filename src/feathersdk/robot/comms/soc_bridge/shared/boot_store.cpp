#include "boot_store.hpp"

#include "rp2040_flash.hpp"

#include <Arduino.h>
#include <hardware/structs/scb.h>
#include <hardware/watchdog.h>
#include <string.h>

static SocBootMeta read_sector(int index) {
    SocBootMeta meta;
    const uint32_t addr = META_ADDR + static_cast<uint32_t>(index) * SECTOR_SIZE;
    memcpy(&meta, reinterpret_cast<const void*>(addr), sizeof(meta));
    return meta;
}

static bool write_sector(int index, const SocBootMeta& meta) {
    uint8_t page[PAGE_SIZE];
    memset(page, 0xFF, sizeof(page));
    memcpy(page, &meta, sizeof(meta));

    const uint32_t addr = META_ADDR + static_cast<uint32_t>(index) * SECTOR_SIZE;
    if (!rp_flash_erase(addr, SECTOR_SIZE)) return false;
    if (!rp_flash_program(addr, page, sizeof(meta))) return false;

    SocBootMeta back;
    memcpy(&back, reinterpret_cast<const void*>(addr), sizeof(back));
    return memcmp(&back, &meta, sizeof(meta)) == 0 && meta_valid(back);
}

SocBootMeta read_boot_meta() {
    const SocBootMeta first = read_sector(0);
    const SocBootMeta second = read_sector(1);
    const int chosen = newer_meta_sector(first, second);
    if (chosen == 0) return first;
    if (chosen == 1) return second;
    SocBootMeta empty;
    memset(&empty, 0, sizeof(empty));
    return empty;
}

bool write_boot_meta(SocBootMeta meta) {
    if (meta.magic != SOC_BOOT_META_MAGIC) return false;

    const SocBootMeta first = read_sector(0);
    const SocBootMeta second = read_sector(1);
    const int current = newer_meta_sector(first, second);
    const int dest = (current < 0) ? 0 : 1 - current;
    const uint32_t previous = (current < 0) ? 0u : (current == 0 ? first.seq : second.seq);
    meta.seq = previous + 1u;
    seal_meta(meta);

    if (write_sector(dest, meta)) return true;

    // One retry. The sector we just failed is the inactive one; the good copy is untouched.
    return write_sector(dest, meta);
}

bool set_boot_state(uint32_t state, const char* msg) {
    SocBootMeta meta = read_boot_meta();
    if (meta.magic != SOC_BOOT_META_MAGIC) return false;
    meta.boot_state = state;
    if (msg != nullptr) set_meta_message(meta, msg);
    Serial.print("Boot state ");
    Serial.print(state);
    if (msg != nullptr) {
        Serial.print(": ");
        Serial.println(msg);
    } else {
        Serial.println();
    }
    return write_boot_meta(meta);
}

[[noreturn]] void reboot_soc() {
    if (Serial) Serial.flush();
    watchdog_disable();
    // SYSRESETREQ, not the watchdog. A watchdog reboot would be counted as an image attempt.
    // The RP2040 watchdog reason bit stays set until power-on. watchdog_enable leaves a
    // magic in scratch[4], and watchdog_enable_caused_reboot() is that magic plus the
    // reason bit, so a software reset has to replace the magic or every later reboot
    // is counted as another watchdog attempt.
    watchdog_hw->scratch[4] = 0x50C0B007;
    scb_hw->aircr = (0x5FAu << 16) | (1u << 2);
    for (;;) {}
}
