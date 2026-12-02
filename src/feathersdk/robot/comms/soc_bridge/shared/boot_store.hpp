#pragma once

#include "crc32.hpp"
#include "flash_layout.hpp"
#include "../src/qdefs/socboot_qdef.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

// CRC covers every byte before meta_crc, so that field has to stay last.
static_assert(offsetof(SocBootMeta, meta_crc) + sizeof(uint32_t) == sizeof(SocBootMeta), "crc must be the last field");
static_assert(sizeof(SocBootMeta) == 128u, "boot record size changed; update the host packer");
static_assert(sizeof(SocBootMeta) <= 256u, "boot record must fit in one flash page");

inline bool meta_valid(const SocBootMeta& meta) {
    if (meta.magic != SOC_BOOT_META_MAGIC) return false;
    const uint32_t actual = crc32_bytes(&meta, offsetof(SocBootMeta, meta_crc));
    return actual == meta.meta_crc;
}

// 0 or 1 is the sector to trust. -1 means neither copy is intact.
// A signed sequence delta still picks the newer copy after uint32 wraps.
inline int newer_meta_sector(const SocBootMeta& first, const SocBootMeta& second) {
    const bool first_ok = meta_valid(first);
    const bool second_ok = meta_valid(second);
    if (first_ok && second_ok) {
        return (static_cast<int32_t>(first.seq - second.seq) >= 0) ? 0 : 1;
    }
    if (first_ok) return 0;
    if (second_ok) return 1;
    return -1;
}

inline char* boot_meta_msg(SocBootMeta& meta) {
    return reinterpret_cast<char*>(meta.last_boot_msg);
}

inline void set_meta_message(SocBootMeta& meta, const char* msg) {
    memset(meta.last_boot_msg, 0, SOC_LAST_BOOT_MSG_LEN);
    if (msg == nullptr) return;
    strncpy(boot_meta_msg(meta), msg, SOC_LAST_BOOT_MSG_LEN - 1u);
    meta.last_boot_msg[SOC_LAST_BOOT_MSG_LEN - 1u] = 0;
}

// Fills meta_crc. Does not assign seq; the flash writer does that.
inline void seal_meta(SocBootMeta& meta) {
    meta.meta_crc = crc32_bytes(&meta, offsetof(SocBootMeta, meta_crc));
}

// The current record, or a zeroed record when both sectors are invalid.
SocBootMeta read_boot_meta();

// Writes a new sector. Assigns the next sequence and the CRC. The previous
// valid sector is left in place, so a power loss during the write keeps it.
// False means the new sector did not read back; the previous one is unchanged.
bool write_boot_meta(SocBootMeta meta);

// Read-modify-write of the boot state and, when msg is set, the message.
bool set_boot_state(uint32_t state, const char* msg = nullptr);

// Software reset. Does not set the watchdog-reset flag, so it is not an attempt.
[[noreturn]] void reboot_soc();
