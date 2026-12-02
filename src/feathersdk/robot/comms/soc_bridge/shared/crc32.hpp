#pragma once

#include <stddef.h>
#include <stdint.h>

// CRC-32/ISO-HDLC. This is the value Python's binascii.crc32() returns.
inline uint32_t crc32_bytes(const void* data, size_t len) {
    static uint32_t table[256];
    static bool ready = false;
    if (!ready) {
        for (uint32_t i = 0; i < 256u; ++i) {
            uint32_t crc = i;
            for (uint32_t bit = 0; bit < 8u; ++bit) {
                crc = ((crc & 1u) != 0u) ? (0xEDB88320u ^ (crc >> 1)) : (crc >> 1);
            }
            table[i] = crc;
        }
        ready = true;
    }

    uint32_t crc = 0xFFFFFFFFu;
    const uint8_t* bytes = static_cast<const uint8_t*>(data);
    for (size_t i = 0; i < len; ++i) {
        crc = table[(crc ^ bytes[i]) & 0xFFu] ^ (crc >> 8);
    }
    return crc ^ 0xFFFFFFFFu;
}
