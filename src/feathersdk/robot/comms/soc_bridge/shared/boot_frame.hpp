#pragma once

#include "../src/qdefs/socboot_qdef.h"

#include <stdint.h>
#include <string.h>

// Every response is 8 bytes. Byte 0 is the opcode and byte 1 is the status.
// Commands use status CmdSent, so a frame we transmitted ourselves is ignored.

// `tag` is echoed so the host can drop a stale reply. FlashData uses the chunk
// offset. FlashInfo uses the sequence byte. Other commands leave it zero.
inline void boot_frame_ack(uint8_t out[8], uint8_t opcode, uint32_t tag = 0) {
    memset(out, 0, 8);
    out[0] = SOC_BOOT_OPCODE_RespAck;
    out[1] = SOC_BOOT_STATUS_Ok;
    out[2] = opcode;
    out[3] = static_cast<uint8_t>(tag & 0xFFu);
    out[4] = static_cast<uint8_t>((tag >> 8) & 0xFFu);
    out[5] = static_cast<uint8_t>((tag >> 16) & 0xFFu);
}

inline void boot_frame_error(uint8_t out[8], uint8_t opcode, uint8_t status, uint32_t tag = 0) {
    memset(out, 0, 8);
    out[0] = SOC_BOOT_OPCODE_RespError;
    out[1] = status;
    out[2] = opcode;
    out[3] = static_cast<uint8_t>(tag & 0xFFu);
    out[4] = static_cast<uint8_t>((tag >> 8) & 0xFFu);
    out[5] = static_cast<uint8_t>((tag >> 16) & 0xFFu);
}

inline void boot_frame_state(uint8_t out[8], uint32_t state) {
    memset(out, 0, 8);
    out[0] = SOC_BOOT_OPCODE_RespBootState;
    out[1] = SOC_BOOT_STATUS_Ok;
    memcpy(out + 2, &state, sizeof(state));
}

inline void boot_frame_meta(uint8_t out[8], uint16_t offset, const uint8_t bytes[4]) {
    memset(out, 0, 8);
    out[0] = SOC_BOOT_OPCODE_RespBootMeta;
    out[1] = SOC_BOOT_STATUS_Ok;
    out[2] = static_cast<uint8_t>(offset & 0xFFu);
    out[3] = static_cast<uint8_t>((offset >> 8) & 0xFFu);
    memcpy(out + 4, bytes, 4);
}

inline uint32_t boot_load_u32(const uint8_t* data) {
    uint32_t value = 0;
    memcpy(&value, data, sizeof(value));
    return value;
}
