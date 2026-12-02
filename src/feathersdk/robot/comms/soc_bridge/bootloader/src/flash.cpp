#include "flash.hpp"

#include "bootloader.hpp"
#include "can_boot.hpp"

#include "../shared/boot_frame.hpp"
#include "../shared/image_check.hpp"
#include "../shared/rp2040_flash.hpp"

#include <Arduino.h>
#include <stdio.h>
#include <string.h>

// Bytes land in staging a page at a time. The destination slot is erased only
// after the staged image matches its CRC and has a launchable vector table.
struct Session {
    bool open;
    bool have_size;
    uint32_t pending_slot;
    uint32_t pending_size;
    uint32_t slot;
    uint32_t size;
    uint32_t crc;
    uint32_t accepted;
    uint8_t page[PAGE_SIZE];
};

static Session session = {};

static void close_session() {
    session.open = false;
    session.accepted = 0;
    memset(session.page, 0xFF, sizeof(session.page));
}

static void reply(const uint8_t frame[8]) {
    if (!can_boot_write(frame)) Serial.println("CAN response was not accepted");
}

static void reply_error(uint8_t opcode, uint8_t status, const char* msg, uint32_t tag = 0) {
    Serial.println(msg);
    uint8_t frame[8];
    boot_frame_error(frame, opcode, status, tag);
    reply(frame);
}

static void reply_ack(uint8_t opcode, uint32_t tag = 0) {
    uint8_t frame[8];
    boot_frame_ack(frame, opcode, tag);
    reply(frame);
}

[[noreturn]] static void ack_and_reboot(uint8_t opcode) {
    reply_ack(opcode);
    delay(20);
    reboot_soc();
}

static void handle_flash_info(const uint8_t* data, uint8_t dlc) {
    if (dlc < 8u) {
        reply_error(SOC_BOOT_OPCODE_FlashInfo, SOC_BOOT_STATUS_BadDlc, "FlashInfo frame is short");
        return;
    }
    const uint8_t seq = data[2];
    if (seq == 0u) {
        const uint32_t slot = data[3];
        const uint32_t size = boot_load_u32(data + 4);
        if (slot != SOC_BOOT_STATE_BootActive && slot != SOC_BOOT_STATE_BootBackup) {
            reply_error(SOC_BOOT_OPCODE_FlashInfo, SOC_BOOT_STATUS_BadState, "FlashInfo slot is not Active or Backup");
            return;
        }
        if (size < APP_VECTOR_OFFSET + 8u || size > SLOT_SIZE) {
            reply_error(SOC_BOOT_OPCODE_FlashInfo, SOC_BOOT_STATUS_BadSize, "FlashInfo size is outside the slot");
            return;
        }
        // Kept aside until the CRC frame. Overwriting the live session here would
        // change the size of a transfer that is already accepting data.
        session.have_size = true;
        session.pending_slot = slot;
        session.pending_size = size;
        reply_ack(SOC_BOOT_OPCODE_FlashInfo, seq);
        return;
    }
    if (seq != 1u) {
        reply_error(SOC_BOOT_OPCODE_FlashInfo, SOC_BOOT_STATUS_BadSeq, "FlashInfo sequence is not 0 or 1");
        return;
    }
    if (!session.have_size) {
        reply_error(SOC_BOOT_OPCODE_FlashInfo, SOC_BOOT_STATUS_BadSeq, "FlashInfo CRC arrived before the size");
        return;
    }

    Serial.print("Erasing staging for ");
    Serial.println(session.pending_slot == SOC_BOOT_STATE_BootActive ? "Active" : "Backup");
    if (!rp_flash_erase(STAGING_ADDR, STAGING_SIZE)) {
        close_session();
        session.have_size = false;
        reply_error(SOC_BOOT_OPCODE_FlashInfo, SOC_BOOT_STATUS_FlashFail, "Staging erase failed");
        return;
    }

    session.slot = session.pending_slot;
    session.size = session.pending_size;
    session.crc = boot_load_u32(data + 3);
    session.accepted = 0;
    session.open = true;
    memset(session.page, 0xFF, sizeof(session.page));
    reply_ack(SOC_BOOT_OPCODE_FlashInfo, seq);
}

static void handle_flash_data(const uint8_t* data, uint8_t dlc) {
    if (dlc < 6u) {
        reply_error(SOC_BOOT_OPCODE_FlashData, SOC_BOOT_STATUS_BadDlc, "FlashData frame is short");
        return;
    }
    if (!session.open) {
        reply_error(SOC_BOOT_OPCODE_FlashData, SOC_BOOT_STATUS_NoSession, "FlashData without FlashInfo");
        return;
    }

    const uint32_t offset = static_cast<uint32_t>(data[2]) |
                            (static_cast<uint32_t>(data[3]) << 8) |
                            (static_cast<uint32_t>(data[4]) << 16);
    const uint32_t nbytes = static_cast<uint32_t>(dlc - 5u);
    const uint32_t end = offset + nbytes;
    // A lost ACK is retried. Programming the same bytes again would corrupt NOR flash,
    // so a chunk that is already in the accepted prefix is reported and not written.
    if (end <= session.accepted) {
        reply_error(SOC_BOOT_OPCODE_FlashData, SOC_BOOT_STATUS_Already, "FlashData chunk is already stored", offset);
        return;
    }
    if (offset != session.accepted) {
        reply_error(SOC_BOOT_OPCODE_FlashData, SOC_BOOT_STATUS_BadOffset, "FlashData chunk is not the next byte");
        return;
    }
    if (end > session.size) {
        reply_error(SOC_BOOT_OPCODE_FlashData, SOC_BOOT_STATUS_BadSize, "FlashData ran past the image size");
        return;
    }

    // A chunk may cross a flash page. Copy only to the end of the current page,
    // program that page, then put the rest at the start of the next one. Writing
    // past page[] and waiting for accepted to land on a boundary drops those bytes.
    const uint8_t* src = data + 5;
    uint32_t left = nbytes;
    while (left > 0u) {
        const uint32_t page_off = session.accepted & (PAGE_SIZE - 1u);
        uint32_t take = PAGE_SIZE - page_off;
        if (take > left) take = left;
        memcpy(session.page + page_off, src, take);
        session.accepted += take;
        src += take;
        left -= take;
        if ((session.accepted & (PAGE_SIZE - 1u)) == 0u) {
            const uint32_t at = STAGING_ADDR + (session.accepted - PAGE_SIZE);
            if (!rp_flash_program(at, session.page, PAGE_SIZE)) {
                close_session();
                reply_error(SOC_BOOT_OPCODE_FlashData, SOC_BOOT_STATUS_FlashFail, "Staging program failed");
                return;
            }
            memset(session.page, 0xFF, sizeof(session.page));
        }
    }
    if ((session.accepted % 4096u) < nbytes) {
        Serial.print("Staged ");
        Serial.print(session.accepted);
        Serial.print(" / ");
        Serial.println(session.size);
    }
    reply_ack(SOC_BOOT_OPCODE_FlashData, offset);
}

static uint8_t commit_image() {
    if ((session.accepted & (PAGE_SIZE - 1u)) != 0u) {
        const uint32_t at = STAGING_ADDR + (session.accepted & ~(PAGE_SIZE - 1u));
        if (!rp_flash_program(at, session.page, PAGE_SIZE)) return SOC_BOOT_STATUS_FlashFail;
    }

    const uint32_t dest = session.slot == SOC_BOOT_STATE_BootActive ? ACTIVE_ADDR : BACKUP_ADDR;
    const uint8_t* staged = reinterpret_cast<const uint8_t*>(STAGING_ADDR);
    if (crc32_bytes(staged, session.size) != session.crc) return SOC_BOOT_STATUS_BadCrc;
    if (!image_can_launch(staged, session.size, dest)) return SOC_BOOT_STATUS_BadImage;

    Serial.println("Copying staged image into its slot");
    if (!rp_flash_erase(dest, SLOT_SIZE)) return SOC_BOOT_STATUS_FlashFail;
    if (!rp_flash_program(dest, staged, session.size)) return SOC_BOOT_STATUS_FlashFail;
    if (crc32_bytes(reinterpret_cast<const void*>(dest), session.size) != session.crc) {
        return SOC_BOOT_STATUS_BadCrc;
    }

    SocBootMeta meta = read_boot_meta();
    if (!meta_valid(meta)) {
        memset(&meta, 0, sizeof(meta));
        meta.magic = SOC_BOOT_META_MAGIC;
        meta.bootloader_version = BOOTLOADER_VERSION;
        meta.boot_state = SOC_BOOT_STATE_AwaitFlash;
    }
    if (session.slot == SOC_BOOT_STATE_BootActive) {
        meta.active_size = session.size;
        meta.active_crc = session.crc;
        meta.active_attempts = 0;
    } else {
        meta.backup_size = session.size;
        meta.backup_crc = session.crc;
        meta.backup_attempts = 0;
    }
    set_meta_message(meta, "Image stored");
    if (!write_boot_meta(meta)) return SOC_BOOT_STATUS_FlashFail;
    return SOC_BOOT_STATUS_Ok;
}

static void handle_flash_end() {
    if (!session.open || session.accepted != session.size) {
        reply_error(SOC_BOOT_OPCODE_FlashEnd, SOC_BOOT_STATUS_Incomplete, "FlashEnd before the image was complete");
        return;
    }
    const uint8_t status = commit_image();
    if (status != SOC_BOOT_STATUS_Ok) {
        close_session();
        reply_error(SOC_BOOT_OPCODE_FlashEnd, status, "Staged image was not committed");
        return;
    }
    close_session();
    session.have_size = false;
    Serial.println("Image stored");
    reply_ack(SOC_BOOT_OPCODE_FlashEnd);
}

static void handle_get_meta(const uint8_t* data, uint8_t dlc) {
    if (dlc < 4u) {
        reply_error(SOC_BOOT_OPCODE_GetBootMeta, SOC_BOOT_STATUS_BadDlc, "GetBootMeta frame is short");
        return;
    }
    const uint16_t offset = static_cast<uint16_t>(data[2] | (data[3] << 8));
    if ((offset % 4u) != 0u || static_cast<uint32_t>(offset) + 4u > sizeof(SocBootMeta)) {
        reply_error(SOC_BOOT_OPCODE_GetBootMeta, SOC_BOOT_STATUS_BadOffset, "GetBootMeta offset is outside the record");
        return;
    }
    const SocBootMeta meta = read_boot_meta();
    uint8_t bytes[4];
    memcpy(bytes, reinterpret_cast<const uint8_t*>(&meta) + offset, 4);
    uint8_t frame[8];
    boot_frame_meta(frame, offset, bytes);
    reply(frame);
}

static void handle_reset_meta() {
    SocBootMeta meta;
    memset(&meta, 0, sizeof(meta));
    meta.magic = SOC_BOOT_META_MAGIC;
    meta.bootloader_version = BOOTLOADER_VERSION;
    meta.boot_state = SOC_BOOT_STATE_AwaitFlash;
    set_meta_message(meta, "Boot metadata reset");
    Serial.println(boot_meta_msg(meta));
    if (!write_boot_meta(meta)) {
        reply_error(SOC_BOOT_OPCODE_ResetBootMeta, SOC_BOOT_STATUS_FlashFail, "Boot metadata reset did not verify");
        return;
    }
    close_session();
    session.have_size = false;
    ack_and_reboot(SOC_BOOT_OPCODE_ResetBootMeta);
}

static void handle_frame(const uint8_t* data, uint8_t dlc) {
    if (dlc < 2u || data[1] != SOC_BOOT_STATUS_CmdSent) return;

    const uint8_t opcode = data[0];
    switch (opcode) {
        case SOC_BOOT_OPCODE_GetBootState: {
            uint8_t frame[8];
            boot_frame_state(frame, read_boot_meta().boot_state);
            reply(frame);
            break;
        }
        case SOC_BOOT_OPCODE_RebootInto: {
            if (dlc < 6u) {
                reply_error(opcode, SOC_BOOT_STATUS_BadDlc, "RebootInto frame is short");
                break;
            }
            const uint32_t state = boot_load_u32(data + 2);
            if (state >= NUM_SocBootState) {
                reply_error(opcode, SOC_BOOT_STATUS_BadState, "RebootInto state is not valid");
                break;
            }
            if (!set_boot_state(state, "Reboot requested over CAN")) {
                reply_error(opcode, SOC_BOOT_STATUS_FlashFail, "Could not store the boot state");
                break;
            }
            ack_and_reboot(opcode);
        }
        case SOC_BOOT_OPCODE_FlashInfo:
            handle_flash_info(data, dlc);
            break;
        case SOC_BOOT_OPCODE_FlashData:
            handle_flash_data(data, dlc);
            break;
        case SOC_BOOT_OPCODE_FlashEnd:
            handle_flash_end();
            break;
        case SOC_BOOT_OPCODE_GetBootMeta:
            handle_get_meta(data, dlc);
            break;
        case SOC_BOOT_OPCODE_ResetBootMeta:
            handle_reset_meta();
            break;
        default:
            reply_error(opcode, SOC_BOOT_STATUS_BadOpcode, "Unknown boot opcode");
            break;
    }
}

// The lines from bootloader_start are easy to miss across the USB restart.
// Repeat the reason once a host is actually holding the port.
static void announce_host() {
    Serial.println("bootloader_start");
    SocBootMeta meta = read_boot_meta();
    if (meta_valid(meta)) {
        if (meta.active_size == 0u) Serial.println("Active image size is unusable");
        if (meta.backup_size == 0u) Serial.println("Backup image size is unusable");
        if (meta.last_boot_msg[0] != '\0' && strstr(boot_meta_msg(meta), "size is unusable") == nullptr) {
            Serial.println(boot_meta_msg(meta));
        }
        if (meta.boot_state == SOC_BOOT_STATE_AwaitFlash) Serial.println("Waiting for an image");
    }
    Serial.println("Bootloader listening on CAN");
    Serial.flush();
}

[[noreturn]] void flash_loop() {
    bool announced = false;
    uint32_t last_host_check = 0;
    for (;;) {
        // The monitor often opens after this loop has started. Announce again
        // when a host holds the port, instead of only at the moment of entry.
        // Checking Serial runs the USB stack. Doing that on every pass evicts
        // the CAN interrupt from the flash cache and the chip misses the ACK
        // bit, so the host never sees a reply. A few times a second is enough.
        const uint32_t now = millis();
        if (static_cast<uint32_t>(now - last_host_check) >= 50u) {
            last_host_check = now;
            if (!announced && serial_host_settled()) {
                announce_host();
                announced = true;
            } else if (announced && !Serial) {
                announced = false;
            }
        }
        uint8_t data[8];
        uint8_t dlc = 0;
        if (!can_boot_read(data, &dlc)) continue;
        handle_frame(data, dlc);
    }
}
