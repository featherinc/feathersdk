#include "boot_service.hpp"

#include "../shared/boot_frame.hpp"
#include "../shared/boot_store.hpp"
#include "../shared/flash_layout.hpp"

#include <stdio.h>
#include <string.h>

#ifdef COMPILE_FOR_RP2040
#include <Arduino.h>
#include <hardware/watchdog.h>
#endif

// The bootloader searches the application slot for this text before it jumps.
extern "C" __attribute__((used)) const char fw_socbridge[] = "fw_socbridge";
static_assert(sizeof(fw_socbridge) == sizeof(FW_MARKER), "firmware marker size drifted");

#ifdef COMPILE_FOR_RP2040
// Runs before setup, while the watchdog armed by the bootloader is still counting.
// The bootloader masks IRQs across the jump. delay() and USB init wait on an
// interrupt, so leave them enabled or the watchdog expires before the first pet.
static void boot_arm_watchdog() __attribute__((constructor(101)));
static void boot_arm_watchdog() {
    asm volatile("cpsie i" ::: "memory");
    watchdog_enable(SOC_WATCHDOG_TIMEOUT_MS, true);
}
#endif

#ifdef COMPILE_FOR_RP2040
static bool poll_watch = false;
static bool seen_poll = false;
static uint32_t mark_ms = 0;

// A pet that never observed boot_take_frame uses an attempt, like a watchdog
// reset, so Backup can take over. The message is stored before the reboot
// because the image's own print is easy to lose across the USB restart.
[[noreturn]] static void fail_unpolled_and_reboot() {
    SocBootMeta meta = read_boot_meta();
    char msg[SOC_LAST_BOOT_MSG_LEN];
    const char* text = "CAN poll timed out";
    const bool ok = meta_valid(meta);
    if (ok) {
        const bool active = meta.boot_state != SOC_BOOT_STATE_BootBackup;
        const uint32_t attempts = (active ? meta.active_attempts : meta.backup_attempts) + 1u;
        if (active) meta.active_attempts = attempts;
        else meta.backup_attempts = attempts;
        if (attempts >= SOC_MAX_IMAGE_ATTEMPTS) {
            snprintf(msg, sizeof(msg), "%s image CAN poll failures: %lu",
                     active ? "Active" : "Backup", static_cast<unsigned long>(attempts));
            text = msg;
            meta.boot_state = active ? SOC_BOOT_STATE_BootBackup : SOC_BOOT_STATE_AwaitFlash;
        }
        set_meta_message(meta, text);
    }
    Serial.println(text);
    if (ok) write_boot_meta(meta);
    delay(30);
    reboot_soc();
}
#endif

void boot_arm_poll() {
#ifdef COMPILE_FOR_RP2040
    if (poll_watch) return;
    poll_watch = true;
    mark_ms = millis();
#endif
}

void boot_pet() {
#ifdef COMPILE_FOR_RP2040
    if (poll_watch && static_cast<uint32_t>(millis() - mark_ms) > SOC_CAN_POLL_TIMEOUT_MS) {
        // Polling and then stopping can still be recovered immediately.
        if (seen_poll) {
            Serial.println("CAN poll timed out");
            set_boot_state(SOC_BOOT_STATE_AwaitFlash, "CAN poll timed out");
            delay(30);
            reboot_soc();
        }
        fail_unpolled_and_reboot();
    }
    watchdog_enable(SOC_WATCHDOG_TIMEOUT_MS, true);
#endif
}

bool boot_take_frame(CanMsg& msg) {
#ifdef COMPILE_FOR_RP2040
    mark_ms = millis();
    seen_poll = true;
    if (!CAN.available()) return false;
    msg = CAN.read();
    if (!msg.isStandardId() || msg.getStandardId() != SOCBOOT_CAN_ID) return true;
    if (msg.data_length < 2u || msg.data[1] != SOC_BOOT_STATUS_CmdSent) return true;
    if (msg.data[0] != SOC_BOOT_OPCODE_RebootInto) return true;

    uint8_t out[8];
    const int kind = boot_handle(true, SOCBOOT_CAN_ID, msg.data, msg.data_length, out);
    if (kind == BOOT_REPLY || kind == BOOT_REPLY_REBOOT) {
        CanMsg reply(CanStandardId(SOCBOOT_CAN_ID), 8, out);
        for (int attempt = 0; attempt < 40 && CAN.write(reply) <= 0; ++attempt) {
            delayMicroseconds(250);
        }
    }
    if (kind == BOOT_REPLY_REBOOT) {
        delay(20);
        boot_reboot();
    }
    return false;
#else
    (void)msg;
    return false;
#endif
}

void boot_keep_marker() {
    asm volatile("" :: "r"(fw_socbridge));
}

[[noreturn]] void boot_reboot() {
    reboot_soc();
}

static int reject(uint8_t out[8], uint8_t opcode, uint8_t status) {
    boot_frame_error(out, opcode, status);
    return BOOT_REPLY;
}

int boot_handle(bool standard, uint32_t std_id, const uint8_t* data, uint8_t dlc, uint8_t out[8]) {
    if (!standard || std_id != SOCBOOT_CAN_ID || data == nullptr) return BOOT_NOT_OURS;
    if (dlc < 2u || data[1] != SOC_BOOT_STATUS_CmdSent) return BOOT_IGNORED;

    const uint8_t opcode = data[0];
    switch (opcode) {
        case SOC_BOOT_OPCODE_GetBootState: {
            const SocBootMeta meta = read_boot_meta();
            if (!meta_valid(meta)) return reject(out, opcode, SOC_BOOT_STATUS_FlashFail);
            boot_frame_state(out, meta.boot_state);
            return BOOT_REPLY;
        }
        case SOC_BOOT_OPCODE_GetBootMeta: {
            if (dlc < 4u) return reject(out, opcode, SOC_BOOT_STATUS_BadDlc);
            const uint16_t offset = static_cast<uint16_t>(data[2] | (data[3] << 8));
            if ((offset % 4u) != 0u || static_cast<uint32_t>(offset) + 4u > sizeof(SocBootMeta)) {
                return reject(out, opcode, SOC_BOOT_STATUS_BadOffset);
            }
            const SocBootMeta meta = read_boot_meta();
            uint8_t bytes[4];
            memcpy(bytes, reinterpret_cast<const uint8_t*>(&meta) + offset, sizeof(bytes));
            boot_frame_meta(out, offset, bytes);
            return BOOT_REPLY;
        }
        case SOC_BOOT_OPCODE_RebootInto: {
            if (dlc < 6u) return reject(out, opcode, SOC_BOOT_STATUS_BadDlc);
            const uint32_t state = boot_load_u32(data + 2);
            if (state >= NUM_SocBootState) return reject(out, opcode, SOC_BOOT_STATUS_BadState);

            SocBootMeta meta = read_boot_meta();
            if (!meta_valid(meta)) {
                // A broken record must still have a way back to the bootloader.
                if (state != SOC_BOOT_STATE_AwaitFlash) return reject(out, opcode, SOC_BOOT_STATUS_FlashFail);
                memset(&meta, 0, sizeof(meta));
                meta.magic = SOC_BOOT_META_MAGIC;
            }
            meta.boot_state = state;
            set_meta_message(meta, "Reboot requested over CAN");
            if (!write_boot_meta(meta)) return reject(out, opcode, SOC_BOOT_STATUS_FlashFail);
            boot_frame_ack(out, opcode);
            return BOOT_REPLY_REBOOT;
        }
        case SOC_BOOT_OPCODE_FlashInfo:
        case SOC_BOOT_OPCODE_FlashData:
        case SOC_BOOT_OPCODE_FlashEnd:
        case SOC_BOOT_OPCODE_ResetBootMeta:
            return reject(out, opcode, SOC_BOOT_STATUS_NotInBootloader);
        default:
            return reject(out, opcode, SOC_BOOT_STATUS_BadOpcode);
    }
}
