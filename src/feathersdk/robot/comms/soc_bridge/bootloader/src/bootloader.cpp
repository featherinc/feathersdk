#include "bootloader.hpp"

#include "can_boot.hpp"
#include "flash.hpp"

#include "../shared/board_pins.hpp"
#include "../shared/image_check.hpp"

#include <Arduino.h>
#include <hardware/structs/nvic.h>
#include <hardware/structs/scb.h>
#include <hardware/structs/systick.h>
#include <hardware/watchdog.h>
#include <stdio.h>
#include <string.h>

// The image is linked for `addr`. A failure reason is stored in meta and not written yet.
static bool image_is_launchable(uint32_t addr, uint32_t size, uint32_t attempts, uint32_t crc,
                                const char* name, SocBootMeta& meta) {
    memset(meta.last_boot_msg, 0, SOC_LAST_BOOT_MSG_LEN);
    if (size == 0u || size > SLOT_SIZE) {
        snprintf(boot_meta_msg(meta), SOC_LAST_BOOT_MSG_LEN, "%s image size is unusable", name);
        return false;
    }
    if (attempts >= SOC_MAX_IMAGE_ATTEMPTS) {
        snprintf(boot_meta_msg(meta), SOC_LAST_BOOT_MSG_LEN, "%s image failed %lu times", name,
                 static_cast<unsigned long>(attempts));
        return false;
    }
    const uint32_t actual = crc32_bytes(reinterpret_cast<const void*>(addr), size);
    if (actual != crc) {
        snprintf(boot_meta_msg(meta), SOC_LAST_BOOT_MSG_LEN, "%s image CRC mismatch", name);
        return false;
    }
    if (!image_can_launch(reinterpret_cast<const uint8_t*>(addr), size, addr)) {
        snprintf(boot_meta_msg(meta), SOC_LAST_BOOT_MSG_LEN, "%s image has no launchable vector table", name);
        return false;
    }
    return true;
}

// make buildmon opens the port only after USB enumerates. Writes before the host
// asserts DTR are dropped, and Serial.flush() returns once the bytes are queued.
static constexpr uint32_t SERIAL_HOST_WAIT_MS = 4000u;

bool serial_host_settled() {
    if (!Serial) return false;
    const uint32_t start = millis();
    while (static_cast<uint32_t>(millis() - start) < 200u) {
        if (!Serial) return false;
        delay(10);
    }
    return static_cast<bool>(Serial);
}

static void wait_for_serial() {
    const uint32_t start = millis();
    // A software reboot leaves the previous USB session up for a moment. That
    // session still looks settled, then it drops and takes the queued bytes.
    while (Serial && static_cast<uint32_t>(millis() - start) < 800u) {
        delay(10);
    }
    while (!serial_host_settled() && static_cast<uint32_t>(millis() - start) < SERIAL_HOST_WAIT_MS) {
        delay(10);
    }
}

// The jump into the application restarts USB. This controller drops a read that
// is still queued when the device disconnects, so wait until the host has
// polled the bytes out, not merely until they are queued.
static void serial_drain() {
    if (!Serial) return;
    Serial.flush();
    delay(300);
}

// The application runtime installs its own vectors. This only has to land on its reset handler.
[[noreturn]] static void launch_image(uint32_t addr) {
    const uint32_t vtor = addr + APP_VECTOR_OFFSET;
    const uint32_t sp = *reinterpret_cast<const uint32_t*>(vtor);
    const uint32_t entry = *reinterpret_cast<const uint32_t*>(vtor + 4u);

    Serial.print("Launching image at 0x");
    Serial.println(entry & ~1u, HEX);
    serial_drain();

    can_boot_end();
    // Armed here, with interrupts still on. The application's own enable refreshes it;
    // the SDK pet register does not survive the jump into the other image.
    watchdog_enable(SOC_WATCHDOG_TIMEOUT_MS, true);

    // Mask IRQs while the vector table still belongs to the bootloader, then
    // drop every pending bootloader IRQ. The image's delay and USB startup wait
    // on interrupts, and the bootrom would have left them enabled, so turn them
    // back on only after VTOR points at the image. Nothing in the NVIC is
    // enabled, so no bootloader handler runs.
    asm volatile("cpsid i" ::: "memory");
    systick_hw->csr = 0;
    systick_hw->cvr = 0;
    nvic_hw->icer = ~0u;
    nvic_hw->icpr = ~0u;
    scb_hw->vtor = vtor;
    asm volatile("cpsie i" ::: "memory");

    asm volatile(
        "msr msp, %[sp]\n"
        "dsb\n"
        "isb\n"
        "bx %[entry]\n"
        :
        : [sp] "r"(sp), [entry] "r"(entry)
        : "memory");
    __builtin_unreachable();
}

[[noreturn]] static void wait_for_image(SocBootMeta meta, const char* msg) {
    set_meta_message(meta, msg);
    meta.boot_state = SOC_BOOT_STATE_AwaitFlash;
    meta.magic = SOC_BOOT_META_MAGIC;
    meta.bootloader_version = BOOTLOADER_VERSION;
    Serial.println(boot_meta_msg(meta));
    write_boot_meta(meta);
    flash_loop();
}

[[noreturn]] void bootloader_start() {
    const bool watchdog_reset = watchdog_enable_caused_reboot();
    watchdog_disable();

    Serial.begin(115200);
    gpio_init(GATE_PIN);
    gpio_put(GATE_PIN, true);
    gpio_set_dir(GATE_PIN, GPIO_OUT);
    can_boot_begin();

    wait_for_serial();
    Serial.println("bootloader_start");
    serial_drain();

    SocBootMeta meta = read_boot_meta();
    if (!meta_valid(meta)) {
        memset(&meta, 0, sizeof(meta));
        wait_for_image(meta, "Boot metadata missing or corrupt");
    }

    // A software reboot keeps the message the image stored. The image's own
    // print is easy to lose across the USB restart, so repeat it here.
    if (!watchdog_reset && meta.last_boot_msg[0] != '\0') {
        Serial.println(boot_meta_msg(meta));
    }

    if (meta.boot_state == SOC_BOOT_STATE_AwaitFlash) {
        Serial.println("Waiting for an image");
        flash_loop();
    }

    if (watchdog_reset) {
        const bool active = meta.boot_state == SOC_BOOT_STATE_BootActive;
        uint32_t attempts = (active ? meta.active_attempts : meta.backup_attempts) + 1u;
        if (active) meta.active_attempts = attempts;
        else meta.backup_attempts = attempts;

        if (attempts >= SOC_MAX_IMAGE_ATTEMPTS) {
            if (active) {
                meta.boot_state = SOC_BOOT_STATE_BootBackup;
                snprintf(boot_meta_msg(meta), SOC_LAST_BOOT_MSG_LEN,
                         "Active image watchdog failures: %lu", static_cast<unsigned long>(attempts));
            } else {
                meta.boot_state = SOC_BOOT_STATE_AwaitFlash;
                snprintf(boot_meta_msg(meta), SOC_LAST_BOOT_MSG_LEN,
                         "Backup image watchdog failures: %lu", static_cast<unsigned long>(attempts));
            }
        } else {
            snprintf(boot_meta_msg(meta), SOC_LAST_BOOT_MSG_LEN, "Watchdog reset the image");
        }
        Serial.println(boot_meta_msg(meta));
        if (!write_boot_meta(meta)) wait_for_image(meta, "Could not record the watchdog reset");
        if (meta.boot_state == SOC_BOOT_STATE_AwaitFlash) flash_loop();
    }

    if (meta.boot_state == SOC_BOOT_STATE_BootActive) {
        if (image_is_launchable(ACTIVE_ADDR, meta.active_size, meta.active_attempts, meta.active_crc, "Active", meta)) {
            launch_image(ACTIVE_ADDR);
        }
        meta.boot_state = SOC_BOOT_STATE_BootBackup;
        Serial.println(boot_meta_msg(meta));
        write_boot_meta(meta);
    }

    if (meta.boot_state == SOC_BOOT_STATE_BootBackup &&
        image_is_launchable(BACKUP_ADDR, meta.backup_size, meta.backup_attempts, meta.backup_crc, "Backup", meta)) {
        launch_image(BACKUP_ADDR);
    }

    meta.boot_state = SOC_BOOT_STATE_AwaitFlash;
    if (meta.last_boot_msg[0] == 0) set_meta_message(meta, "No launchable image");
    Serial.println(boot_meta_msg(meta));
    write_boot_meta(meta);
    flash_loop();
}
