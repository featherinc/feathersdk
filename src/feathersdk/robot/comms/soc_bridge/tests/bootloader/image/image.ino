// CAN-flashed by `make test-bootloader` into the Active or Backup slot.
// The flags select the image: IMAGE_HELLO, IMAGE_PET, IMAGE_ARM, IMAGE_POLL.
// USB-flashing this file from the IDE links it at 0x10000000 and erases the bootloader.

#include <Arduino.h>
#include <hardware/gpio.h>

#include "src/boot_service.hpp"
#include "src/shared/board_pins.hpp"

#ifndef IMAGE_HELLO
#define IMAGE_HELLO 1
#endif
#ifndef IMAGE_PET
#define IMAGE_PET 1
#endif
#ifndef IMAGE_ARM
#define IMAGE_ARM 1
#endif
#ifndef IMAGE_POLL
#define IMAGE_POLL 1
#endif

#if IMAGE_HELLO
static const char kLine[] = "hello world";
#else
static const char kLine[] = "goodbye world";
#endif

// IMAGE_POLL 1 always reads CAN. IMAGE_POLL 2 reads for two seconds, then only pets.
static const uint32_t kLinePeriodMs = 500;
static uint32_t last_line_ms = 0;

static void service_can() {
#if IMAGE_POLL
    if (IMAGE_POLL == 1 || millis() < 2000) {
        CanMsg msg;
        boot_take_frame(msg);
    }
#endif
#if IMAGE_PET
    boot_pet();
#endif
}

void setup() {
    Serial.begin(115200);
    gpio_init(GATE_PIN);
    gpio_put(GATE_PIN, true);
    gpio_set_dir(GATE_PIN, GPIO_OUT);

    CAN.setTX(CAN_TX_PIN);
    CAN.setRX(CAN_RX_PIN);
    CAN.begin(CanBitRate::BR_1000k, 32);
    boot_keep_marker();
#if IMAGE_ARM
    boot_arm_poll();
#endif

    const uint32_t start = millis();
    while (!Serial && static_cast<uint32_t>(millis() - start) < 1500u) {
        service_can();
        delay(10);
    }
    last_line_ms = millis();
}

void loop() {
    service_can();
    const uint32_t now = millis();
    if (static_cast<uint32_t>(now - last_line_ms) >= kLinePeriodMs) {
        last_line_ms = now;
        Serial.println(kLine);
    }
}
