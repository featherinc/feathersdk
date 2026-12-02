#include "can_boot.hpp"

#include "../shared/board_pins.hpp"
#include "qdefs/socboot_qdef.h"

#include <Arduino.h>
#include <RP2040PIO_CAN.h>
#include <string.h>

void can_boot_begin() {
    CAN.setTX(CAN_TX_PIN);
    CAN.setRX(CAN_RX_PIN);
    CAN.begin(CanBitRate::BR_1000k, 32);
}

bool can_boot_read(uint8_t data[8], uint8_t* dlc) {
    if (!CAN.available()) return false;
    const CanMsg msg = CAN.read();
    if (!msg.isStandardId() || msg.getStandardId() != SOCBOOT_CAN_ID) return false;
    uint8_t length = msg.data_length;
    if (length > 8u) length = 8u;
    memset(data, 0, 8);
    if (length > 0u) memcpy(data, msg.data, length);
    *dlc = length;
    return true;
}

bool can_boot_write(const uint8_t data[8]) {
    const CanMsg msg(CanStandardId(SOCBOOT_CAN_ID), 8, data);
    for (int attempt = 0; attempt < 40; ++attempt) {
        if (CAN.write(msg) > 0) return true;
        delayMicroseconds(250);
    }
    return false;
}

void can_boot_end() {
    CAN.end();
}
