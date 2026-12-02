#pragma once

// Waveshare RP2040-Zero pins for the SOC bridge. The bootloader and the
// application both use this header so a pin change cannot land in only one of them.
#define CAN_TX_PIN 2
#define CAN_RX_PIN 3
#define SDA_PIN 4
#define SCL_PIN 5
#define GATE_PIN 6
