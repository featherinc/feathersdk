#pragma once

#include <stdint.h>

#include "../shared/board_pins.hpp"

#define I2C_HZ                400000u
#define I2C_BUS_FREE_US       70u
#define CAN_RX_QUEUE_LENGTH   32u
#define FRAME_LENGTH          8

void soc_setup(void);
void soc_loop(void);


// Just to make the IDE happy right now. Eventually, we may want to emulate this to test it better?
#ifdef COMPILE_FOR_RP2040
    #include <Arduino.h>
    #include <Wire.h>
    #include <RP2040PIO_CAN.h>
    #include <pico/time.h>
    #include <hardware/gpio.h>
    #define CAN_BAUD_RATE CanBitRate::BR_1000k
#else
    #include "emulated.h"
    #define CAN_BAUD_RATE BR_1000k
#endif