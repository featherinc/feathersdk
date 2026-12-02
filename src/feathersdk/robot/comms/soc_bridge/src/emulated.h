/**
 * This file contains the definitions for the emulated hardware interfaces.
 * It is used to make the IDE happy while we are developing the SOC bridge.
 * It is not used in the final product. Much of it is not actually implemented.
 * In the future, we may want to emulate this to test it better.
 *
 * Type signatures mirror RP2040PIO_CAN / Arduino-Pico (Wire, gpio, time).
 */

#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

static uint64_t time_us_64(void) { return 0; }
static void sleep_us(uint32_t us) { (void)us; }
static void delay(uint32_t ms) { (void)ms; }

#define GPIO_OUT 1
#define INPUT 0
static void gpio_init(unsigned pin) { (void)pin; }
static void gpio_put(unsigned pin, bool value) { (void)pin; (void)value; }
static void gpio_set_dir(unsigned pin, bool out) { (void)pin; (void)out; }
static void pinMode(unsigned pin, uint8_t mode) { (void)pin; (void)mode; }

/* Matches arduino::HardwareCAN / RP2040PIO_CAN CanBitRate. */
typedef enum {
    BR_125k  = 125000,
    BR_250k  = 250000,
    BR_500k  = 500000,
    BR_1000k = 1000000,
} CanBitRate;

typedef struct {
    uint32_t id;
    uint8_t data_length;
    uint8_t data[8];
    bool (*isStandardId)(void);
    uint32_t (*getStandardId)(void);
} CanMsg;

typedef struct {
    void (*setTX)(unsigned pin);
    void (*setRX)(unsigned pin);
    bool (*begin)(CanBitRate bitrate, size_t rx_queue_len);
    size_t (*available)(void);
    CanMsg (*read)(void);
    int (*write)(CanMsg msg);
} _CAN_t;

extern _CAN_t CAN;

static uint32_t CanStandardId(uint32_t id) { return id & 0x7FFu; }

typedef struct {
    int (*available)(void);
    int (*read)(void);
    size_t (*write)(uint8_t data);
    void (*beginTransmission)(uint8_t address);
    uint8_t (*endTransmission)(bool stop);
    size_t (*requestFrom)(uint8_t address, size_t quantity);
    bool (*setSDA)(unsigned pin);
    bool (*setSCL)(unsigned pin);
    void (*begin)(void);
    void (*setClock)(uint32_t frequency);
} _Wire_t;

extern _Wire_t Wire;

typedef struct {
    void (*begin)(uint32_t baud);
    void (*printf)(const char *format, ...);
} _Serial_t;

extern _Serial_t Serial;
