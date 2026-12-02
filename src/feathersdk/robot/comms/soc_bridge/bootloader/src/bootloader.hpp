#pragma once

#include "../shared/boot_store.hpp"

#include <stdint.h>

// 0.0.1.0 — major, minor, micro, revision, each 16 bits.
constexpr uint64_t BOOTLOADER_VERSION = (0ull << 48) | (0ull << 32) | (1ull << 16) | 0ull;

// Runs the boot record, launches an image, or stays here and waits for CAN.
[[noreturn]] void bootloader_start();

// True once the host has held the port open. Picocom raises DTR and then sets
// the baud rate, and that second step drops whatever was already queued.
bool serial_host_settled();
