#pragma once

#include <stdint.h>

// Bring up the same CAN pins and bitrate as the application.
void can_boot_begin();

// Drop one received frame. False means the queue was empty or the frame is not
// a standard frame on the bootloader ID; those frames are still consumed.
bool can_boot_read(uint8_t data[8], uint8_t* dlc);

// Send an 8-byte response. Retries until the controller accepts it or the wait expires.
bool can_boot_write(const uint8_t data[8]);

void can_boot_end();
