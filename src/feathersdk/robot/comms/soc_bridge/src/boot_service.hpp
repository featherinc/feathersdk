#pragma once

#include <stdint.h>

#include <RP2040PIO_CAN.h>

// The frame was not a bootloader command.
constexpr int BOOT_NOT_OURS = 0;
// Consumed, and no response should be sent (our own TX echo).
constexpr int BOOT_IGNORED = 1;
// `out` holds an 8-byte response.
constexpr int BOOT_REPLY = 2;
// `out` holds an 8-byte response. Reboot after that response is on the bus.
constexpr int BOOT_REPLY_REBOOT = 3;

// Call once CAN is up. After this, boot_pet requires boot_take_frame at least
// every SOC_CAN_POLL_TIMEOUT_MS. A pet that has never seen a poll counts an
// image attempt. A pet that saw polls and then stopped reboots into AwaitFlash.
void boot_arm_poll();

// Reads one CAN frame into `msg`. RebootInto on the boot ID is answered here
// and does not return, so a loop that only calls this still honors a reset.
// False means the queue was empty or this function consumed the frame.
bool boot_take_frame(CanMsg& msg);

// Pets the watchdog. The SDK's update register belongs to this image, so this
// re-arms the timer instead of writing the bootloader's value. Once
// boot_arm_poll has run, a pet also checks that CAN was polled in time.
void boot_pet();

// Keeps the firmware marker in the linked image. Call once from setup.
void boot_keep_marker();

// Software reset after a boot response has been sent.
[[noreturn]] void boot_reboot();

// Handles one CAN frame. `out` is filled for BOOT_REPLY and BOOT_REPLY_REBOOT.
int boot_handle(bool standard, uint32_t std_id, const uint8_t* data, uint8_t dlc, uint8_t out[8]);
