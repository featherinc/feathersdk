#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../system.h"
#include "../comms/can.h"
#include "../../qdefs/soc_qdef.h"
#include "../../qdefs/soc_bridge_qdef.h"


bool soc_handle_initialize_soc(uint32_t msg_id, void* payload);
bool soc_handle_read_param(uint32_t msg_id, void* payload);
bool soc_handle_write_param(uint32_t msg_id, void* payload);
bool soc_handle_get_boot_state(uint32_t msg_id, void* payload);
bool soc_handle_reboot_into(uint32_t msg_id, void* payload);
bool soc_handle_flash_info(uint32_t msg_id, void* payload);
bool soc_handle_flash_data(uint32_t msg_id, void* payload);
bool soc_handle_flash_end(uint32_t msg_id, void* payload);

/**
 * Handles one incoming frame on ``SOCBRIDGE_CAN_ID``.
 *
 * Read responses are stored in the SOC actuator's telemetry. Write acknowledgements and
 * looped-back commands (status ``CMD_SENT``) are ignored.
 */
void handle_soc_can_message(uint8_t bus, const CAN_message_t* msg);

/**
 * Captures one bootloader reply while a flash command is waiting on ``SOCBOOT_CAN_ID``.
 * Frames that are not the reply in progress are ignored.
 */
void handle_soc_boot_can_message(uint8_t bus, const CAN_message_t* msg);
