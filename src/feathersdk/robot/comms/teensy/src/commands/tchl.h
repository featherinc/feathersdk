#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../system.h"
#include "../comms/comms.h"
#include "../comms/can.h"
#include "../../qdefs/tchl_qdef.h"

// TCHL motors speak plain CAN 2.0 with standard IDs. Each frame type has a base CAN ID, and a frame to or from one
// motor uses (base + motor id), with motor ids in [TCHL_MIN_CAN_ID, TCHL_MAX_CAN_ID]. All values are little-endian.
// The synchronous modes (instruction frame 1 and the sync remote frame) and CAN-FD are not implemented.

bool tchl_handle_initialize_motor(uint32_t msg_id, void* payload);
bool tchl_handle_read_param(uint32_t msg_id, void* payload);
bool tchl_handle_write_param(uint32_t msg_id, void* payload);
bool tchl_handle_set_control_word(uint32_t msg_id, void* payload);
bool tchl_handle_position_control(uint32_t msg_id, void* payload);
bool tchl_handle_velocity_control(uint32_t msg_id, void* payload);
bool tchl_handle_torque_control(uint32_t msg_id, void* payload);
bool tchl_handle_request_feedback(uint32_t msg_id, void* payload);

/**
 * Checks whether a received CAN message is a frame from an initialized TCHL motor.
 *
 * TCHL frames are standard-ID frames, and feedback frame 3 uses the same CAN IDs as EZMotion's SDO replies, so they
 * must be claimed before falling back to EZMotion.
 *
 * @param msg The received CAN message
 * @return True if the message should be passed to `handle_tchl_can_message`.
 */
bool is_tchl_can_message(const CAN_message_t* msg);

/**
 * Handles a single incoming TCHL CAN message: a feedback frame, a register read/write reply, or a fault frame.
 *
 * @param bus The bus index the message was received on (``[0, get_num_can_lines())``)
 * @param msg The received CAN message
 */
void handle_tchl_can_message(uint8_t bus, const CAN_message_t* msg);

/**
 * Converts a TCHL register address to a pcode index.
 *
 * @param address The TCHL register address to convert.
 * @return The pcode index, or NUM_TCHLParamCode if the register address is not known.
 */
static inline uint8_t tchl_address_to_pcode(uint16_t address) {
    switch (address) {
        TCHL_ADDRESS_TO_PCODE_SWITCH
        default: return NUM_TCHLParamCode;
    }
}
