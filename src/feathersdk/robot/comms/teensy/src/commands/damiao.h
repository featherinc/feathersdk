#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "../system.h"
#include "../comms/comms.h"
#include "../comms/can.h"
#include "../../qdefs/damiao_qdef.h"

// Damiao motors reply on (motor id + DAMIAO_MASTER_ID_OFFSET, from damiao_qdef.h). Each motor's MASTER_ID register must
// be set to match.

bool damiao_handle_initialize_motor(uint32_t msg_id, void* payload);
bool damiao_handle_enable(uint32_t msg_id, void* payload);
bool damiao_handle_disable(uint32_t msg_id, void* payload);
bool damiao_handle_clear_error(uint32_t msg_id, void* payload);
bool damiao_handle_save_zero(uint32_t msg_id, void* payload);
bool damiao_handle_mit_control(uint32_t msg_id, void* payload);
bool damiao_handle_read_param(uint32_t msg_id, void* payload);
bool damiao_handle_write_param(uint32_t msg_id, void* payload);
bool damiao_handle_save_params(uint32_t msg_id, void* payload);

/**
 * Checks whether a received CAN message is a reply from an initialized Damiao motor.
 *
 * Damiao replies are standard-ID frames, like EZMotion's, so they must be claimed before falling back to EZMotion.
 *
 * @param msg The received CAN message
 * @return True if the message should be passed to `handle_damiao_can_message`.
 */
bool is_damiao_can_message(const CAN_message_t* msg);

/**
 * Handles a single incoming Damiao CAN message: a feedback frame or a register reply.
 *
 * @param bus The bus index the message was received on (``[0, get_num_can_lines())``)
 * @param msg The received CAN message
 */
void handle_damiao_can_message(uint8_t bus, const CAN_message_t* msg);

/**
 * Converts a Damiao register ID to a pcode index.
 *
 * @param register_id The Damiao register ID to convert.
 * @return The pcode index, or NUM_DamiaoParamCode if the register ID is not known.
 */
static inline uint8_t damiao_register_to_pcode(uint8_t register_id) {
    switch (register_id) {
        DAMIAO_REGISTER_TO_PCODE_SWITCH
        default: return NUM_DamiaoParamCode;
    }
}
