#include "damiao.h"
#include "../comms/can.h"
#include "../actuator.h"
#include "../system.h"
#include <stdint.h>


// Special-command bytes. Sent as [0xFF x 7, cmd] to the motor's own CAN ID.
#define DAMIAO_CMD_ENABLE      0xFC
#define DAMIAO_CMD_DISABLE     0xFD
#define DAMIAO_CMD_SAVE_ZERO   0xFE
#define DAMIAO_CMD_CLEAR_ERROR 0xFB

// Register request/reply opcodes (byte 2 of frames on DAMIAO_REGISTER_CAN_ID and of their replies).
#define DAMIAO_REG_READ  0x33
#define DAMIAO_REG_WRITE 0x55
#define DAMIAO_REG_SAVE  0xAA

// The actuator table has no type tag, and Damiao replies are plain standard-ID frames, so Damiao slots are marked with
// `set_damiao_slot()` (cleared by `free_actuator()`) to route replies without misreading another motor type's config.


bool damiao_handle_initialize_motor(uint32_t msg_id, void* payload) {
    (void)msg_id;  // Suppress unused parameter compiler warning.

    DamiaoMotorInitPayload* init_payload = (DamiaoMotorInitPayload*)payload;
    DamiaoMotorConfig new_config = init_payload->config;

    // Scaling is always learned from the motor's registers, never trusted from the host.
    new_config.pmax = 0.0f;
    new_config.vmax = 0.0f;
    new_config.tmax = 0.0f;

    // Create the new actuator
    uint8_t act_id = init_payload->actuator_id;
    if (!init_actuator(
        act_id, init_payload->allow_reinit, &new_config, sizeof(DamiaoMotorConfig), NUM_DamiaoParamCode
    )) return false;

    // Create all of the telemetries for the actuator
    for (uint8_t i = 0; i < NUM_DamiaoParamCode; i++) {
        DamiaoParam param = damiao_all_params[i];
        uint16_t telem_size = MIN(param.max_telemetry_size, init_payload->max_telemetry_size);
        if (!add_actuator_param_telemetry(
            act_id, i, param.dtype, telem_size, init_payload->telem_inds[i]
        )) {
            free_actuator(act_id);
            return false;
        }
    }

    set_damiao_slot(act_id, true);
    feather_log("Initialized Damiao motor %u", act_id);
    return false;
}

// Macro to get a Damiao motor config and payload, checking that the actuator really is a Damiao motor.
#define GET_DAMIAO(_payload_type, _payload)                                                              \
    GET_ACTUATOR(DamiaoMotorConfig, _payload_type, _payload, ERROR_SCOPE_LOCAL);                          \
    ASSERT_LOCAL(is_damiao_slot(pyld->actuator_id), false,                                          \
        "Actuator %u is not a Damiao motor", pyld->actuator_id);

// Send one of the [0xFF x 7, cmd] special commands to a motor.
runtime_static bool damiao_send_special(uint8_t can_bus, uint8_t motor_id, uint8_t cmd) {
    uint8_t data[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, cmd};
    return cansend(can_bus, false, motor_id, data, 8);
}

bool damiao_handle_enable(uint32_t msg_id, void* payload) {
    GET_DAMIAO(DamiaoCommandPayload, payload); (void)act;
    damiao_send_special(pyld->can_bus, pyld->actuator_id, DAMIAO_CMD_ENABLE);
    return false;
}

bool damiao_handle_disable(uint32_t msg_id, void* payload) {
    GET_DAMIAO(DamiaoCommandPayload, payload); (void)act;
    damiao_send_special(pyld->can_bus, pyld->actuator_id, DAMIAO_CMD_DISABLE);
    return false;
}

bool damiao_handle_clear_error(uint32_t msg_id, void* payload) {
    GET_DAMIAO(DamiaoCommandPayload, payload); (void)act;
    damiao_send_special(pyld->can_bus, pyld->actuator_id, DAMIAO_CMD_CLEAR_ERROR);
    return false;
}

bool damiao_handle_save_zero(uint32_t msg_id, void* payload) {
    GET_DAMIAO(DamiaoCommandPayload, payload); (void)act;
    damiao_send_special(pyld->can_bus, pyld->actuator_id, DAMIAO_CMD_SAVE_ZERO);
    return false;
}

bool damiao_handle_mit_control(uint32_t msg_id, void* payload) {
    GET_DAMIAO(DamiaoMITControlPayload, payload);
    ASSERT_LOCAL(act->pmax > 0.0f && act->vmax > 0.0f && act->tmax > 0.0f, false,
        "Damiao motor %u scaling unknown: read PMAX, VMAX and TMAX before sending MIT commands", pyld->actuator_id);

    // Safety limits come from the config; the encoding range from the motor's registers. Enforce whichever is tighter.
    float max_kp = MIN(act->max_kp, DAMIAO_KP_MAX);
    float max_kd = MIN(act->max_kd, DAMIAO_KD_MAX);
    float max_torque = MIN(act->max_torque, act->tmax);
    DECLARE_CLAMPED_OR_RETURN(position, pyld->position, -act->pmax,  act->pmax,  pyld->clamp, false);
    DECLARE_CLAMPED_OR_RETURN(velocity, pyld->velocity, -act->vmax,  act->vmax,  pyld->clamp, false);
    DECLARE_CLAMPED_OR_RETURN(kp,       pyld->kp,        0.0f,       max_kp,     pyld->clamp, false);
    DECLARE_CLAMPED_OR_RETURN(kd,       pyld->kd,        0.0f,       max_kd,     pyld->clamp, false);
    DECLARE_CLAMPED_OR_RETURN(torque,   pyld->torque,   -max_torque, max_torque, pyld->clamp, false);

    // MIT frame: 16-bit position, then 12-bit velocity, kp, kd and torque, packed big-endian.
    uint16_t p = scaled_float2uint(position, -act->pmax,  act->pmax,    16);
    uint16_t v = scaled_float2uint(velocity, -act->vmax,  act->vmax,    12);
    uint16_t k = scaled_float2uint(kp,        0.0f,       DAMIAO_KP_MAX, 12);
    uint16_t d = scaled_float2uint(kd,        0.0f,       DAMIAO_KD_MAX, 12);
    uint16_t t = scaled_float2uint(torque,   -act->tmax,  act->tmax,    12);
    uint8_t data[8] = {
        (uint8_t)(p >> 8),
        (uint8_t)(p & 0xFF),
        (uint8_t)(v >> 4),
        (uint8_t)(((v & 0xF) << 4) | (k >> 8)),
        (uint8_t)(k & 0xFF),
        (uint8_t)(d >> 4),
        (uint8_t)(((d & 0xF) << 4) | (t >> 8)),
        (uint8_t)(t & 0xFF),
    };
    cansend(pyld->can_bus, false, pyld->actuator_id, data, 8);
    return false;
}

bool damiao_handle_read_param(uint32_t msg_id, void* payload) {
    GET_DAMIAO(DamiaoReadParamPayload, payload); (void)act;
    ASSERT_LOCAL(pyld->pcode < NUM_DamiaoParamCode, false, "Invalid Damiao parameter code %u", pyld->pcode);
    DamiaoParam param = damiao_all_params[pyld->pcode];
    ASSERT_LOCAL(param.register_id != 0, false,
        "Damiao parameter code %u is not a register (it comes from feedback frames)", pyld->pcode);

    uint8_t data[8] = {pyld->actuator_id, 0, DAMIAO_REG_READ, param.register_id, 0, 0, 0, 0};
    cansend(pyld->can_bus, false, DAMIAO_REGISTER_CAN_ID, data, 8);
    return false;
}

bool damiao_handle_write_param(uint32_t msg_id, void* payload) {
    GET_DAMIAO(DamiaoWriteParamPayload, payload); (void)act;
    ASSERT_LOCAL(pyld->pcode < NUM_DamiaoParamCode, false, "Invalid Damiao parameter code %u", pyld->pcode);
    DamiaoParam param = damiao_all_params[pyld->pcode];
    ASSERT_LOCAL(param.writable && param.register_id != 0, false,
        "Damiao parameter code %u is not a writable register", pyld->pcode);

    // The value is little-endian in bytes 4-7, same as the host, so it can be copied as-is.
    uint8_t data[8] = {pyld->actuator_id, 0, DAMIAO_REG_WRITE, param.register_id, 0, 0, 0, 0};
    memcpy(&data[4], &pyld->value, sizeof(pyld->value));
    cansend(pyld->can_bus, false, DAMIAO_REGISTER_CAN_ID, data, 8);
    return false;
}

bool damiao_handle_save_params(uint32_t msg_id, void* payload) {
    GET_DAMIAO(DamiaoCommandPayload, payload); (void)act;
    // The motor must be disabled to save, and sends no acknowledgement.
    uint8_t data[8] = {pyld->actuator_id, 0, DAMIAO_REG_SAVE, 0x01, 0, 0, 0, 0};
    cansend(pyld->can_bus, false, DAMIAO_REGISTER_CAN_ID, data, 8);
    return false;
}


//////////////////////
// Receiving replies //
//////////////////////


bool is_damiao_can_message(const CAN_message_t* msg) {
    if (msg->flags.extended) return false;
    if (msg->id <= DAMIAO_MASTER_ID_OFFSET || msg->id >= DAMIAO_MASTER_ID_OFFSET + MAX_NUM_ACTUATORS) return false;
    return is_damiao_slot(msg->id - DAMIAO_MASTER_ID_OFFSET);
}

// Register replies look like [id_lo, id_hi, opcode, register, value x 4]. A write acknowledgement echoes the value it
// wrote, so it updates the register's telemetry like a read does. Save acknowledgements carry nothing we track.
runtime_static void handle_damiao_register_reply(uint8_t act_id, DamiaoMotorConfig* motor, const CAN_message_t* msg) {
    if (msg->buf[2] != DAMIAO_REG_READ && msg->buf[2] != DAMIAO_REG_WRITE) return;

    uint8_t pcode = damiao_register_to_pcode(msg->buf[3]);
    ASSERT_GLOBAL(pcode < NUM_DamiaoParamCode, ;,
        "Damiao motor %u replied with unknown register %u", act_id, msg->buf[3]);
    DamiaoParam param = damiao_all_params[pcode];

    // The value is little-endian in bytes 4-7, same as the host, so it can be copied as-is.
    uint8_t value[4];
    memcpy(value, &msg->buf[4], sizeof(value));

    // Keep the scaling the MIT commands and feedback decoding depend on.
    if (pcode == DAMIAO_PARAM_CODE_PMAX) memcpy(&motor->pmax, value, sizeof(float));
    else if (pcode == DAMIAO_PARAM_CODE_VMAX) memcpy(&motor->vmax, value, sizeof(float));
    else if (pcode == DAMIAO_PARAM_CODE_TMAX) memcpy(&motor->tmax, value, sizeof(float));

    insert_telemetry_value(act_id, pcode, value, param.dtype, true);
}

// Feedback frames: [status << 4 | id, pos hi, pos lo, vel hi, vel lo | torque hi, torque lo, temp mos, temp rotor].
runtime_static void handle_damiao_feedback(uint8_t act_id, const DamiaoMotorConfig* motor, const CAN_message_t* msg) {
    ASSERT_GLOBAL((msg->buf[0] & 0x0F) == (act_id & 0x0F), ;,
        "Damiao feedback id nibble 0x%X does not match motor %u", msg->buf[0] & 0x0F, act_id);

    // Every value in the frame shares FEEDBACK_TS, written last. A reader that sees the same FEEDBACK_TS before and
    // after reading the values knows they all came from this one frame.
    double timestamp = (double)currtime_ns() * 1e-9;

    // Status and temperatures don't need scaling, so record them even before the scaling registers are read.
    uint8_t status = msg->buf[0] >> 4;
    insert_telemetry_value(act_id, DAMIAO_PARAM_CODE_FB_STATUS,            &status,      DATA_TYPE_U8, false);
    insert_telemetry_value(act_id, DAMIAO_PARAM_CODE_FB_TEMPERATURE_MOS,   &msg->buf[6], DATA_TYPE_U8, false);
    insert_telemetry_value(act_id, DAMIAO_PARAM_CODE_FB_TEMPERATURE_ROTOR, &msg->buf[7], DATA_TYPE_U8, false);

    // Position, velocity and torque need the scaling registers. Until they are read, those rings stay empty, so a
    // reader cannot pair a stale position with a newer FEEDBACK_TS.
    if (motor->pmax > 0.0f && motor->vmax > 0.0f && motor->tmax > 0.0f) {
        float pos    = scaled_uint2float((msg->buf[1] << 8) | msg->buf[2],          -motor->pmax, motor->pmax, 16);
        float vel    = scaled_uint2float((msg->buf[3] << 4) | (msg->buf[4] >> 4),   -motor->vmax, motor->vmax, 12);
        float torque = scaled_uint2float(((msg->buf[4] & 0x0F) << 8) | msg->buf[5], -motor->tmax, motor->tmax, 12);
        insert_telemetry_value(act_id, DAMIAO_PARAM_CODE_FB_POSITION, &pos,    DATA_TYPE_F32, false);
        insert_telemetry_value(act_id, DAMIAO_PARAM_CODE_FB_VELOCITY, &vel,    DATA_TYPE_F32, false);
        insert_telemetry_value(act_id, DAMIAO_PARAM_CODE_FB_TORQUE,   &torque, DATA_TYPE_F32, false);
    }

    insert_telemetry_value(act_id, DAMIAO_PARAM_CODE_FEEDBACK_TS, &timestamp, DATA_TYPE_F64, false);
}

void handle_damiao_can_message(uint8_t bus, const CAN_message_t* msg) {
    ASSERT_GLOBAL(msg->len == 8, ;, "Invalid Damiao msg len on bus %u for CAN id 0x%X: %u != 8", bus, msg->id, msg->len);

    // Register replies echo the motor's id in bytes 0-1, so route them by that id rather than by the CAN id they
    // arrived on. While a motor's MASTER_ID is being changed, its replies arrive on the new reply id but still come
    // from the motor's own (old) id. A feedback frame only matches this pattern if the motor is disabled and its
    // position decodes to within 0.07 rad of -PMAX, which is far outside any real joint range.
    bool is_register_reply = msg->buf[1] == 0 && is_damiao_slot(msg->buf[0]) &&
        (msg->buf[2] == DAMIAO_REG_READ || msg->buf[2] == DAMIAO_REG_WRITE || msg->buf[2] == DAMIAO_REG_SAVE);
    uint8_t act_id = is_register_reply ? msg->buf[0] : (uint8_t)(msg->id - DAMIAO_MASTER_ID_OFFSET);
    DamiaoMotorConfig* motor = (DamiaoMotorConfig*)get_actuator_config(act_id, ERROR_SCOPE_GLOBAL);
    if (motor == NULL) return;

    // Record the bus before the reply's values, so the host never sees a value without knowing which bus sent it.
    // The host's bus search depends on this: a slow reply from one bus must not be credited to the next one probed.
    insert_telemetry_value(act_id, DAMIAO_PARAM_CODE_BUS, &bus, DATA_TYPE_U8, true);

    if (is_register_reply) handle_damiao_register_reply(act_id, motor, msg);
    else handle_damiao_feedback(act_id, motor, msg);
}
