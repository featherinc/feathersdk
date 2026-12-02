#include "tchl.h"
#include "../comms/can.h"
#include "../actuator.h"
#include "../system.h"
#include <stdint.h>
#include <string.h>


// CAN ID of the control frame. It is shared by every motor, and carries the motor's id in its first data byte.
#define TCHL_CAN_CONTROL 0x010u

// Base CAN IDs of the frames sent to one motor. The frame's CAN ID is (base + motor id).
#define TCHL_CAN_READ_WRITE       0x100u
#define TCHL_CAN_POSITION         0x280u  // Instruction frame 2
#define TCHL_CAN_VELOCITY         0x300u  // Instruction frame 3
#define TCHL_CAN_TORQUE           0x380u  // Instruction frame 4
#define TCHL_CAN_REQUEST_FEEDBACK 0x400u  // Instruction frame 5

// Base CAN IDs of the frames one motor sends. The frame's CAN ID is (base + motor id).
#define TCHL_CAN_FAULT            0x080u
#define TCHL_CAN_READ_WRITE_REPLY 0x180u
#define TCHL_CAN_FEEDBACK_1       0x480u
#define TCHL_CAN_FEEDBACK_2       0x500u
#define TCHL_CAN_FEEDBACK_3       0x580u

// The bases are multiples of 0x80, so the low 7 bits of a motor's CAN ID are the motor id.
#define TCHL_CAN_MOTOR_ID_MASK 0x07Fu

// Byte 0 of a read/write frame and of its reply.
#define TCHL_RW_WRITE  0x00
#define TCHL_RW_READ   0x01
#define TCHL_RW_FAILED 0x80

// Control word bits.
#define TCHL_CONTROL_ENABLE         (1u << 0)
#define TCHL_CONTROL_PAUSE          (1u << 1)
#define TCHL_CONTROL_EMERGENCY_STOP (1u << 2)

// The actuator table has no type tag, and TCHL frames are plain standard-ID frames, so TCHL slots are marked with
// `set_tchl_slot()` (cleared by `free_actuator()`) to route frames without misreading another motor type's config.


// Writes the low `size` bytes of `value` to `buf`, low byte first.
static inline void tchl_put_le(uint8_t* buf, uint32_t value, uint8_t size) {
    for (uint8_t i = 0; i < size; i++) buf[i] = (uint8_t)(value >> (8u * i));
}

static inline uint16_t tchl_get_u16(const uint8_t* buf) {
    return (uint16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
}

static inline uint32_t tchl_get_u32(const uint8_t* buf) {
    return (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) | ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
}


bool tchl_handle_initialize_motor(uint32_t msg_id, void* payload) {
    (void)msg_id;  // Suppress unused parameter compiler warning.

    TCHLMotorInitPayload* init_payload = (TCHLMotorInitPayload*)payload;
    TCHLMotorConfig* new_config = &init_payload->config;

    // The motor id is part of every CAN ID, and id 0 is the control frame's broadcast address.
    uint8_t act_id = init_payload->actuator_id;
    ASSERT_LOCAL(act_id >= TCHL_MIN_CAN_ID && act_id <= TCHL_MAX_CAN_ID, false,
        "TCHL motor id %u out of range [%u, %u]", act_id, TCHL_MIN_CAN_ID, TCHL_MAX_CAN_ID);
    ASSERT_LOCAL(new_config->version < NUM_TCHLVersion, false,
        "TCHL motor %u version %u is not a known TCHL version", act_id, new_config->version);
    ASSERT_LOCAL(new_config->max_speed >= 0, false,
        "TCHL motor %u max_speed %d must not be negative", act_id, new_config->max_speed);
    ASSERT_LOCAL(new_config->max_torque >= 0 && new_config->max_torque <= TCHL_TORQUE_LIMIT, false,
        "TCHL motor %u max_torque %d out of range [0, %d]", act_id, new_config->max_torque, TCHL_TORQUE_LIMIT);

    // Create the new actuator
    if (!init_actuator(
        act_id, init_payload->allow_reinit, new_config, sizeof(TCHLMotorConfig), NUM_TCHLParamCode
    )) return false;

    // Create all of the telemetries for the actuator
    for (uint8_t i = 0; i < NUM_TCHLParamCode; i++) {
        TCHLParam param = tchl_all_params[i];
        uint16_t telem_size = MIN(param.max_telemetry_size, init_payload->max_telemetry_size);
        if (!add_actuator_param_telemetry(
            act_id, i, param.dtype, telem_size, init_payload->telem_inds[i]
        )) {
            free_actuator(act_id);
            return false;
        }
    }

    set_tchl_slot(act_id, true);
    feather_log("Initialized TCHL motor %u: version=%u, reduction ratio=%u",
        act_id, new_config->version, tchl_reduction_ratio[new_config->version]);
    return false;
}

// Macro to get a TCHL motor config and payload, checking that the actuator really is a TCHL motor.
#define GET_TCHL(_payload_type, _payload)                                                               \
    GET_ACTUATOR(TCHLMotorConfig, _payload_type, _payload, ERROR_SCOPE_LOCAL);                           \
    ASSERT_LOCAL(is_tchl_slot(pyld->actuator_id), false,                                                \
        "Actuator %u is not a TCHL motor", pyld->actuator_id);

// Macro to get a TCHL register parameter as `param`. Returns `false` early if the pcode is not a register.
#define GET_TCHL_REGISTER(_pcode)                                                                       \
    ASSERT_LOCAL(_pcode < NUM_TCHLParamCode, false, "Invalid TCHL parameter code %u", _pcode);          \
    TCHLParam param = tchl_all_params[_pcode];                                                          \
    ASSERT_LOCAL(param.address != 0, false,                                                             \
        "TCHL parameter code %u is not a register (it comes from the motor's own frames)", _pcode);

// Send a frame to one motor. Unused data bytes must be 0 or left out; they are always sent as 0.
static bool tchl_send(uint8_t can_bus, uint32_t base_can_id, uint8_t motor_id, const uint8_t data[8]) {
    return cansend(can_bus, false, base_can_id + motor_id, data, 8);
}

bool tchl_handle_read_param(uint32_t msg_id, void* payload) {
    GET_TCHL(TCHLReadParamPayload, payload); (void)act;
    GET_TCHL_REGISTER(pyld->pcode);
    ASSERT_LOCAL(param.readable, false, "TCHL parameter code %u is not readable", pyld->pcode);

    // A register is 16 or 32 bits wide, and must be read with exactly its own byte count.
    uint8_t data[8] = {TCHL_RW_READ, 0, 0, (uint8_t)dtype_size(param.dtype), 0, 0, 0, 0};
    tchl_put_le(&data[1], param.address, 2);
    tchl_send(pyld->can_bus, TCHL_CAN_READ_WRITE, pyld->actuator_id, data);
    return false;
}

bool tchl_handle_write_param(uint32_t msg_id, void* payload) {
    GET_TCHL(TCHLWriteParamPayload, payload); (void)act;
    GET_TCHL_REGISTER(pyld->pcode);
    ASSERT_LOCAL(param.writable, false, "TCHL parameter code %u is not writable", pyld->pcode);
    ASSERT_LOCAL(pyld->value >= param.min_value && pyld->value <= param.max_value, false,
        "TCHL pcode %u (address: 0x%04X) value %lld out of range [%lld, %lld]",
        pyld->pcode, param.address, (long long)pyld->value, (long long)param.min_value, (long long)param.max_value);

    // The range check above keeps the value within the register's type, so its low bytes are the register's bytes,
    // in two's complement for a negative value.
    uint8_t size = (uint8_t)dtype_size(param.dtype);
    uint8_t data[8] = {TCHL_RW_WRITE, 0, 0, size, 0, 0, 0, 0};
    tchl_put_le(&data[1], param.address, 2);
    tchl_put_le(&data[4], (uint32_t)pyld->value, size);
    tchl_send(pyld->can_bus, TCHL_CAN_READ_WRITE, pyld->actuator_id, data);
    return false;
}

bool tchl_handle_set_control_word(uint32_t msg_id, void* payload) {
    GET_TCHL(TCHLSetControlWordPayload, payload); (void)act;

    uint8_t control_word = (uint8_t)(
        (pyld->enable         ? TCHL_CONTROL_ENABLE         : 0u) |
        (pyld->pause          ? TCHL_CONTROL_PAUSE          : 0u) |
        (pyld->emergency_stop ? TCHL_CONTROL_EMERGENCY_STOP : 0u));

    // The control frame is not addressed by CAN ID: the motor id travels in the first data byte.
    uint8_t data[8] = {pyld->actuator_id, control_word, 0, 0, 0, 0, 0, 0};
    cansend(pyld->can_bus, false, TCHL_CAN_CONTROL, data, 8);
    return false;
}

bool tchl_handle_position_control(uint32_t msg_id, void* payload) {
    GET_TCHL(TCHLPositionControlPayload, payload);
    ASSERT_LOCAL(pyld->speed >= 0 && pyld->speed <= act->max_speed, false,
        "TCHL motor %u position command speed %d out of range [0, %d]", pyld->actuator_id, pyld->speed, act->max_speed);

    // Instruction frame 2: [position x 4, speed x 2, 0 = absolute | 1 = relative, 0].
    uint8_t data[8] = {0, 0, 0, 0, 0, 0, (uint8_t)(pyld->relative ? 1 : 0), 0};
    tchl_put_le(&data[0], (uint32_t)pyld->position, 4);
    tchl_put_le(&data[4], (uint16_t)pyld->speed, 2);
    tchl_send(pyld->can_bus, TCHL_CAN_POSITION, pyld->actuator_id, data);
    return false;
}

bool tchl_handle_velocity_control(uint32_t msg_id, void* payload) {
    GET_TCHL(TCHLVelocityControlPayload, payload);
    ASSERT_LOCAL(pyld->speed >= -act->max_speed && pyld->speed <= act->max_speed, false,
        "TCHL motor %u speed %d out of range [%d, %d]",
        pyld->actuator_id, pyld->speed, -act->max_speed, act->max_speed);

    // Instruction frame 3: [speed x 2, 0 x 6].
    uint8_t data[8] = {0};
    tchl_put_le(&data[0], (uint16_t)pyld->speed, 2);
    tchl_send(pyld->can_bus, TCHL_CAN_VELOCITY, pyld->actuator_id, data);
    return false;
}

bool tchl_handle_torque_control(uint32_t msg_id, void* payload) {
    GET_TCHL(TCHLTorqueControlPayload, payload);
    ASSERT_LOCAL(pyld->torque >= -act->max_torque && pyld->torque <= act->max_torque, false,
        "TCHL motor %u torque %d out of range [%d, %d]",
        pyld->actuator_id, pyld->torque, -act->max_torque, act->max_torque);

    // Instruction frame 4: [torque x 2, 0 x 6].
    uint8_t data[8] = {0};
    tchl_put_le(&data[0], (uint16_t)pyld->torque, 2);
    tchl_send(pyld->can_bus, TCHL_CAN_TORQUE, pyld->actuator_id, data);
    return false;
}

bool tchl_handle_request_feedback(uint32_t msg_id, void* payload) {
    GET_TCHL(TCHLRequestFeedbackPayload, payload); (void)act;
    ASSERT_LOCAL(pyld->frame < NUM_TCHLFeedbackFrame, false, "Invalid TCHL feedback frame %u", pyld->frame);

    // Instruction frame 5: [which feedback frame, 0 x 7].
    uint8_t data[8] = {pyld->frame, 0, 0, 0, 0, 0, 0, 0};
    tchl_send(pyld->can_bus, TCHL_CAN_REQUEST_FEEDBACK, pyld->actuator_id, data);
    return false;
}


///////////////////////
// Receiving frames //
///////////////////////


bool is_tchl_can_message(const CAN_message_t* msg) {
    if (msg->flags.extended) return false;
    switch (msg->id & ~TCHL_CAN_MOTOR_ID_MASK) {
        case TCHL_CAN_FAULT:
        case TCHL_CAN_READ_WRITE_REPLY:
        case TCHL_CAN_FEEDBACK_1:
        case TCHL_CAN_FEEDBACK_2:
        case TCHL_CAN_FEEDBACK_3:
            return is_tchl_slot(msg->id & TCHL_CAN_MOTOR_ID_MASK);
        default:
            return false;
    }
}

// What the error code of a failed read/write reply means.
static const char* tchl_rw_error_name(uint8_t error_code) {
    switch (error_code) {
        case 1: return "incorrect address";
        case 2: return "incorrect instruction";
        case 3: return "incorrect data length";
        case 4: return "incorrect data size";
        case 5: return "data frame is missing bytes";
        default: return "unknown error";
    }
}

// Read/write replies look like [status, address lo, address hi, byte count, value x byte count]. A write
// acknowledgement echoes the value it wrote, so it updates the register's telemetry like a read does. A failed
// read/write is answered with [TCHL_RW_FAILED, error code] and does not say which register it was for.
runtime_static void handle_tchl_register_reply(uint8_t act_id, const CAN_message_t* msg) {
    ASSERT_GLOBAL(msg->len >= 2, ;, "TCHL register reply from motor %u too short: %u", act_id, msg->len);

    uint8_t status = msg->buf[0];
    ASSERT_GLOBAL(status != TCHL_RW_FAILED, ;, "TCHL motor %u rejected a register read/write: error %u (%s)",
        act_id, msg->buf[1], tchl_rw_error_name(msg->buf[1]));
    ASSERT_GLOBAL(status == TCHL_RW_READ || status == TCHL_RW_WRITE, ;,
        "TCHL register reply status unknown for motor %u: 0x%X", act_id, status);
    ASSERT_GLOBAL(msg->len >= 4, ;, "TCHL register reply from motor %u too short: %u", act_id, msg->len);

    uint16_t address = tchl_get_u16(&msg->buf[1]);
    uint8_t pcode = tchl_address_to_pcode(address);
    ASSERT_GLOBAL(pcode < NUM_TCHLParamCode, ;,
        "TCHL motor %u replied with unknown register 0x%04X", act_id, address);
    TCHLParam param = tchl_all_params[pcode];

    uint8_t size = msg->buf[3];
    ASSERT_GLOBAL(size == dtype_size(param.dtype) && msg->len >= 4u + size, ;,
        "TCHL register 0x%04X reply size mismatch for motor %u: expected %u bytes, got byte count %u in %u data bytes",
        address, act_id, (unsigned)dtype_size(param.dtype), size, msg->len);

    // The value is little-endian, same as the host, so it can be copied as-is.
    uint8_t value[4] = {0};
    memcpy(value, &msg->buf[4], size);
    insert_telemetry_value(act_id, pcode, value, param.dtype, true);
}

// The values of one feedback frame share a FEEDBACKn_TS, written last. A reader that sees the same timestamp before
// and after reading the values knows they all came from one frame.

// Feedback frame 1: [position x 4, speed x 2, torque << 3 | state << 1 | enabled (16 bits)].
runtime_static void handle_tchl_feedback_1(uint8_t act_id, const CAN_message_t* msg) {
    double timestamp = (double)currtime_ns() * 1e-9;

    int32_t position = (int32_t)tchl_get_u32(&msg->buf[0]);
    int16_t velocity = (int16_t)tchl_get_u16(&msg->buf[4]);
    uint16_t packed = tchl_get_u16(&msg->buf[6]);

    // The torque is a 13-bit two's complement number in the top bits.
    int32_t torque_bits = packed >> 3;
    int16_t torque = (int16_t)((torque_bits & 0x1000) ? torque_bits - 0x2000 : torque_bits);
    uint8_t state = (uint8_t)((packed >> 1) & 0x3u);
    uint8_t enabled = (uint8_t)(packed & 0x1u);

    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FB_POSITION, &position, DATA_TYPE_I32, false);
    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FB_VELOCITY, &velocity, DATA_TYPE_I16, false);
    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FB_TORQUE,   &torque,   DATA_TYPE_I16, false);
    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FB_STATE,    &state,    DATA_TYPE_U8,  false);
    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FB_ENABLED,  &enabled,  DATA_TYPE_U8,  false);
    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FEEDBACK1_TS, &timestamp, DATA_TYPE_F64, false);
}

// Feedback frame 2: [position demand x 4, speed demand x 2, torque demand x 2].
runtime_static void handle_tchl_feedback_2(uint8_t act_id, const CAN_message_t* msg) {
    double timestamp = (double)currtime_ns() * 1e-9;

    int32_t position = (int32_t)tchl_get_u32(&msg->buf[0]);
    int16_t velocity = (int16_t)tchl_get_u16(&msg->buf[4]);
    int16_t torque = (int16_t)tchl_get_u16(&msg->buf[6]);

    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FB_POSITION_DEMAND, &position, DATA_TYPE_I32, false);
    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FB_VELOCITY_DEMAND, &velocity, DATA_TYPE_I16, false);
    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FB_TORQUE_DEMAND,   &torque,   DATA_TYPE_I16, false);
    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FEEDBACK2_TS, &timestamp, DATA_TYPE_F64, false);
}

// Feedback frame 3: [position deviation x 4, status word x 2, fault code x 2].
runtime_static void handle_tchl_feedback_3(uint8_t act_id, const CAN_message_t* msg) {
    double timestamp = (double)currtime_ns() * 1e-9;

    int32_t deviation = (int32_t)tchl_get_u32(&msg->buf[0]);
    uint16_t status_word = tchl_get_u16(&msg->buf[4]);
    uint16_t fault_code = tchl_get_u16(&msg->buf[6]);

    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FB_POSITION_DEVIATION, &deviation,   DATA_TYPE_I32, false);
    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FB_STATUS_WORD,        &status_word, DATA_TYPE_U16, false);
    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FB_FAULT_CODE,         &fault_code,  DATA_TYPE_U16, false);
    insert_telemetry_value(act_id, TCHL_PARAM_CODE_FEEDBACK3_TS, &timestamp, DATA_TYPE_F64, false);
}

void handle_tchl_can_message(uint8_t bus, const CAN_message_t* msg) {
    uint32_t base_can_id = msg->id & ~TCHL_CAN_MOTOR_ID_MASK;
    uint8_t act_id = (uint8_t)(msg->id & TCHL_CAN_MOTOR_ID_MASK);
    if (get_actuator_config(act_id, ERROR_SCOPE_GLOBAL) == NULL) return;

    // Feedback frames are always 8 bytes on CAN 2.0. The fault frame and failed read/write replies only define their
    // first 2 bytes, so those check their own length.
    bool is_feedback = base_can_id == TCHL_CAN_FEEDBACK_1 || base_can_id == TCHL_CAN_FEEDBACK_2 ||
        base_can_id == TCHL_CAN_FEEDBACK_3;
    ASSERT_GLOBAL(!is_feedback || msg->len == 8, ;,
        "Invalid TCHL feedback len on bus %u for CAN id 0x%X: %u != 8", bus, msg->id, msg->len);

    // Record the bus before the frame's values, so the host never sees a value without knowing which bus sent it.
    // The host's bus search depends on this: a slow reply from one bus must not be credited to the next one probed.
    insert_telemetry_value(act_id, TCHL_PARAM_CODE_BUS, &bus, DATA_TYPE_U8, true);

    switch (base_can_id) {
        case TCHL_CAN_READ_WRITE_REPLY: handle_tchl_register_reply(act_id, msg); break;
        case TCHL_CAN_FEEDBACK_1:       handle_tchl_feedback_1(act_id, msg);     break;
        case TCHL_CAN_FEEDBACK_2:       handle_tchl_feedback_2(act_id, msg);     break;
        case TCHL_CAN_FEEDBACK_3:       handle_tchl_feedback_3(act_id, msg);     break;
        case TCHL_CAN_FAULT: {
            // Sent by the motor on its own when a fault occurs: [fault code x 2].
            ASSERT_GLOBAL(msg->len >= 2, ;, "TCHL fault frame from motor %u too short: %u", act_id, msg->len);
            uint16_t fault_code = tchl_get_u16(&msg->buf[0]);
            insert_telemetry_value(act_id, TCHL_PARAM_CODE_FAULT_CODE, &fault_code, DATA_TYPE_U16, true);
            break;
        }
        default:
            set_global_error_msg("TCHL message on bus %u has unhandled CAN id 0x%X", bus, msg->id);
    }
}
