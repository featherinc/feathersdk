#include "../../../src/logging.c"
#include "../../../src/system.c"
#include "../../../src/comms/comms.c"
#include "../../../src/comms/can.c"
#include "../../../src/comms/ethernet.c"
#include "../../../src/actuator.c"
#include "../../../src/commands/realhand.c"
#include "../../../src/commands/ezmotion.c"
#include "../../../src/commands/soc.c"
#include "../../../src/commands/robstride.c"
#include "../../../src/commands/damiao.c"
#include "../../../src/commands/tchl.c"
#include "../../framework.h"
#include "../../../src/commands/tchl.h"
#include <linux/can.h>

extern uint8_t num_can_lines;
extern uint8_t _testing_can_buf[MAX_NUM_CAN_LINES][sizeof(struct can_frame)];
extern bool _testing_can_buf_used;
extern float can_last_loads[];
extern uint64_t can_last_times_ns[];

static const uint32_t kMsgId = 1u;
static const uint8_t kId = 0x05;
static const uint8_t kOtherId = 0x06;
static const uint8_t kCanBus = 1u;
static const int16_t kMaxSpeed = 20000;
static const int16_t kMaxTorque = 1000;

static void can_setup(void) {
    num_can_lines = 3;
    _testing_can_buf_used = true;
    memset(can_last_loads, 0, sizeof(float) * MAX_NUM_CAN_LINES);
    memset(can_last_times_ns, 0, sizeof(uint64_t) * MAX_NUM_CAN_LINES);
    set_comms_config(&(CommsConfig)DEFAULT_COMMS_CONFIG);
    memset(_testing_can_buf, 0, sizeof(_testing_can_buf));
}

static TCHLMotorInitPayload init_payload(uint8_t act_id) {
    TCHLMotorInitPayload payload = {0};
    payload.actuator_id = act_id;
    payload.allow_reinit = true;
    payload.config.version = TCHL_VERSION_TCHL_17_101;
    payload.config.max_speed = kMaxSpeed;
    payload.config.max_torque = kMaxTorque;
    payload.max_telemetry_size = UINT16_MAX;
    for (uint8_t i = 0; i < NUM_TCHLParamCode; i++) payload.telem_inds[i] = (uint16_t)(100u + i);
    return payload;
}

static test_result_t init_motor(uint8_t act_id) {
    TCHLMotorInitPayload payload = init_payload(act_id);
    TEST_ASSERT(!tchl_handle_initialize_motor(kMsgId, &payload), "init returns false for the default success");
    TEST_ASSERT_NO_ERROR_MESSAGES("tchl_handle_initialize_motor");
    return TEST_SUCCESS;
}

// Checks the last frame sent on kCanBus, then clears it so a command that sends nothing can be told apart.
static test_result_t assert_frame(uint32_t can_id, const uint8_t* expect) {
    struct can_frame got = {0};
    memcpy(&got, _testing_can_buf[kCanBus], sizeof(got));
    memset(_testing_can_buf, 0, sizeof(_testing_can_buf));
    TEST_ASSERT(got.can_id == can_id, "can id 0x%X, expected 0x%X", got.can_id, can_id);
    TEST_ASSERT(got.can_dlc == 8, "dlc %u", got.can_dlc);
    TEST_ASSERT(memcmp(got.data, expect, 8) == 0,
        "payload %02X %02X %02X %02X %02X %02X %02X %02X, expected %02X %02X %02X %02X %02X %02X %02X %02X",
        got.data[0], got.data[1], got.data[2], got.data[3], got.data[4], got.data[5], got.data[6], got.data[7],
        expect[0], expect[1], expect[2], expect[3], expect[4], expect[5], expect[6], expect[7]);
    return TEST_SUCCESS;
}

static test_result_t assert_nothing_sent(void) {
    static const uint8_t empty[sizeof(_testing_can_buf)] = {0};
    TEST_ASSERT(memcmp(_testing_can_buf, empty, sizeof(empty)) == 0, "a CAN frame was sent");
    return TEST_SUCCESS;
}

static uint32_t num_values(uint8_t act_id, uint16_t pcode) {
    ActuatorParamTelemetry* telem = get_actuator_param_telemetry(act_id, pcode, ERROR_SCOPE_LOCAL);
    if (telem == NULL) return 0;
    return ((uint32_t)telem->end_ind + telem->max_size - telem->start_ind) % telem->max_size;
}

// The newest value of an integer telemetry ring. INT64_MIN if there is none.
static int64_t latest(uint8_t act_id, uint16_t pcode) {
    ActuatorParamTelemetry* telem = get_actuator_param_telemetry(act_id, pcode, ERROR_SCOPE_LOCAL);
    if (telem == NULL || telem->end_ind == telem->start_ind) return INT64_MIN;
    uint16_t last = (uint16_t)((telem->end_ind + telem->max_size - 1u) % telem->max_size);
    int64_t value = 0;
    dtype_cast(
        &value, DATA_TYPE_I64, (uint8_t*)telem->values + (size_t)last * dtype_size(telem->dtype), telem->dtype,
        ERROR_SCOPE_LOCAL
    );
    return value;
}

static CAN_message_t make_msg(uint32_t id, const uint8_t* data, uint8_t len) {
    CAN_message_t msg = {0};
    msg.id = id;
    msg.len = len;
    memcpy(msg.buf, data, len);
    return msg;
}


DECLARE_TEST(test_tchl_initialize_motor) {
    reset_actuators();
    can_setup();

    // Id 0 is the control frame's broadcast address, and ids above 127 do not fit in a CAN ID's motor id bits.
    TCHLMotorInitPayload payload = init_payload(0);
    TEST_ASSERT(!tchl_handle_initialize_motor(kMsgId, &payload), "id 0");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("out of range [1, 127]");
    payload = init_payload(128);
    TEST_ASSERT(!tchl_handle_initialize_motor(kMsgId, &payload), "id 128");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("out of range [1, 127]");

    payload = init_payload(kId);
    payload.config.version = NUM_TCHLVersion;
    TEST_ASSERT(!tchl_handle_initialize_motor(kMsgId, &payload), "unknown version");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("version 1 is not a known TCHL version");
    payload = init_payload(kId);
    payload.config.max_speed = -1;
    TEST_ASSERT(!tchl_handle_initialize_motor(kMsgId, &payload), "negative max_speed");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("max_speed -1 must not be negative");
    payload = init_payload(kId);
    payload.config.max_torque = 3001;
    TEST_ASSERT(!tchl_handle_initialize_motor(kMsgId, &payload), "max_torque too large");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("max_torque 3001 out of range [0, 3000]");
    TEST_ASSERT(!is_tchl_slot(kId), "a rejected init claims no slot");
    TEST_ASSERT(get_actuator_config(kId, ERROR_SCOPE_LOCAL) == NULL, "a rejected init creates no actuator");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("not initialized");

    TEST_ASSERT_STACKED(init_motor(kId), "init");
    TEST_ASSERT(is_tchl_slot(kId), "slot marked");
    TCHLMotorConfig* motor = (TCHLMotorConfig*)get_actuator_config(kId, ERROR_SCOPE_LOCAL);
    TEST_ASSERT(motor != NULL && motor->version == TCHL_VERSION_TCHL_17_101
        && motor->max_speed == kMaxSpeed && motor->max_torque == kMaxTorque, "config stored");
    for (uint8_t i = 0; i < NUM_TCHLParamCode; i++) {
        ActuatorParamTelemetry* telem = get_actuator_param_telemetry(kId, i, ERROR_SCOPE_LOCAL);
        TEST_ASSERT(telem != NULL && telem->dtype == tchl_all_params[i].dtype, "telemetry ring %u", i);
    }
    TEST_ASSERT(NUM_TCHLParamCode <= MAX_NUM_ACTUATOR_PARAM_TELEMETRIES, "more pcodes than rings per actuator");
    TEST_ASSERT_STACKED(assert_nothing_sent(), "init sends nothing to the motor");

    payload = init_payload(kId);
    payload.allow_reinit = false;
    TEST_ASSERT(!tchl_handle_initialize_motor(kMsgId, &payload), "second init without allow_reinit");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("already initialized");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_commands_need_a_tchl_motor) {
    reset_actuators();
    can_setup();

    TCHLReadParamPayload read = {.actuator_id = kId, .can_bus = kCanBus, .pcode = TCHL_PARAM_CODE_CONTROL_MODE};
    TEST_ASSERT(!tchl_handle_read_param(kMsgId, &read), "uninitialized");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("not initialized");

    // Another motor type in the slot: its config must not be read as a TCHL config.
    DamiaoMotorInitPayload damiao = {0};
    damiao.actuator_id = kId;
    damiao.max_telemetry_size = UINT16_MAX;
    TEST_ASSERT(!damiao_handle_initialize_motor(kMsgId, &damiao), "damiao init");
    TEST_ASSERT_NO_ERROR_MESSAGES("damiao_handle_initialize_motor");

    TCHLWriteParamPayload write = {.actuator_id = kId, .can_bus = kCanBus, .pcode = TCHL_PARAM_CODE_CONTROL_MODE, .value = 1};
    TCHLSetControlWordPayload control = {.actuator_id = kId, .can_bus = kCanBus, .enable = true};
    TCHLPositionControlPayload position = {.actuator_id = kId, .can_bus = kCanBus, .position = 1, .speed = 1};
    TCHLVelocityControlPayload velocity = {.actuator_id = kId, .can_bus = kCanBus, .speed = 1};
    TCHLTorqueControlPayload torque = {.actuator_id = kId, .can_bus = kCanBus, .torque = 1};
    TCHLRequestFeedbackPayload feedback = {.actuator_id = kId, .can_bus = kCanBus, .frame = 0};

    TEST_ASSERT(!tchl_handle_read_param(kMsgId, &read), "read");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("is not a TCHL motor");
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "write");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("is not a TCHL motor");
    TEST_ASSERT(!tchl_handle_set_control_word(kMsgId, &control), "control word");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("is not a TCHL motor");
    TEST_ASSERT(!tchl_handle_position_control(kMsgId, &position), "position");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("is not a TCHL motor");
    TEST_ASSERT(!tchl_handle_velocity_control(kMsgId, &velocity), "velocity");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("is not a TCHL motor");
    TEST_ASSERT(!tchl_handle_torque_control(kMsgId, &torque), "torque");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("is not a TCHL motor");
    TEST_ASSERT(!tchl_handle_request_feedback(kMsgId, &feedback), "request feedback");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("is not a TCHL motor");
    TEST_ASSERT_STACKED(assert_nothing_sent(), "rejected commands send nothing");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_read_param) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");

    TCHLReadParamPayload read = {.actuator_id = kId, .can_bus = kCanBus, .pcode = TCHL_PARAM_CODE_FB_POSITION};
    TEST_ASSERT(!tchl_handle_read_param(kMsgId, &read), "feedback value");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("is not a register");

    read.pcode = TCHL_PARAM_CODE_CONTROL_MODE_TS;
    TEST_ASSERT(!tchl_handle_read_param(kMsgId, &read), "timestamp pcode");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("is not a register");

    read.pcode = NUM_TCHLParamCode;
    TEST_ASSERT(!tchl_handle_read_param(kMsgId, &read), "pcode past the end");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("Invalid TCHL parameter code");
    TEST_ASSERT_STACKED(assert_nothing_sent(), "rejected reads send nothing");

    // [read, address lo, address hi, byte count], to 0x100 + id. 16-bit registers are read with byte count 2.
    read.pcode = TCHL_PARAM_CODE_CONTROL_MODE;
    TEST_ASSERT(!tchl_handle_read_param(kMsgId, &read), "read ok");
    uint8_t mode[8] = {0x01, 0x00, 0x1A, 0x02, 0, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x100u + kId, mode), "CONTROL_MODE read frame");

    // 32-bit registers are read with byte count 4.
    read.pcode = TCHL_PARAM_CODE_BUS_VOLTAGE;
    TEST_ASSERT(!tchl_handle_read_param(kMsgId, &read), "read ok");
    uint8_t voltage[8] = {0x01, 0x2A, 0x1A, 0x04, 0, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x100u + kId, voltage), "BUS_VOLTAGE read frame");

    TEST_ASSERT_NO_ERROR_MESSAGES("tchl_handle_read_param");
    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_write_param) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");

    TCHLWriteParamPayload write = {
        .actuator_id = kId, .can_bus = kCanBus, .pcode = TCHL_PARAM_CODE_FIRMWARE_VERSION, .value = 1,
    };
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "read-only register");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("is not writable");

    write.pcode = TCHL_PARAM_CODE_FB_TORQUE;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "feedback value");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("is not a register");

    write.pcode = TCHL_PARAM_CODE_CONTROL_MODE_TS;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "timestamp pcode");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("is not a register");

    write.pcode = NUM_TCHLParamCode;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "pcode past the end");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("Invalid TCHL parameter code");

    // The synchronous modes cannot be driven, so they cannot be selected either.
    write.pcode = TCHL_PARAM_CODE_CONTROL_MODE;
    write.value = TCHL_CONTROL_MODE_SYNC_POSITION;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "sync mode");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("value 8 out of range [1, 4]");
    write.value = 0;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "mode 0");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("value 0 out of range [1, 4]");

    // SAVE_CONFIG also means "restore the factory configuration" when written with 66. Only saving is allowed.
    write.pcode = TCHL_PARAM_CODE_SAVE_CONFIG;
    write.value = 66;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "factory reset");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("value 66 out of range [55, 55]");

    write.pcode = TCHL_PARAM_CODE_TORQUE_SPEED_LIMIT;
    write.value = 6001;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "above the register's range");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("value 6001 out of range [-6000, 6000]");
    TEST_ASSERT_STACKED(assert_nothing_sent(), "rejected writes send nothing");

    // The frames below are the ones in the manual's control examples (sections 5.1 and 5.7), for motor id kId.
    // [write, address lo, address hi, byte count, value low byte first], to 0x100 + id.
    write.pcode = TCHL_PARAM_CODE_CONTROL_MODE;
    write.value = TCHL_CONTROL_MODE_POSITION;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "write ok");
    uint8_t mode[8] = {0x00, 0x00, 0x1A, 0x02, 0x01, 0x00, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x100u + kId, mode), "position mode");

    write.pcode = TCHL_PARAM_CODE_ACCELERATION_TIME;
    write.value = 400;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "write ok");
    uint8_t accel[8] = {0x00, 0x11, 0x1A, 0x02, 0x90, 0x01, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x100u + kId, accel), "400 ms acceleration time");

    write.pcode = TCHL_PARAM_CODE_TORQUE_RAMP;
    write.value = 1000;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "write ok");
    uint8_t ramp[8] = {0x00, 0x18, 0x1A, 0x04, 0xE8, 0x03, 0x00, 0x00};
    TEST_ASSERT_STACKED(assert_frame(0x100u + kId, ramp), "torque ramp, a 32-bit register");

    write.pcode = TCHL_PARAM_CODE_TORQUE_SPEED_LIMIT;
    write.value = 100;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "write ok");
    uint8_t limit[8] = {0x00, 0x17, 0x1A, 0x02, 0x64, 0x00, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x100u + kId, limit), "100 rpm torque-mode speed limit");

    // Negative values are sent in two's complement, in as many bytes as the register has.
    write.value = -100;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "write ok");
    uint8_t negative16[8] = {0x00, 0x17, 0x1A, 0x02, 0x9C, 0xFF, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x100u + kId, negative16), "negative 16-bit value");

    write.pcode = TCHL_PARAM_CODE_POSITION_LIMIT_NEGATIVE;
    write.value = -2;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "write ok");
    uint8_t negative32[8] = {0x00, 0x32, 0x1A, 0x04, 0xFE, 0xFF, 0xFF, 0xFF};
    TEST_ASSERT_STACKED(assert_frame(0x100u + kId, negative32), "negative 32-bit value");

    // The top of an unsigned 32-bit register does not fit in an int32.
    write.pcode = TCHL_PARAM_CODE_POSITION_DEVIATION_THRESHOLD;
    write.value = 0xFFFFFFFFLL;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "write ok");
    uint8_t unsigned32[8] = {0x00, 0x36, 0x1A, 0x04, 0xFF, 0xFF, 0xFF, 0xFF};
    TEST_ASSERT_STACKED(assert_frame(0x100u + kId, unsigned32), "largest unsigned 32-bit value");
    write.value = 0x100000000LL;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "one past the largest unsigned 32-bit value");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("out of range [0, 4294967295]");

    write.pcode = TCHL_PARAM_CODE_SAVE_CONFIG;
    write.value = TCHL_SAVE_CONFIG_VALUE;
    TEST_ASSERT(!tchl_handle_write_param(kMsgId, &write), "write ok");
    uint8_t save[8] = {0x00, 0x3C, 0x1A, 0x02, 55, 0x00, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x100u + kId, save), "save config");

    TEST_ASSERT_NO_ERROR_MESSAGES("tchl_handle_write_param");
    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_set_control_word) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");

    // The control frame goes to CAN ID 0x10 for every motor: [motor id, control word].
    TCHLSetControlWordPayload control = {.actuator_id = kId, .can_bus = kCanBus, .enable = true};
    TEST_ASSERT(!tchl_handle_set_control_word(kMsgId, &control), "enable");
    uint8_t enable[8] = {kId, 0x01, 0, 0, 0, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x10u, enable), "enable");

    control.pause = true;
    TEST_ASSERT(!tchl_handle_set_control_word(kMsgId, &control), "pause");
    uint8_t pause[8] = {kId, 0x03, 0, 0, 0, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x10u, pause), "enabled and paused");

    control.pause = false;
    control.emergency_stop = true;
    TEST_ASSERT(!tchl_handle_set_control_word(kMsgId, &control), "emergency stop");
    uint8_t stop[8] = {kId, 0x05, 0, 0, 0, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x10u, stop), "enabled and emergency stopped");

    // All bits clear is the disable frame. It must still be sent.
    control.enable = false;
    control.emergency_stop = false;
    memset(_testing_can_buf, 0xFF, sizeof(_testing_can_buf));
    TEST_ASSERT(!tchl_handle_set_control_word(kMsgId, &control), "disable");
    uint8_t disable[8] = {kId, 0x00, 0, 0, 0, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x10u, disable), "disable");

    TEST_ASSERT_NO_ERROR_MESSAGES("tchl_handle_set_control_word");
    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_position_control) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");

    // The manual's example (section 5.1): run to absolute position 13107200 at 3000 rpm.
    TCHLPositionControlPayload position = {
        .actuator_id = kId, .can_bus = kCanBus, .position = 13107200, .speed = 0x4000, .relative = false,
    };
    TEST_ASSERT(!tchl_handle_position_control(kMsgId, &position), "absolute");
    uint8_t absolute[8] = {0x00, 0x00, 0xC8, 0x00, 0x00, 0x40, 0x00, 0};
    TEST_ASSERT_STACKED(assert_frame(0x280u + kId, absolute), "absolute move");

    position.relative = true;
    TEST_ASSERT(!tchl_handle_position_control(kMsgId, &position), "relative");
    uint8_t relative[8] = {0x00, 0x00, 0xC8, 0x00, 0x00, 0x40, 0x01, 0};
    TEST_ASSERT_STACKED(assert_frame(0x280u + kId, relative), "relative move");

    position.position = -13107200;
    position.speed = kMaxSpeed;
    TEST_ASSERT(!tchl_handle_position_control(kMsgId, &position), "negative");
    uint8_t negative[8] = {0x00, 0x00, 0x38, 0xFF, 0x20, 0x4E, 0x01, 0};
    TEST_ASSERT_STACKED(assert_frame(0x280u + kId, negative), "negative position at the speed limit");

    position.speed = (int16_t)(kMaxSpeed + 1);
    TEST_ASSERT(!tchl_handle_position_control(kMsgId, &position), "above max_speed");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("position command speed 20001 out of range [0, 20000]");
    position.speed = -1;
    TEST_ASSERT(!tchl_handle_position_control(kMsgId, &position), "negative speed");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("position command speed -1 out of range [0, 20000]");
    TEST_ASSERT_STACKED(assert_nothing_sent(), "rejected commands send nothing");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_velocity_control) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");

    TCHLVelocityControlPayload velocity = {.actuator_id = kId, .can_bus = kCanBus, .speed = 0x4000};
    TEST_ASSERT(!tchl_handle_velocity_control(kMsgId, &velocity), "forward");
    uint8_t forward[8] = {0x00, 0x40, 0, 0, 0, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x300u + kId, forward), "3000 rpm");

    velocity.speed = (int16_t)-kMaxSpeed;
    TEST_ASSERT(!tchl_handle_velocity_control(kMsgId, &velocity), "reverse");
    uint8_t reverse[8] = {0xE0, 0xB1, 0, 0, 0, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x300u + kId, reverse), "reverse at the speed limit");

    velocity.speed = 0;
    memset(_testing_can_buf, 0xFF, sizeof(_testing_can_buf));
    TEST_ASSERT(!tchl_handle_velocity_control(kMsgId, &velocity), "stop");
    uint8_t stop[8] = {0};
    TEST_ASSERT_STACKED(assert_frame(0x300u + kId, stop), "zero speed is still sent");

    velocity.speed = (int16_t)(kMaxSpeed + 1);
    TEST_ASSERT(!tchl_handle_velocity_control(kMsgId, &velocity), "above max_speed");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("speed 20001 out of range [-20000, 20000]");
    velocity.speed = (int16_t)(-kMaxSpeed - 1);
    TEST_ASSERT(!tchl_handle_velocity_control(kMsgId, &velocity), "below -max_speed");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("speed -20001 out of range [-20000, 20000]");
    velocity.speed = INT16_MIN;
    TEST_ASSERT(!tchl_handle_velocity_control(kMsgId, &velocity), "most negative speed");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("speed -32768 out of range");
    TEST_ASSERT_STACKED(assert_nothing_sent(), "rejected commands send nothing");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_torque_control) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");

    // The manual's example (section 5.7): 100 is 10% of rated torque.
    TCHLTorqueControlPayload torque = {.actuator_id = kId, .can_bus = kCanBus, .torque = 100};
    TEST_ASSERT(!tchl_handle_torque_control(kMsgId, &torque), "positive");
    uint8_t positive[8] = {0x64, 0x00, 0, 0, 0, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x380u + kId, positive), "a tenth of rated torque");

    torque.torque = (int16_t)-kMaxTorque;
    TEST_ASSERT(!tchl_handle_torque_control(kMsgId, &torque), "negative");
    uint8_t negative[8] = {0x18, 0xFC, 0, 0, 0, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(0x380u + kId, negative), "negative torque at the limit");

    torque.torque = (int16_t)(kMaxTorque + 1);
    TEST_ASSERT(!tchl_handle_torque_control(kMsgId, &torque), "above max_torque");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("torque 1001 out of range [-1000, 1000]");
    torque.torque = (int16_t)(-kMaxTorque - 1);
    TEST_ASSERT(!tchl_handle_torque_control(kMsgId, &torque), "below -max_torque");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("torque -1001 out of range [-1000, 1000]");
    TEST_ASSERT_STACKED(assert_nothing_sent(), "rejected commands send nothing");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_request_feedback) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");

    TCHLRequestFeedbackPayload request = {.actuator_id = kId, .can_bus = kCanBus, .frame = 0};
    for (uint8_t frame = 0; frame < NUM_TCHLFeedbackFrame; frame++) {
        request.frame = frame;
        memset(_testing_can_buf, 0xFF, sizeof(_testing_can_buf));
        TEST_ASSERT(!tchl_handle_request_feedback(kMsgId, &request), "request %u", frame);
        uint8_t expect[8] = {frame, 0, 0, 0, 0, 0, 0, 0};
        TEST_ASSERT_STACKED(assert_frame(0x400u + kId, expect), "request for feedback frame %u", frame + 1);
    }

    request.frame = NUM_TCHLFeedbackFrame;
    TEST_ASSERT(!tchl_handle_request_feedback(kMsgId, &request), "no such frame");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("Invalid TCHL feedback frame 3");
    TEST_ASSERT_STACKED(assert_nothing_sent(), "rejected requests send nothing");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_register_reply) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");
    TEST_ASSERT_STACKED(init_motor(kOtherId), "init other");

    // Read reply: [0x01, address lo, address hi, byte count, value low byte first], on 0x180 + id.
    uint8_t read16[8] = {0x01, 0x00, 0x1A, 0x02, 0x03, 0x00, 0, 0};
    CAN_message_t msg = make_msg(0x180u + kId, read16, 8);
    TEST_ASSERT(is_tchl_can_message(&msg), "claimed as TCHL");
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_CONTROL_MODE) == TCHL_CONTROL_MODE_TORQUE, "16-bit value recorded");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_CONTROL_MODE) == 1, "one value");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_CONTROL_MODE_TS) == 1, "one timestamp");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_BUS) == kCanBus, "bus recorded");
    TEST_ASSERT(num_values(kOtherId, TCHL_PARAM_CODE_CONTROL_MODE) == 0, "nothing recorded on the other motor");

    // 48 V bus: 48000 mV in a 32-bit register.
    uint8_t read32[8] = {0x01, 0x2A, 0x1A, 0x04, 0x80, 0xBB, 0x00, 0x00};
    msg = make_msg(0x180u + kId, read32, 8);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_BUS_VOLTAGE) == 48000, "32-bit value recorded");

    // Signed registers keep their sign.
    uint8_t negative16[8] = {0x01, 0x17, 0x1A, 0x02, 0x9C, 0xFF, 0, 0};
    msg = make_msg(0x180u + kId, negative16, 8);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_TORQUE_SPEED_LIMIT) == -100, "negative 16-bit value recorded");
    uint8_t negative32[8] = {0x01, 0x32, 0x1A, 0x04, 0xFE, 0xFF, 0xFF, 0xFF};
    msg = make_msg(0x180u + kId, negative32, 8);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_POSITION_LIMIT_NEGATIVE) == -2, "negative 32-bit value recorded");

    // Unsigned 32-bit registers do not turn negative.
    uint8_t unsigned32[8] = {0x01, 0x36, 0x1A, 0x04, 0xFF, 0xFF, 0xFF, 0xFF};
    msg = make_msg(0x180u + kId, unsigned32, 8);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_POSITION_DEVIATION_THRESHOLD) == 0xFFFFFFFFLL, "unsigned 32-bit value");

    // A write acknowledgement echoes the value, and is recorded like a read.
    uint8_t ack[8] = {0x00, 0x11, 0x1A, 0x02, 0x90, 0x01, 0, 0};
    msg = make_msg(0x180u + kOtherId, ack, 8);
    handle_tchl_can_message(2, &msg);
    TEST_ASSERT(latest(kOtherId, TCHL_PARAM_CODE_ACCELERATION_TIME) == 400, "write ack recorded");
    TEST_ASSERT(num_values(kOtherId, TCHL_PARAM_CODE_ACCELERATION_TIME_TS) == 1, "write ack stamped");
    TEST_ASSERT(latest(kOtherId, TCHL_PARAM_CODE_BUS) == 2, "bus recorded per motor");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_ACCELERATION_TIME) == 0, "nothing recorded on the first motor");

    // A 16-bit reply may leave out the unused trailing bytes.
    uint8_t short16[6] = {0x01, 0x2C, 0x1A, 0x02, 45, 0};
    msg = make_msg(0x180u + kId, short16, 6);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_MOS_TEMPERATURE) == 45, "6-byte reply recorded");
    TEST_ASSERT_NO_ERROR_MESSAGES("handle_tchl_can_message");

    // Failure: [0x80, error code]. It does not name the register, so nothing can be recorded.
    uint8_t failed[8] = {0x80, 0x01, 0, 0, 0, 0, 0, 0};
    msg = make_msg(0x180u + kId, failed, 8);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("TCHL motor 5 rejected a register read/write: error 1 (incorrect address)");
    failed[1] = 4;
    msg = make_msg(0x180u + kId, failed, 2);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("error 4 (incorrect data size)");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_CONTROL_MODE) == 1, "a failure records no value");

    uint8_t unknown_status[8] = {0x02, 0x00, 0x1A, 0x02, 0x01, 0x00, 0, 0};
    msg = make_msg(0x180u + kId, unknown_status, 8);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("status unknown for motor 5: 0x2");

    // A register this firmware has no parameter for.
    uint8_t unknown_register[8] = {0x01, 0x51, 0x1A, 0x04, 0x31, 0x32, 0x33, 0x34};
    msg = make_msg(0x180u + kId, unknown_register, 8);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("replied with unknown register 0x1A51");

    // The byte count must match the register's width, and the frame must hold that many bytes.
    uint8_t wrong_size[8] = {0x01, 0x00, 0x1A, 0x04, 0x01, 0x00, 0x00, 0x00};
    msg = make_msg(0x180u + kId, wrong_size, 8);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("reply size mismatch");
    msg = make_msg(0x180u + kId, read32, 6);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("reply size mismatch");
    msg = make_msg(0x180u + kId, read16, 3);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("too short");
    msg = make_msg(0x180u + kId, read16, 1);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("too short");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_CONTROL_MODE) == 1, "bad replies record no value");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_BUS_VOLTAGE) == 48000, "bad replies leave the old value");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_feedback_frame_1) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");

    // Position 13107200, speed 3000 rpm, then torque 100 (13 bits) << 3 | state 0 << 1 | enabled.
    uint8_t running[8] = {0x00, 0x00, 0xC8, 0x00, 0x00, 0x40, 0x21, 0x03};
    CAN_message_t msg = make_msg(0x480u + kId, running, 8);
    TEST_ASSERT(is_tchl_can_message(&msg), "claimed as TCHL");
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_POSITION) == 13107200, "position");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_VELOCITY) == 0x4000, "velocity");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_TORQUE) == 100, "torque");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_STATE) == TCHL_STATE_NORMAL, "state");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_ENABLED) == 1, "enabled");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FEEDBACK1_TS) == 1, "frame stamped once");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_BUS) == kCanBus, "bus recorded");

    // Everything negative, in fault, disabled. Torque -100 is 0x1F9C in 13 bits: 0x1F9C << 3 | 2 << 1 | 0 = 0xFCE4.
    uint8_t faulted[8] = {0x00, 0x00, 0x38, 0xFF, 0x00, 0xC0, 0xE4, 0xFC};
    msg = make_msg(0x480u + kId, faulted, 8);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_POSITION) == -13107200, "negative position");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_VELOCITY) == -0x4000, "negative velocity");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_TORQUE) == -100, "negative torque");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_STATE) == TCHL_STATE_FAULT, "fault state");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_ENABLED) == 0, "disabled");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FEEDBACK1_TS) == 2, "one stamp per frame");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FB_POSITION) == 2, "one position per frame");

    // The ends of the torque range: 3000 << 3 | warning << 1 | enabled = 0x5DC3, and -3000 (0x1448) << 3 = 0xA240.
    uint8_t max_torque[8] = {0, 0, 0, 0, 0, 0, 0xC3, 0x5D};
    msg = make_msg(0x480u + kId, max_torque, 8);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_TORQUE) == 3000, "largest torque");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_STATE) == TCHL_STATE_WARNING, "warning state");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_ENABLED) == 1, "enabled");
    uint8_t min_torque[8] = {0, 0, 0, 0, 0, 0, 0x40, 0xA2};
    msg = make_msg(0x480u + kId, min_torque, 8);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_TORQUE) == -3000, "most negative torque");

    // Frame 1 leaves the other frames' values alone.
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FEEDBACK2_TS) == 0, "frame 2 not stamped");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FEEDBACK3_TS) == 0, "frame 3 not stamped");
    TEST_ASSERT_NO_ERROR_MESSAGES("handle_tchl_can_message");

    // On CAN 2.0 a feedback frame is always 8 bytes.
    msg = make_msg(0x480u + kId, running, 7);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("Invalid TCHL feedback len");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FEEDBACK1_TS) == 4, "a short frame is not recorded");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_feedback_frames_2_and_3) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");

    // Frame 2: position demand, speed demand, torque demand.
    uint8_t demand[8] = {0x00, 0x00, 0x38, 0xFF, 0x00, 0xC0, 0x18, 0xFC};
    CAN_message_t msg = make_msg(0x500u + kId, demand, 8);
    TEST_ASSERT(is_tchl_can_message(&msg), "frame 2 claimed as TCHL");
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_POSITION_DEMAND) == -13107200, "position demand");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_VELOCITY_DEMAND) == -0x4000, "velocity demand");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_TORQUE_DEMAND) == -1000, "torque demand");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FEEDBACK2_TS) == 1, "frame 2 stamped once");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FEEDBACK1_TS) == 0, "frame 1 not stamped");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FEEDBACK3_TS) == 0, "frame 3 not stamped");

    // Frame 3: position deviation -2, status word (enabled, reached, warning, zeroed), fault code Er.E85.
    uint8_t status[8] = {0xFE, 0xFF, 0xFF, 0xFF, 0x47, 0x00, 0x85, 0x0E};
    msg = make_msg(0x580u + kId, status, 8);
    TEST_ASSERT(is_tchl_can_message(&msg), "frame 3 claimed as TCHL");
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_POSITION_DEVIATION) == -2, "position deviation");
    int64_t status_word = latest(kId, TCHL_PARAM_CODE_FB_STATUS_WORD);
    TEST_ASSERT(status_word == 0x47, "status word");
    TEST_ASSERT((status_word & TCHL_STATUS_FLAG_ENABLED) && (status_word & TCHL_STATUS_FLAG_TARGET_REACHED) &&
        (status_word & TCHL_STATUS_FLAG_ZEROED) && !(status_word & TCHL_STATUS_FLAG_PAUSED) &&
        !(status_word & TCHL_STATUS_FLAG_EMERGENCY_STOP), "status flags");
    TEST_ASSERT(((status_word >> 2) & 0x3) == TCHL_STATE_WARNING, "status word state");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_FAULT_CODE) == TCHL_FAULT_CODE_POSITION_DEVIATION_WARNING, "fault");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FEEDBACK3_TS) == 1, "frame 3 stamped once");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FEEDBACK2_TS) == 1, "frame 2 not stamped again");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FAULT_CODE) == 0, "only a fault frame sets FAULT_CODE");
    TEST_ASSERT_NO_ERROR_MESSAGES("handle_tchl_can_message");

    msg = make_msg(0x500u + kId, demand, 6);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("Invalid TCHL feedback len");
    msg = make_msg(0x580u + kId, status, 4);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("Invalid TCHL feedback len");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_fault_frame) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");

    // The fault frame only defines 2 bytes, so accept it with or without padding.
    uint8_t fault[8] = {0x13, 0x00, 0, 0, 0, 0, 0, 0};
    CAN_message_t msg = make_msg(0x80u + kId, fault, 2);
    TEST_ASSERT(is_tchl_can_message(&msg), "claimed as TCHL");
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FAULT_CODE) == TCHL_FAULT_CODE_POSITION_DEVIATION, "2-byte fault frame");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FAULT_CODE_TS) == 1, "fault stamped");
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_BUS) == kCanBus, "bus recorded");

    uint8_t warning[8] = {0x87, 0x0E, 0, 0, 0, 0, 0, 0};
    msg = make_msg(0x80u + kId, warning, 8);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FAULT_CODE) == TCHL_FAULT_CODE_POSITIVE_OVERTRAVEL_WARNING, "8-byte frame");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FAULT_CODE) == 2, "both faults kept");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FB_FAULT_CODE) == 0, "only feedback frame 3 sets FB_FAULT_CODE");
    TEST_ASSERT_NO_ERROR_MESSAGES("handle_tchl_can_message");

    msg = make_msg(0x80u + kId, fault, 1);
    handle_tchl_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("fault frame from motor 5 too short");
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FAULT_CODE) == 2, "a short fault frame is not recorded");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_can_routing) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");

    // An EZMotion motor in another slot. Its SDO replies use 0x580 + id, the same CAN IDs as TCHL feedback frame 3.
    EZMotionMotorInitPayload ezmotion = {0};
    ezmotion.actuator_id = kOtherId;
    ezmotion.max_telemetry_size = UINT16_MAX;
    TEST_ASSERT(!ezmotion_handle_initialize_motor(kMsgId, &ezmotion), "ezmotion init");
    TEST_ASSERT_NO_ERROR_MESSAGES("ezmotion_handle_initialize_motor");

    // Through the router, 0x580 + the TCHL id is a TCHL feedback frame 3...
    uint8_t status[8] = {0xFE, 0xFF, 0xFF, 0xFF, 0x01, 0x00, 0x00, 0x00};
    CAN_message_t msg = make_msg(0x580u + kId, status, 8);
    handle_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_FB_POSITION_DEVIATION) == -2, "feedback frame 3 routed to TCHL");
    TEST_ASSERT_NO_ERROR_MESSAGES("handle_can_message");

    // ...and 0x580 + the EZMotion id is still an SDO reply: a 16-bit read of the status word (0x6041).
    uint8_t sdo[8] = {0x4B, 0x41, 0x60, 0x00, 0x37, 0x12, 0x00, 0x00};
    msg = make_msg(0x580u + kOtherId, sdo, 8);
    TEST_ASSERT(!is_tchl_can_message(&msg), "an EZMotion slot's frames are not claimed");
    handle_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kOtherId, EZ_MOTION_PARAM_CODE_STATUS_WORD) == 0x1237, "SDO reply routed to EZMotion");
    TEST_ASSERT_NO_ERROR_MESSAGES("handle_can_message");

    // Every frame type a motor sends is claimed for a TCHL slot, through the router too.
    uint8_t read[8] = {0x01, 0x00, 0x1A, 0x02, 0x02, 0x00, 0, 0};
    msg = make_msg(0x180u + kId, read, 8);
    handle_can_message(kCanBus, &msg);
    TEST_ASSERT(latest(kId, TCHL_PARAM_CODE_CONTROL_MODE) == TCHL_CONTROL_MODE_VELOCITY, "read reply routed");
    uint8_t zeros[8] = {0};
    msg = make_msg(0x480u + kId, zeros, 8);
    handle_can_message(kCanBus, &msg);
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FEEDBACK1_TS) == 1, "feedback frame 1 routed");
    msg = make_msg(0x500u + kId, zeros, 8);
    handle_can_message(kCanBus, &msg);
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FEEDBACK2_TS) == 1, "feedback frame 2 routed");
    msg = make_msg(0x80u + kId, zeros, 8);
    handle_can_message(kCanBus, &msg);
    TEST_ASSERT(num_values(kId, TCHL_PARAM_CODE_FAULT_CODE) == 1, "fault frame routed");
    TEST_ASSERT_NO_ERROR_MESSAGES("handle_can_message");

    // Frames the host sends, and other CAN IDs that happen to end in the motor's id, are not the motor's frames.
    static const uint32_t not_from_motor[] = {0x10u, 0x100u, 0x200u, 0x280u, 0x300u, 0x380u, 0x400u, 0x600u, 0x700u};
    for (size_t i = 0; i < sizeof(not_from_motor) / sizeof(not_from_motor[0]); i++) {
        msg = make_msg(not_from_motor[i] + kId, zeros, 8);
        TEST_ASSERT(!is_tchl_can_message(&msg), "CAN id 0x%X claimed", msg.id);
    }
    msg = make_msg(kId, zeros, 8);
    TEST_ASSERT(!is_tchl_can_message(&msg), "the bare motor id is not a TCHL frame");

    // Motor id 0 does not exist, and an id without a TCHL motor is not claimed.
    msg = make_msg(0x580u, zeros, 8);
    TEST_ASSERT(!is_tchl_can_message(&msg), "motor id 0 claimed");
    msg = make_msg(0x480u + 0x7Fu, zeros, 8);
    TEST_ASSERT(!is_tchl_can_message(&msg), "uninitialized id claimed");

    // An extended frame with the same id belongs to another protocol.
    msg = make_msg(0x480u + kId, zeros, 8);
    msg.flags.extended = true;
    TEST_ASSERT(!is_tchl_can_message(&msg), "extended frame claimed");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_free_clears_slot) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kId), "init");

    uint8_t zeros[8] = {0};
    CAN_message_t msg = make_msg(0x480u + kId, zeros, 8);
    TEST_ASSERT(is_tchl_can_message(&msg), "claimed while initialized");

    free_actuator(kId);
    TEST_ASSERT(!is_tchl_slot(kId), "slot cleared by free_actuator");
    TEST_ASSERT(!is_tchl_can_message(&msg), "freed slot no longer claims frames");

    TEST_ASSERT_STACKED(init_motor(kId), "init again");
    reset_actuators();
    TEST_ASSERT(!is_tchl_can_message(&msg), "reset_actuators clears the slot too");

    // Re-initializing the slot as another motor type hands its frames back to that type.
    TEST_ASSERT_STACKED(init_motor(kId), "init a third time");
    EZMotionMotorInitPayload ezmotion = {0};
    ezmotion.actuator_id = kId;
    ezmotion.allow_reinit = true;
    ezmotion.max_telemetry_size = UINT16_MAX;
    TEST_ASSERT(!ezmotion_handle_initialize_motor(kMsgId, &ezmotion), "ezmotion re-init");
    TEST_ASSERT_NO_ERROR_MESSAGES("ezmotion_handle_initialize_motor");
    TEST_ASSERT(!is_tchl_slot(kId), "slot cleared by re-init as another type");
    msg = make_msg(0x580u + kId, zeros, 8);
    TEST_ASSERT(!is_tchl_can_message(&msg), "re-initialized slot no longer claims frames");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_tchl_param_layout) {
    // A reader of a feedback frame trusts that the frame's values reach the host before its FEEDBACKn_TS. Telemetry
    // is sent in pcode order, so every feedback value must have a lower pcode than its timestamp.
    // Everything else is stamped by insert_telemetry_value(..., true), which writes the timestamp at pcode + 1.
    uint8_t num_registers = 0;
    for (uint8_t i = 0; i < NUM_TCHLParamCode; i++) {
        TCHLParam param = tchl_all_params[i];
        TEST_ASSERT(param.pcode == i, "param %u is not at its own pcode", i);
        if (param.is_timestamp_param) {
            TEST_ASSERT(param.dtype == DATA_TYPE_F64 && param.address == 0, "timestamp %u", i);
            continue;
        }
        bool is_feedback = param.timestamp_pcode == TCHL_PARAM_CODE_FEEDBACK1_TS ||
            param.timestamp_pcode == TCHL_PARAM_CODE_FEEDBACK2_TS || param.timestamp_pcode == TCHL_PARAM_CODE_FEEDBACK3_TS;
        if (is_feedback) {
            TEST_ASSERT(i < param.timestamp_pcode, "feedback pcode %u is after its timestamp", i);
            TEST_ASSERT(param.address == 0, "feedback pcode %u has a register address", i);
        } else {
            TEST_ASSERT(param.timestamp_pcode == (uint8_t)(i + 1u), "timestamp for %u is not the next slot", i);
        }

        if (param.address == 0) continue;
        num_registers++;

        // A register is read and written with its own width, which the motor only accepts as 2 or 4 bytes, and a
        // reply is matched to its parameter by address.
        TEST_ASSERT(dtype_size(param.dtype) == 2 || dtype_size(param.dtype) == 4, "register %u width", i);
        TEST_ASSERT(tchl_address_to_pcode(param.address) == i, "register %u address does not map back to it", i);
        TEST_ASSERT(param.readable, "register %u is not readable", i);
        TEST_ASSERT(param.min_value <= param.max_value, "register %u write range", i);
    }
    TEST_ASSERT(num_registers == 23, "%u registers", num_registers);
    TEST_ASSERT(tchl_address_to_pcode(0) == NUM_TCHLParamCode, "address 0 maps to a pcode");
    TEST_ASSERT(tchl_address_to_pcode(0x1A51) == NUM_TCHLParamCode, "unknown address maps to a pcode");
    return TEST_SUCCESS;
}

RUN_TESTS();
