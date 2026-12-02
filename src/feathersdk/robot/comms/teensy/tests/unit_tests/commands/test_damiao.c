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
#include "../../../src/commands/damiao.h"
#include <linux/can.h>

extern uint8_t num_can_lines;
extern uint8_t _testing_can_buf[MAX_NUM_CAN_LINES][sizeof(struct can_frame)];
extern bool _testing_can_buf_used;
extern float can_last_loads[];
extern uint64_t can_last_times_ns[];

static const uint32_t kMsgId = 1u;
static const uint8_t kOldId = 0x0A;
static const uint8_t kNewId = 0x0C;
static const uint8_t kCanBus = 0u;

static void can_setup(void) {
    num_can_lines = 3;
    _testing_can_buf_used = true;
    memset(can_last_loads, 0, sizeof(float) * MAX_NUM_CAN_LINES);
    memset(can_last_times_ns, 0, sizeof(uint64_t) * MAX_NUM_CAN_LINES);
    set_comms_config(&(CommsConfig)DEFAULT_COMMS_CONFIG);
    memset(_testing_can_buf, 0, sizeof(_testing_can_buf));
}

static test_result_t init_motor(uint8_t act_id) {
    DamiaoMotorInitPayload payload = {0};
    payload.actuator_id = act_id;
    payload.allow_reinit = true;
    payload.max_telemetry_size = UINT16_MAX;
    for (uint8_t i = 0; i < NUM_DamiaoParamCode; i++) payload.telem_inds[i] = (uint16_t)(100u + i);
    TEST_ASSERT(!damiao_handle_initialize_motor(kMsgId, &payload), "init returns false for the default success");
    return TEST_SUCCESS;
}

static test_result_t assert_frame(uint32_t can_id, const uint8_t* expect) {
    struct can_frame got = {0};
    memcpy(&got, _testing_can_buf[kCanBus], sizeof(got));
    TEST_ASSERT(got.can_id == can_id, "can id 0x%X, expected 0x%X", got.can_id, can_id);
    TEST_ASSERT(got.can_dlc == 8, "dlc %u", got.can_dlc);
    TEST_ASSERT(memcmp(got.data, expect, 8) == 0, "payload mismatch");
    return TEST_SUCCESS;
}

static uint32_t num_values(uint8_t act_id, uint16_t pcode) {
    ActuatorParamTelemetry* telem = get_actuator_param_telemetry(act_id, pcode, ERROR_SCOPE_LOCAL);
    if (telem == NULL) return 0;
    return ((uint32_t)telem->end_ind + telem->max_size - telem->start_ind) % telem->max_size;
}

static uint32_t latest_u32(uint8_t act_id, uint16_t pcode) {
    ActuatorParamTelemetry* telem = get_actuator_param_telemetry(act_id, pcode, ERROR_SCOPE_LOCAL);
    uint32_t value = 0;
    if (telem != NULL) {
        uint16_t last = (uint16_t)((telem->end_ind + telem->max_size - 1u) % telem->max_size);
        memcpy(&value, (uint8_t*)telem->values + (size_t)last * dtype_size(telem->dtype), sizeof(value));
    }
    return value;
}

static CAN_message_t make_msg(uint32_t id, const uint8_t* data) {
    CAN_message_t msg = {0};
    msg.id = id;
    msg.len = 8;
    memcpy(msg.buf, data, 8);
    return msg;
}


DECLARE_TEST(test_damiao_write_param) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kOldId), "init");

    DamiaoWriteParamPayload write = {
        .actuator_id = kOldId, .can_bus = kCanBus, .pcode = DAMIAO_PARAM_CODE_PMAX, .value = 1u,
    };
    TEST_ASSERT(!damiao_handle_write_param(kMsgId, &write), "read-only register");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("not a writable register");

    write.pcode = DAMIAO_PARAM_CODE_ESC_ID_TS;
    TEST_ASSERT(!damiao_handle_write_param(kMsgId, &write), "timestamp pcode");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("not a writable register");

    write.pcode = NUM_DamiaoParamCode;
    TEST_ASSERT(!damiao_handle_write_param(kMsgId, &write), "pcode past the end");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("Invalid Damiao parameter code");

    write.pcode = DAMIAO_PARAM_CODE_MASTER_ID;
    write.value = 0x1Cu;
    memset(_testing_can_buf, 0, sizeof(_testing_can_buf));
    TEST_ASSERT(!damiao_handle_write_param(kMsgId, &write), "write ok");
    uint8_t master[8] = {kOldId, 0, 0x55, 7, 0x1C, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(DAMIAO_REGISTER_CAN_ID, master), "MASTER_ID write frame");

    write.pcode = DAMIAO_PARAM_CODE_ESC_ID;
    write.value = kNewId;
    memset(_testing_can_buf, 0, sizeof(_testing_can_buf));
    TEST_ASSERT(!damiao_handle_write_param(kMsgId, &write), "write ok");
    uint8_t esc[8] = {kOldId, 0, 0x55, 8, kNewId, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(DAMIAO_REGISTER_CAN_ID, esc), "ESC_ID write frame");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_damiao_save_params) {
    reset_actuators();
    can_setup();
    DamiaoCommandPayload save = {.actuator_id = kOldId, .can_bus = kCanBus};
    TEST_ASSERT(!damiao_handle_save_params(kMsgId, &save), "uninitialized");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("not initialized");

    TEST_ASSERT_STACKED(init_motor(kOldId), "init");
    memset(_testing_can_buf, 0, sizeof(_testing_can_buf));
    TEST_ASSERT(!damiao_handle_save_params(kMsgId, &save), "save ok");
    uint8_t frame[8] = {kOldId, 0, 0xAA, 0x01, 0, 0, 0, 0};
    TEST_ASSERT_STACKED(assert_frame(DAMIAO_REGISTER_CAN_ID, frame), "save frame");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_damiao_register_reply_routed_by_payload) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kOldId), "init old");
    TEST_ASSERT_STACKED(init_motor(kNewId), "init new");

    // Mid id change: the old motor already replies on the new reply id, but names itself in the payload.
    uint8_t ack[8] = {kOldId, 0, 0x55, 7, kNewId + DAMIAO_MASTER_ID_OFFSET, 0, 0, 0};
    CAN_message_t msg = make_msg((uint32_t)(kNewId + DAMIAO_MASTER_ID_OFFSET), ack);
    TEST_ASSERT(is_damiao_can_message(&msg), "claimed as Damiao");
    handle_damiao_can_message(kCanBus, &msg);

    TEST_ASSERT(num_values(kOldId, DAMIAO_PARAM_CODE_MASTER_ID) == 1, "write ack recorded on the old motor");
    TEST_ASSERT(latest_u32(kOldId, DAMIAO_PARAM_CODE_MASTER_ID) == (uint32_t)(kNewId + DAMIAO_MASTER_ID_OFFSET),
        "echoed value recorded");
    TEST_ASSERT(num_values(kNewId, DAMIAO_PARAM_CODE_MASTER_ID) == 0, "nothing recorded on the new motor");
    TEST_ASSERT(num_values(kNewId, DAMIAO_PARAM_CODE_FB_STATUS) == 0, "not misread as the new motor's feedback");

    // A read reply from the new id lands on the new motor.
    uint8_t read[8] = {kNewId, 0, 0x33, 8, kNewId, 0, 0, 0};
    msg = make_msg((uint32_t)(kNewId + DAMIAO_MASTER_ID_OFFSET), read);
    handle_damiao_can_message(kCanBus, &msg);
    TEST_ASSERT(latest_u32(kNewId, DAMIAO_PARAM_CODE_ESC_ID) == kNewId, "read reply recorded on the new motor");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_damiao_feedback_shares_timestamp) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kOldId), "init");

    // Status 1 (enabled), motor id nibble, then position/velocity/torque and two temperatures.
    uint8_t frame[8] = {(uint8_t)(0x10 | (kOldId & 0x0F)), 0x80, 0x00, 0x80, 0x08, 0x00, 30, 28};
    CAN_message_t msg = make_msg((uint32_t)(kOldId + DAMIAO_MASTER_ID_OFFSET), frame);

    // Scaling unknown: status and temperatures are recorded, position/velocity/torque are not.
    handle_damiao_can_message(kCanBus, &msg);
    TEST_ASSERT(num_values(kOldId, DAMIAO_PARAM_CODE_FB_STATUS) == 1, "status recorded");
    TEST_ASSERT(num_values(kOldId, DAMIAO_PARAM_CODE_FB_POSITION) == 0, "position waits for scaling");
    TEST_ASSERT(num_values(kOldId, DAMIAO_PARAM_CODE_FEEDBACK_TS) == 1, "frame stamped once");

    DamiaoMotorConfig* motor = (DamiaoMotorConfig*)get_actuator_config(kOldId, ERROR_SCOPE_LOCAL);
    TEST_ASSERT(motor != NULL, "config");
    motor->pmax = 12.5f;
    motor->vmax = 30.0f;
    motor->tmax = 10.0f;
    handle_damiao_can_message(kCanBus, &msg);
    TEST_ASSERT(num_values(kOldId, DAMIAO_PARAM_CODE_FB_POSITION) == 1, "position recorded");
    TEST_ASSERT(num_values(kOldId, DAMIAO_PARAM_CODE_FB_TORQUE) == 1, "torque recorded");
    TEST_ASSERT(num_values(kOldId, DAMIAO_PARAM_CODE_FEEDBACK_TS) == 2, "one stamp per frame");

    reset_actuators();
    return TEST_SUCCESS;
}

DECLARE_TEST(test_damiao_param_layout) {
    // read_feedback() trusts that a frame's values reach the host before its FEEDBACK_TS. Telemetry is sent in pcode
    // order, so every feedback value must have a lower pcode than FEEDBACK_TS.
    // Registers are stamped by insert_telemetry_value(..., true), which writes the timestamp at pcode + 1.
    for (uint8_t i = 0; i < NUM_DamiaoParamCode; i++) {
        DamiaoParam param = damiao_all_params[i];
        if (param.is_timestamp_param) continue;
        if (param.timestamp_pcode == DAMIAO_PARAM_CODE_FEEDBACK_TS) {
            TEST_ASSERT(i < DAMIAO_PARAM_CODE_FEEDBACK_TS, "feedback pcode %u is after FEEDBACK_TS", i);
        } else {
            TEST_ASSERT(param.timestamp_pcode == (uint8_t)(i + 1u), "timestamp for %u is not the next slot", i);
        }
    }
    return TEST_SUCCESS;
}

DECLARE_TEST(test_damiao_free_clears_slot) {
    reset_actuators();
    can_setup();
    TEST_ASSERT_STACKED(init_motor(kOldId), "init");

    uint8_t read[8] = {kOldId, 0, 0x33, 8, kOldId, 0, 0, 0};
    CAN_message_t msg = make_msg((uint32_t)(kOldId + DAMIAO_MASTER_ID_OFFSET), read);
    TEST_ASSERT(is_damiao_can_message(&msg), "claimed while initialized");

    free_actuator(kOldId);
    TEST_ASSERT(!is_damiao_slot(kOldId), "slot cleared by free_actuator");
    TEST_ASSERT(!is_damiao_can_message(&msg), "freed slot no longer claims frames");

    TEST_ASSERT_STACKED(init_motor(kOldId), "init again");
    reset_actuators();
    TEST_ASSERT(!is_damiao_can_message(&msg), "reset_actuators clears the slot too");
    return TEST_SUCCESS;
}

RUN_TESTS();
