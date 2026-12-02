#include "../../../src/logging.c"
#include "../../../src/system.c"
#include "../../../src/comms/comms.c"
#include "../../../src/comms/can.c"
#include "../../../src/comms/ethernet.c"
#include "../../../src/actuator.c"
#include "../../../src/commands/soc.c"
#include "../../../src/commands/ezmotion.c"
#include "../../../src/commands/robstride.c"
#include "../../../src/commands/realhand.c"
#include "../../../src/commands/damiao.c"
#include "../../../src/commands/tchl.c"
#include "../../../src/commands/all_commands.c"
#include "../../../src/ota_flash/FlashTxx.c"
#include "../../../src/ota_flash/FXUtil.c"
#include "../../framework.h"
#include "../../../src/commands/soc.h"
#include <linux/can.h>

extern uint8_t num_can_lines;
extern uint8_t _testing_can_buf[MAX_NUM_CAN_LINES][sizeof(struct can_frame)];
extern bool _testing_can_buf_used;
extern float can_last_loads[];
extern uint64_t can_last_times_ns[];
extern uint8_t soc_actuator_id;
extern bool soc_initialized;

static const uint32_t kMsgId = 1u;
static const uint8_t kActId = 0x7Du;
static const uint8_t kCanBus = 0u;

static void reset_can_throttle(void) {
    memset(can_last_loads, 0, sizeof(float) * MAX_NUM_CAN_LINES);
    memset(can_last_times_ns, 0, sizeof(uint64_t) * MAX_NUM_CAN_LINES);
}

static CAN_message_t make_msg(uint32_t id, uint8_t len, const uint8_t* data) {
    CAN_message_t msg = {0};
    msg.id = id;
    msg.len = len;
    if (data != NULL && len > 0) memcpy(msg.buf, data, MIN(len, 8));
    return msg;
}

static void clear_testing_can_bufs(void) {
    memset(_testing_can_buf, 0xA5, sizeof(_testing_can_buf));
}

static void can_test_setup(void) {
    num_can_lines = 3;
    _testing_can_buf_used = true;
    reset_can_throttle();
    set_comms_config(&(CommsConfig)DEFAULT_COMMS_CONFIG);
    clear_testing_can_bufs();
    soc_initialized = false;
}

static test_result_t init_soc(void) {
    SOCInitPayload payload = {0};
    payload.actuator_id = kActId;
    payload.allow_reinit = true;
    for (uint8_t i = 0; i < NUM_SOCParamCode; i++) payload.telem_inds[i] = i;
    TEST_ASSERT(!soc_handle_initialize_soc(kMsgId, &payload), "init");
    TEST_ASSERT(soc_initialized && soc_actuator_id == kActId, "soc id recorded");
    return TEST_SUCCESS;
}

static test_result_t assert_bridge_frame(uint8_t dlc, const uint8_t* expect) {
    struct can_frame got = {0};
    memcpy(&got, _testing_can_buf[kCanBus], sizeof(got));
    TEST_ASSERT(got.can_id == SOCBRIDGE_CAN_ID, "can_id got 0x%X", got.can_id);
    TEST_ASSERT(got.can_dlc == dlc, "dlc got %u", got.can_dlc);
    TEST_ASSERT(memcmp(got.data, expect, dlc) == 0, "bridge payload mismatch");
    return TEST_SUCCESS;
}

DECLARE_TEST(test_soc_handle_read_param) {
    reset_actuators();
    can_test_setup();
    TEST_ASSERT_STACKED(init_soc(), "init");

    SOCReadParamPayload bad = {.bus = kCanBus, .node_id = 1, .pcode = NUM_SOCParamCode};
    TEST_ASSERT(!soc_handle_read_param(kMsgId, &bad), "bad pcode");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("Unknown SOC pcode");

    bad.pcode = SOC_PARAM_CODE_INA_CONFIG_TS;
    TEST_ASSERT(!soc_handle_read_param(kMsgId, &bad), "timestamp not readable");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("not readable");

    SOCReadParamPayload ok = {.bus = kCanBus, .node_id = 1, .pcode = SOC_PARAM_CODE_INA_VBUS};
    clear_testing_can_bufs();
    TEST_ASSERT(!soc_handle_read_param(kMsgId, &ok), "read vbus");
    uint8_t expect[4] = {SOC_BRIDGE_CMD_READ_REGISTER, SOC_BRIDGE_STATUS_CMD_SENT, INA_I2C_ADDR, 0x05};
    TEST_ASSERT_STACKED(assert_bridge_frame(4, expect), "vbus read frame");

    reset_actuators();
    _testing_can_buf_used = false;
    return TEST_SUCCESS;
}

DECLARE_TEST(test_soc_handle_write_param) {
    reset_actuators();
    can_test_setup();
    TEST_ASSERT_STACKED(init_soc(), "init");

    SOCWriteParamPayload ro = {.bus = kCanBus, .pcode = SOC_PARAM_CODE_INA_VBUS, .value = 1};
    TEST_ASSERT(!soc_handle_write_param(kMsgId, &ro), "vbus not writable");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("not writable");

    SOCWriteParamPayload ina = {.bus = kCanBus, .pcode = SOC_PARAM_CODE_INA_SHUNT_CAL, .value = 0x052D};
    clear_testing_can_bufs();
    TEST_ASSERT(!soc_handle_write_param(kMsgId, &ina), "write shunt cal");
    uint8_t ina_expect[6] = {
        SOC_BRIDGE_CMD_WRITE_REGISTER, SOC_BRIDGE_STATUS_CMD_SENT, INA_I2C_ADDR, 0x02, 0x05, 0x2D
    };
    TEST_ASSERT_STACKED(assert_bridge_frame(6, ina_expect), "ina big-endian write");

    SOCWriteParamPayload bq = {.bus = kCanBus, .pcode = SOC_PARAM_CODE_BQ_CONTROL, .value = 0x0001};
    clear_testing_can_bufs();
    TEST_ASSERT(!soc_handle_write_param(kMsgId, &bq), "write bq control");
    uint8_t bq_expect[6] = {
        SOC_BRIDGE_CMD_WRITE_REGISTER, SOC_BRIDGE_STATUS_CMD_SENT, BQ_I2C_ADDR, 0x00, 0x01, 0x00
    };
    TEST_ASSERT_STACKED(assert_bridge_frame(6, bq_expect), "bq little-endian write");

    reset_actuators();
    _testing_can_buf_used = false;
    return TEST_SUCCESS;
}

DECLARE_TEST(test_handle_soc_can_message) {
    reset_actuators();
    can_test_setup();

    uint8_t vbus_ok[8] = {SOC_BRIDGE_CMD_READ_REGISTER, SOC_BRIDGE_STATUS_OK, INA_I2C_ADDR, 0x05, 0x12, 0x34, 0, 0};
    CAN_message_t msg = make_msg(SOCBRIDGE_CAN_ID, 8, vbus_ok);
    handle_soc_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("no initialized SOC");
    clear_global_error_msg();

    TEST_ASSERT_STACKED(init_soc(), "init");

    uint8_t loopback[4] = {SOC_BRIDGE_CMD_READ_REGISTER, SOC_BRIDGE_STATUS_CMD_SENT, INA_I2C_ADDR, 0x05};
    msg = make_msg(SOCBRIDGE_CAN_ID, 4, loopback);
    handle_soc_can_message(kCanBus, &msg);
    TEST_ASSERT(get_global_error_msg() == NULL, "loopback ignored");

    uint8_t bad_op[8] = {0x40, SOC_BRIDGE_STATUS_BAD_OPERATION, 0, 0, 0, 0, 0, 0};
    msg = make_msg(SOCBRIDGE_CAN_ID, 8, bad_op);
    handle_soc_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("error status");
    clear_global_error_msg();

    uint8_t unknown[8] = {SOC_BRIDGE_CMD_READ_REGISTER, SOC_BRIDGE_STATUS_OK, 0x11, 0x22, 0, 0, 0, 0};
    msg = make_msg(SOCBRIDGE_CAN_ID, 8, unknown);
    handle_soc_can_message(kCanBus, &msg);
    TEST_ASSERT_GLOBAL_ERROR_MESSAGE("unknown register");
    clear_global_error_msg();

    msg = make_msg(SOCBRIDGE_CAN_ID, 8, vbus_ok);
    handle_can_message(kCanBus, &msg);
    TEST_ASSERT(get_global_error_msg() == NULL, "dispatched read ok");
    ActuatorParamTelemetry* telem = get_actuator_param_telemetry(kActId, SOC_PARAM_CODE_INA_VBUS, ERROR_SCOPE_LOCAL);
    ActuatorParamTelemetry* ts = get_actuator_param_telemetry(kActId, SOC_PARAM_CODE_INA_VBUS_TS, ERROR_SCOPE_LOCAL);
    uint16_t vbus = 0x1234;
    TEST_ASSERT(telem->end_ind == 1 && ts->end_ind == 1, "vbus + timestamp");
    TEST_ASSERT(memcmp(telem->values, &vbus, sizeof(vbus)) == 0, "ina big-endian value");

    uint8_t soc_ok[8] = {SOC_BRIDGE_CMD_READ_REGISTER, SOC_BRIDGE_STATUS_OK, BQ_I2C_ADDR, 0x02, 0x2A, 0xAB, 0, 0};
    msg = make_msg(SOCBRIDGE_CAN_ID, 8, soc_ok);
    handle_soc_can_message(kCanBus, &msg);
    telem = get_actuator_param_telemetry(kActId, SOC_PARAM_CODE_BQ_STATE_OF_CHARGE, ERROR_SCOPE_LOCAL);
    uint16_t soc = 0x2A;
    TEST_ASSERT(memcmp(telem->values, &soc, sizeof(soc)) == 0, "bq soc low byte");

    // Capacity registers are 10 mAh units, stored as U32 mAh. 0x1A2B * 10 = 66990 overflows U16.
    uint8_t remcap_ok[8] = {SOC_BRIDGE_CMD_READ_REGISTER, SOC_BRIDGE_STATUS_OK, BQ_I2C_ADDR, 0x04, 0x2B, 0x1A, 0, 0};
    msg = make_msg(SOCBRIDGE_CAN_ID, 8, remcap_ok);
    handle_soc_can_message(kCanBus, &msg);
    TEST_ASSERT(get_global_error_msg() == NULL, "remaining capacity ok");
    telem = get_actuator_param_telemetry(kActId, SOC_PARAM_CODE_BQ_REMAINING_CAPACITY, ERROR_SCOPE_LOCAL);
    uint32_t remcap = 0x1A2Bu * 10u;
    TEST_ASSERT(telem->end_ind == 1, "remaining capacity inserted");
    TEST_ASSERT(memcmp(telem->values, &remcap, sizeof(remcap)) == 0, "remaining capacity in mAh");

    uint8_t fullcap_ok[8] = {SOC_BRIDGE_CMD_READ_REGISTER, SOC_BRIDGE_STATUS_OK, BQ_I2C_ADDR, 0x06, 0xFF, 0xFF, 0, 0};
    msg = make_msg(SOCBRIDGE_CAN_ID, 8, fullcap_ok);
    handle_soc_can_message(kCanBus, &msg);
    TEST_ASSERT(get_global_error_msg() == NULL, "full charge capacity ok");
    telem = get_actuator_param_telemetry(kActId, SOC_PARAM_CODE_BQ_FULL_CHARGE_CAPACITY, ERROR_SCOPE_LOCAL);
    uint32_t fullcap = 0xFFFFu * 10u;
    TEST_ASSERT(memcmp(telem->values, &fullcap, sizeof(fullcap)) == 0, "full charge capacity in mAh");

    // Current registers are signed 10 mA units, stored as I32 mA. 0xFFCE = -50 -> -500 mA (discharging).
    uint8_t current_ok[8] = {SOC_BRIDGE_CMD_READ_REGISTER, SOC_BRIDGE_STATUS_OK, BQ_I2C_ADDR, 0x10, 0xCE, 0xFF, 0, 0};
    msg = make_msg(SOCBRIDGE_CAN_ID, 8, current_ok);
    handle_soc_can_message(kCanBus, &msg);
    TEST_ASSERT(get_global_error_msg() == NULL, "current ok");
    telem = get_actuator_param_telemetry(kActId, SOC_PARAM_CODE_BQ_CURRENT, ERROR_SCOPE_LOCAL);
    int32_t current = -500;
    TEST_ASSERT(telem->end_ind == 1, "current inserted");
    TEST_ASSERT(memcmp(telem->values, &current, sizeof(current)) == 0, "negative current in mA");

    // 0x7FFF = 32767 -> 327670 mA, which overflows I16 after scaling.
    uint8_t avgcur_ok[8] = {SOC_BRIDGE_CMD_READ_REGISTER, SOC_BRIDGE_STATUS_OK, BQ_I2C_ADDR, 0x0A, 0xFF, 0x7F, 0, 0};
    msg = make_msg(SOCBRIDGE_CAN_ID, 8, avgcur_ok);
    handle_soc_can_message(kCanBus, &msg);
    TEST_ASSERT(get_global_error_msg() == NULL, "average current ok");
    telem = get_actuator_param_telemetry(kActId, SOC_PARAM_CODE_BQ_AVERAGE_CURRENT, ERROR_SCOPE_LOCAL);
    int32_t avgcur = 327670;
    TEST_ASSERT(memcmp(telem->values, &avgcur, sizeof(avgcur)) == 0, "positive average current in mA");

    uint8_t write_ack[8] = {
        SOC_BRIDGE_CMD_WRITE_REGISTER, SOC_BRIDGE_STATUS_OK, INA_I2C_ADDR, 0x02, 0x05, 0x2D, 0, 0
    };
    msg = make_msg(SOCBRIDGE_CAN_ID, 8, write_ack);
    handle_soc_can_message(kCanBus, &msg);
    telem = get_actuator_param_telemetry(kActId, SOC_PARAM_CODE_INA_SHUNT_CAL, ERROR_SCOPE_LOCAL);
    TEST_ASSERT(telem->end_ind == 0, "write ack does not insert");
    TEST_ASSERT(get_global_error_msg() == NULL, "write ack ok");

    reset_actuators();
    _testing_can_buf_used = false;
    return TEST_SUCCESS;
}

static void reset_boot_script(void) {
    memset(soc_boot_test_rx, 0, sizeof(soc_boot_test_rx));
    soc_boot_test_rx_count = 0;
    soc_boot_test_rx_pos = 0;
    soc_boot_test_tx_count = 0;
    eth_write_buf_start = eth_write_buf_end = 0;
    clear_local_error_msg();
    clear_testing_can_bufs();
}

static void queue_boot_rx(const uint8_t* data, uint8_t len) {
    soc_boot_test_rx[soc_boot_test_rx_count++] = make_msg(SOCBOOT_CAN_ID, len, data);
}

static void queue_ack(uint8_t opcode, uint32_t tag) {
    uint8_t frame[8] = {
        SOC_BOOT_OPCODE_RespAck, SOC_BOOT_STATUS_Ok, opcode,
        (uint8_t)(tag & 0xFFu), (uint8_t)((tag >> 8) & 0xFFu), (uint8_t)((tag >> 16) & 0xFFu), 0, 0
    };
    queue_boot_rx(frame, 8);
}

DECLARE_TEST(test_soc_boot_flash_commands) {
    can_test_setup();
    TEST_ASSERT(sizeof(SOCFlashDataPayload) == 204, "flash data payload is 204 bytes");
    TEST_ASSERT(sizeof(SOCFlashInfoPayload) == 16, "flash info payload is 16 bytes");

    reset_boot_script();
    SOCGetBootStatePayload missing = {.bus = kCanBus};
    TEST_ASSERT(!soc_handle_get_boot_state(kMsgId, &missing), "no reply");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("did not reply");

    reset_boot_script();
    uint8_t state_frame[8] = {SOC_BOOT_OPCODE_RespBootState, SOC_BOOT_STATUS_Ok, SOC_BOOT_STATE_AwaitFlash, 0, 0, 0, 0, 0};
    queue_boot_rx(state_frame, 8);
    TEST_ASSERT(soc_handle_get_boot_state(kMsgId, &missing), "boot state");
    TEST_ASSERT(get_local_error_msg() == NULL, "boot state ok");
    ClientCommandHeader header = {0};
    memcpy(&header, eth_write_buf, sizeof(header));
    SOCBootStateResponse response = {0};
    memcpy(&response, eth_write_buf + sizeof(header), sizeof(response));
    TEST_ASSERT(header.msg_id == kMsgId && header.opcode == TEENSY_COMMAND_OPCODE_RESP_SUCCESS, "state response header");
    TEST_ASSERT(response.boot_state == SOC_BOOT_STATE_AwaitFlash, "await state");

    reset_boot_script();
    uint8_t echo[8] = {SOC_BOOT_OPCODE_RebootInto, SOC_BOOT_STATUS_CmdSent, 0, 0, 0, 0, 0, 0};
    queue_boot_rx(echo, 8);
    queue_ack(SOC_BOOT_OPCODE_RebootInto, 0);
    SOCRebootIntoPayload reboot = {.bus = kCanBus, .boot_state = SOC_BOOT_STATE_AwaitFlash};
    TEST_ASSERT(!soc_handle_reboot_into(kMsgId, &reboot), "reboot ignores its own echo");
    TEST_ASSERT(get_local_error_msg() == NULL, "reboot ok");
    TEST_ASSERT(soc_boot_test_tx_count == 1, "one reboot frame");

    reset_boot_script();
    SOCFlashInfoPayload bad_slot = {.bus = kCanBus, .boot_state = SOC_BOOT_STATE_AwaitFlash, .image_size = 1000, .image_crc = 1};
    TEST_ASSERT(!soc_handle_flash_info(kMsgId, &bad_slot), "reject await as a slot");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("not Active");
    TEST_ASSERT(soc_boot_test_tx_count == 0, "bad slot sends nothing");

    reset_boot_script();
    queue_ack(SOC_BOOT_OPCODE_FlashInfo, 0);
    queue_ack(SOC_BOOT_OPCODE_FlashInfo, 1);
    SOCFlashInfoPayload info = {.bus = kCanBus, .boot_state = SOC_BOOT_STATE_BootActive, .image_size = 1000, .image_crc = 0x11223344u};
    TEST_ASSERT(!soc_handle_flash_info(kMsgId, &info), "flash info");
    TEST_ASSERT(get_local_error_msg() == NULL, "flash info ok");
    TEST_ASSERT(soc_boot_test_tx_count == 2, "size frame then crc frame");
    struct can_frame crc_frame = {0};
    memcpy(&crc_frame, _testing_can_buf[kCanBus], sizeof(crc_frame));
    uint8_t crc_expect[8] = {SOC_BOOT_OPCODE_FlashInfo, SOC_BOOT_STATUS_CmdSent, 1, 0x44, 0x33, 0x22, 0x11, 0};
    TEST_ASSERT(crc_frame.can_id == SOCBOOT_CAN_ID && crc_frame.can_dlc == 8, "crc frame header");
    TEST_ASSERT(memcmp(crc_frame.data, crc_expect, 8) == 0, "crc frame bytes");

    reset_boot_script();
    SOCFlashDataPayload empty = {.bus = kCanBus, .offset = 0, .length = 0};
    TEST_ASSERT(!soc_handle_flash_data(kMsgId, &empty), "empty chunk");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("chunk length");
    TEST_ASSERT(soc_boot_test_tx_count == 0, "empty chunk sends nothing");

    reset_boot_script();
    queue_ack(SOC_BOOT_OPCODE_FlashData, 254);
    queue_ack(SOC_BOOT_OPCODE_FlashData, 256);
    SOCFlashDataPayload chunk = {.bus = kCanBus, .offset = 254, .length = 4, .data = {1, 2, 3, 4}};
    TEST_ASSERT(!soc_handle_flash_data(kMsgId, &chunk), "page-split chunk");
    TEST_ASSERT(get_local_error_msg() == NULL, "page-split ok");
    TEST_ASSERT(soc_boot_test_tx_count == 2, "stopped at the page, then continued");
    struct can_frame split = {0};
    memcpy(&split, _testing_can_buf[kCanBus], sizeof(split));
    uint8_t split_expect[7] = {SOC_BOOT_OPCODE_FlashData, SOC_BOOT_STATUS_CmdSent, 0x00, 0x01, 0x00, 3, 4};
    TEST_ASSERT(split.can_dlc == 7 && memcmp(split.data, split_expect, 7) == 0, "second page chunk");

    reset_boot_script();
    uint8_t bad_crc[8] = {
        SOC_BOOT_OPCODE_RespError, SOC_BOOT_STATUS_BadCrc, SOC_BOOT_OPCODE_FlashEnd, 0, 0, 0, 0, 0
    };
    queue_boot_rx(bad_crc, 8);
    SOCFlashEndPayload end = {.bus = kCanBus};
    TEST_ASSERT(!soc_handle_flash_end(kMsgId, &end), "bad crc");
    TEST_ASSERT_LOCAL_ERROR_MESSAGE("bad CRC");

    _testing_can_buf_used = false;
    return TEST_SUCCESS;
}

RUN_TESTS();
