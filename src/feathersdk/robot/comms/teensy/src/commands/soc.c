#include "soc.h"
#include "../system.h"
#include "../actuator.h"
#include "../comms/comms.h"
#include "../comms/can.h"
#include "../logging.h"
#include "../../qdefs/soc_bridge_qdef.h"
#include "../comms/ethernet.h"
#include "../../qdefs/socboot_qdef.h"

#ifndef COMPILE_FOR_TEENSY
#include <pthread.h>
#include <unistd.h>
#endif

// Actuator id assigned by CMD_SOC_INITIALIZE_SOC. Incoming bridge frames are stored there.
runtime_static uint8_t soc_actuator_id = 0;
runtime_static bool soc_initialized = false;

// BQ34Z100-G1 capacity and current registers report in units of 10 mAh / 10 mA.
#define BQ_CAPACITY_MAH_PER_UNIT 10u
#define BQ_CURRENT_MA_PER_UNIT 10


bool soc_handle_initialize_soc(uint32_t msg_id, void* payload) {
    (void)msg_id;  // Suppress unused parameter compiler warning.

    SOCInitPayload* init_payload = (SOCInitPayload*)payload;
    SOCConfig* new_config = &init_payload->config;

    // Create the new actuator
    uint8_t act_id = init_payload->actuator_id;
    if (!init_actuator(act_id, init_payload->allow_reinit, new_config, sizeof(SOCConfig), NUM_SOCParamCode)) {
        return false;
    }

    // Create all of the telemetries for the actuator
    for (uint8_t i = 0; i < NUM_SOCParamCode; i++) {
        SOCParam param = soc_all_params[i];
        if (!add_actuator_param_telemetry(act_id, i, param.dtype, SOC_TELEM_SIZE, init_payload->telem_inds[i])) {
            free_actuator(act_id);
            return false;
        }
    }

    soc_actuator_id = act_id;
    soc_initialized = true;
    feather_log("Initialized SOC with id: %u", act_id);
    return false;
}


// Find the readable/writable pcode that owns this I2C register. Timestamp slots are skipped.
runtime_static uint8_t soc_pcode_for_register(uint8_t slave_addr, uint8_t reg_addr) {
    for (uint8_t i = 0; i < NUM_SOCParamCode; i++) {
        SOCParam param = soc_all_params[i];
        if (param.slave_addr == slave_addr && param.reg_addr == reg_addr && (param.readable || param.writable)) {
            return i;
        }
    }
    return NUM_SOCParamCode;
}


// READ_REGISTER is 4 bytes; WRITE_REGISTER is 6. value_ab is wire order and only used for writes.
runtime_static bool soc_send_register(
    uint8_t bus, SOCBridgeCmd cmd, SOCParam param, const uint8_t value_ab[2]
) {
    uint8_t data[6] = {
        cmd, SOC_BRIDGE_STATUS_CMD_SENT, param.slave_addr, param.reg_addr, 0, 0
    };
    uint8_t len = 4;
    if (cmd == SOC_BRIDGE_CMD_WRITE_REGISTER) {
        data[4] = value_ab[0];
        data[5] = value_ab[1];
        len = 6;
    }
    return cansend(bus, false, SOCBRIDGE_CAN_ID, data, len);
}


bool soc_handle_read_param(uint32_t msg_id, void* payload) {
    (void)msg_id;  // Suppress unused parameter compiler warning.

    SOCReadParamPayload* pyld = (SOCReadParamPayload*)payload;
    (void)pyld->node_id;  // Bridge CAN ID is fixed; the host field is unused.
    ASSERT_LOCAL(pyld->pcode < NUM_SOCParamCode, false, "Unknown SOC pcode: %u", pyld->pcode);
    SOCParam param = soc_all_params[pyld->pcode];
    ASSERT_LOCAL(param.readable, false, "SOC parameter %u is not readable", pyld->pcode);

    soc_send_register(pyld->bus, SOC_BRIDGE_CMD_READ_REGISTER, param, NULL);
    return false;
}

bool soc_handle_write_param(uint32_t msg_id, void* payload) {
    (void)msg_id;  // Suppress unused parameter compiler warning.

    SOCWriteParamPayload* pyld = (SOCWriteParamPayload*)payload;
    (void)pyld->node_id;
    ASSERT_LOCAL(pyld->pcode < NUM_SOCParamCode, false, "Unknown SOC pcode: %u", pyld->pcode);
    SOCParam param = soc_all_params[pyld->pcode];
    ASSERT_LOCAL(param.writable, false, "SOC parameter %u is not writable", pyld->pcode);
    ASSERT_LOCAL(dtype_size(param.dtype) == 2, false, "SOC parameter %u is not a 2-byte register", pyld->pcode);

    uint16_t value = (uint16_t)pyld->value;
    uint8_t wire[2];
    if (param.big_endian) {
        wire[0] = (uint8_t)(value >> 8);
        wire[1] = (uint8_t)(value & 0xFF);
    } else {
        wire[0] = (uint8_t)(value & 0xFF);
        wire[1] = (uint8_t)(value >> 8);
    }
    soc_send_register(pyld->bus, SOC_BRIDGE_CMD_WRITE_REGISTER, param, wire);
    return false;
}


runtime_static void handle_soc_register_response(SOCBridgeCmd cmd, const CAN_message_t* msg) {
    ASSERT_GLOBAL(msg->len >= 6, ;, "SOC bridge register response too short: %u", msg->len);

    uint8_t slave_addr = msg->buf[2];
    uint8_t reg_addr = msg->buf[3];
    uint8_t pcode = soc_pcode_for_register(slave_addr, reg_addr);
    ASSERT_GLOBAL(pcode < NUM_SOCParamCode, ;,
        "SOC bridge response for unknown register 0x%02X/0x%02X", slave_addr, reg_addr);

    // Write acks echo the written bytes. Telemetry is updated from read responses only.
    if (cmd == SOC_BRIDGE_CMD_WRITE_REGISTER) return;

    ASSERT_GLOBAL(soc_initialized, ;, "SOC bridge response with no initialized SOC");
    ASSERT_GLOBAL(get_actuator_config(soc_actuator_id, ERROR_SCOPE_GLOBAL) != NULL, ;,
        "SOC actuator %u not found", soc_actuator_id);

    SOCParam param = soc_all_params[pcode];
    uint8_t value_a = msg->buf[4];
    uint8_t value_b = msg->buf[5];
    uint16_t raw = (uint16_t)(param.big_endian
        ? ((unsigned)value_a << 8) | value_b
        : (unsigned)value_a | ((unsigned)value_b << 8));
    
    // BQ RemainingCapacity() and FullChargeCapacity() are in 10 mAh units. Scale to mAh (U32, so no overflow).
    if (pcode == SOC_PARAM_CODE_BQ_REMAINING_CAPACITY || pcode == SOC_PARAM_CODE_BQ_FULL_CHARGE_CAPACITY) {
        uint32_t mah = (uint32_t)raw * BQ_CAPACITY_MAH_PER_UNIT;
        insert_telemetry_value(soc_actuator_id, pcode, &mah, DATA_TYPE_U32, true);
        return;
    }

    // BQ Current() and AverageCurrent() are signed (negative while discharging) in 10 mA units. Scale to mA (I32).
    if (pcode == SOC_PARAM_CODE_BQ_CURRENT || pcode == SOC_PARAM_CODE_BQ_AVERAGE_CURRENT) {
        int32_t ma = (int32_t)(int16_t)raw * BQ_CURRENT_MA_PER_UNIT;
        insert_telemetry_value(soc_actuator_id, pcode, &ma, DATA_TYPE_I32, true);
        return;
    }

    // BQ StateOfCharge() is a percent in the low byte. The high byte is not part of the value.
    if (pcode == SOC_PARAM_CODE_BQ_STATE_OF_CHARGE) raw &= 0xFF;
    insert_telemetry_value(soc_actuator_id, pcode, &raw, DATA_TYPE_U16, true);
}


void handle_soc_can_message(uint8_t bus, const CAN_message_t* msg) {
    (void)bus;
    ASSERT_GLOBAL(msg->id == SOCBRIDGE_CAN_ID, ;, "SOC message with unexpected CAN ID 0x%X", msg->id);
    ASSERT_GLOBAL(msg->len >= sizeof(SOCBridgePayloadHeader), ;, "SOC bridge frame too short: %u", msg->len);

    uint8_t cmd = msg->buf[0];
    uint8_t status = msg->buf[1];
    // TX loopback of our own command. The bridge ignores these too.
    if (status == SOC_BRIDGE_STATUS_CMD_SENT) return;

    ASSERT_GLOBAL(status == SOC_BRIDGE_STATUS_OK, ;, "SOC bridge error status %u for cmd %u", status, cmd);

    if (cmd == SOC_BRIDGE_CMD_READ_REGISTER || cmd == SOC_BRIDGE_CMD_WRITE_REGISTER) {
        handle_soc_register_response(cmd, msg);
        return;
    }
    set_global_error_msg("SOC bridge unhandled cmd %u", cmd);
}


// --- SOC bootloader flash -------------------------------------------------
//
// The host sends one command per step (state, reboot, info, a chunk of image
// bytes, end). Each command sends the CAN frames and waits for the matching
// reply before it returns, so a lost frame is retried here rather than by
// guessing from the candump.

#ifndef COMPILE_FOR_TEENSY
static pthread_mutex_t boot_reply_mu = PTHREAD_MUTEX_INITIALIZER;
#endif

#ifdef TESTING_TEENSY
extern bool _testing_can_buf_used;
#define SOC_BOOT_TEST_RX_MAX 8
CAN_message_t soc_boot_test_rx[SOC_BOOT_TEST_RX_MAX];
uint8_t soc_boot_test_rx_count = 0;
uint8_t soc_boot_test_rx_pos = 0;
uint32_t soc_boot_test_tx_count = 0;
#endif

static bool boot_wait_active = false;
static uint8_t boot_wait_bus = 0;
static bool boot_wait_for_state = false;
static uint8_t boot_wait_command = 0;
static uint32_t boot_wait_tag = 0;
static bool boot_reply_ready = false;
static CAN_message_t boot_reply = {0};

static void boot_lock(void) {
#ifndef COMPILE_FOR_TEENSY
    pthread_mutex_lock(&boot_reply_mu);
#else
    return;
#endif
}

static void boot_unlock(void) {
#ifndef COMPILE_FOR_TEENSY
    pthread_mutex_unlock(&boot_reply_mu);
#endif
}

static const char* soc_boot_status_name(uint8_t status) {
    switch (status) {
        case SOC_BOOT_STATUS_BadDlc: return "bad DLC";
        case SOC_BOOT_STATUS_BadOpcode: return "bad opcode";
        case SOC_BOOT_STATUS_BadState: return "bad state";
        case SOC_BOOT_STATUS_BadSize: return "bad size";
        case SOC_BOOT_STATUS_BadOffset: return "bad offset";
        case SOC_BOOT_STATUS_Incomplete: return "incomplete";
        case SOC_BOOT_STATUS_BadCrc: return "bad CRC";
        case SOC_BOOT_STATUS_BadImage: return "bad image";
        case SOC_BOOT_STATUS_FlashFail: return "flash failed";
        case SOC_BOOT_STATUS_NotInBootloader: return "not in bootloader";
        case SOC_BOOT_STATUS_NoSession: return "no flash session";
        case SOC_BOOT_STATUS_BadSeq: return "bad sequence";
        default: return NULL;
    }
}

void handle_soc_boot_can_message(uint8_t bus, const CAN_message_t* msg) {
    boot_lock();
    if (!boot_wait_active || bus != boot_wait_bus || msg->len < 2 || msg->buf[1] == SOC_BOOT_STATUS_CmdSent) {
        boot_unlock();
        return;
    }

    bool matched = false;
    if (boot_wait_for_state) {
        matched = msg->buf[0] == SOC_BOOT_OPCODE_RespBootState && msg->buf[1] == SOC_BOOT_STATUS_Ok && msg->len >= 6;
    } else if ((msg->buf[0] == SOC_BOOT_OPCODE_RespAck || msg->buf[0] == SOC_BOOT_OPCODE_RespError) && msg->len >= 6 && msg->buf[2] == boot_wait_command) {
        uint32_t tag = (uint32_t)msg->buf[3] | ((uint32_t)msg->buf[4] << 8) | ((uint32_t)msg->buf[5] << 16);
        matched = tag == boot_wait_tag;
    }
    if (matched) {
        boot_reply = *msg;
        boot_reply_ready = true;
    }
    boot_unlock();
}

// Read CAN while a reply is outstanding. On the Teensy the main loop is inside
// this command, so nothing else is polling. The emulator's background thread
// delivers frames to handle_soc_boot_can_message instead.
static bool soc_boot_pump(void) {
    (void)currtime_ns();
#ifdef COMPILE_FOR_TEENSY
    Ethernet.loop();
    eth_note_client_activity();
    for (uint8_t bus = 0; bus < get_num_can_lines(); bus++) {
        CAN_message_t msg;
        if (read_physical_can(bus, &msg) > 0) {
            insert_candump_telemetry_rx(bus, &msg);
            handle_can_message(bus, &msg);
        }
    }
    return true;
#else
#ifdef TESTING_TEENSY
    if (_testing_can_buf_used) {
        if (soc_boot_test_rx_pos >= soc_boot_test_rx_count) return false;
        CAN_message_t msg = soc_boot_test_rx[soc_boot_test_rx_pos++];
        handle_can_message(boot_wait_bus, &msg);
        return true;
    }
#endif
    usleep(200);
    return true;
#endif
}

static void soc_boot_disarm(void) {
    boot_lock();
    boot_wait_active = false;
    boot_unlock();
}

// Take the reply for the wait that is still armed. A leftover flag from the previous command does not count.
static bool soc_boot_take_reply(CAN_message_t* out) {
    boot_lock();
    bool ready = boot_wait_active && boot_reply_ready;
    if (ready) {
        *out = boot_reply;
        boot_reply_ready = false;
        boot_wait_active = false;
    }
    boot_unlock();
    return ready;
}

static bool soc_boot_fail(const char* message) {
    soc_boot_disarm();
    set_local_error_msg("%s", message);
    return false;
}

// Send one command frame and wait until its reply arrives or the deadline passes.
// `attempts` counts sends. A command that erases flash uses one attempt, so a
// second copy cannot arrive while the first is still running.
static bool soc_boot_exchange(
    uint8_t bus, const uint8_t* frame, uint8_t len, bool for_state, uint8_t command, uint32_t tag,
    uint32_t timeout_ms, uint8_t attempts, CAN_message_t* reply
) {
    uint64_t deadline = raw_currtime_ns() + (uint64_t)timeout_ms * 1000000ull;
    uint8_t sends_left = attempts;

    while (true) {
        if (soc_boot_take_reply(reply)) return true;
        uint64_t now = raw_currtime_ns();
        if (sends_left == 0 || now >= deadline) return soc_boot_fail("SOC bootloader did not reply");

        boot_lock();
        boot_wait_bus = bus;
        boot_wait_for_state = for_state;
        boot_wait_command = command;
        boot_wait_tag = tag;
        boot_reply_ready = false;
        boot_wait_active = true;
        boot_unlock();
        sends_left--;
#ifdef TESTING_TEENSY
        if (_testing_can_buf_used) soc_boot_test_tx_count++;
#endif
        if (!cansend_unthrottled(bus, false, SOCBOOT_CAN_ID, frame, len)) {
            soc_boot_disarm();
            return false;
        }

        now = raw_currtime_ns();
        uint64_t slice = deadline > now ? deadline - now : 0;
        if (sends_left > 0 && slice > 400000000ull) slice = 400000000ull;
        uint64_t slice_end = now + slice;
        while (raw_currtime_ns() < slice_end) {
            if (soc_boot_take_reply(reply)) return true;
            if (!soc_boot_pump()) return soc_boot_fail("SOC bootloader did not reply");
        }
    }
}

static bool soc_boot_check_exchange(const CAN_message_t* reply) {
    if (reply->buf[0] == SOC_BOOT_OPCODE_RespError && reply->buf[1] != SOC_BOOT_STATUS_Already) {
        const char* name = soc_boot_status_name(reply->buf[1]);
        if (name != NULL) set_local_error_msg("SOC boot flash failed: %s", name);
        else set_local_error_msg("SOC boot flash failed: status %u", reply->buf[1]);
        return false;
    }
    return true;
}

bool soc_handle_get_boot_state(uint32_t msg_id, void* payload) {
    SOCGetBootStatePayload* pyld = (SOCGetBootStatePayload*)payload;
    uint8_t frame[2] = {SOC_BOOT_OPCODE_GetBootState, SOC_BOOT_STATUS_CmdSent};
    CAN_message_t reply = {0};
    if (!soc_boot_exchange(pyld->bus, frame, 2, true, 0, 0, 800, 2, &reply)) return false;

    SOCBootStateResponse response = {0};
    memcpy(&response.boot_state, reply.buf + 2, sizeof(response.boot_state));
    eth_buffer_write(msg_id, TEENSY_COMMAND_OPCODE_RESP_SUCCESS, &response, sizeof(response));
    return true;
}

bool soc_handle_reboot_into(uint32_t msg_id, void* payload) {
    (void)msg_id;
    SOCRebootIntoPayload* pyld = (SOCRebootIntoPayload*)payload;
    ASSERT_LOCAL(pyld->boot_state < NUM_SocBootState, false, "SOC boot state %u is not valid", pyld->boot_state);

    uint8_t frame[6] = {SOC_BOOT_OPCODE_RebootInto, SOC_BOOT_STATUS_CmdSent, 0, 0, 0, 0};
    memcpy(frame + 2, &pyld->boot_state, sizeof(pyld->boot_state));
    CAN_message_t reply = {0};
    if (!soc_boot_exchange(pyld->bus, frame, 6, false, SOC_BOOT_OPCODE_RebootInto, 0, 3000, 2, &reply)) return false;
    // False asks the caller to send the normal success response. True would suppress it.
    soc_boot_check_exchange(&reply);
    return false;
}

bool soc_handle_flash_info(uint32_t msg_id, void* payload) {
    (void)msg_id;
    SOCFlashInfoPayload* pyld = (SOCFlashInfoPayload*)payload;
    ASSERT_LOCAL(
        pyld->boot_state == SOC_BOOT_STATE_BootActive || pyld->boot_state == SOC_BOOT_STATE_BootBackup,
        false, "SOC flash slot %u is not Active or Backup", pyld->boot_state
    );

    uint8_t info0[8] = {SOC_BOOT_OPCODE_FlashInfo, SOC_BOOT_STATUS_CmdSent, 0, (uint8_t)pyld->boot_state, 0, 0, 0, 0};
    memcpy(info0 + 4, &pyld->image_size, sizeof(pyld->image_size));
    CAN_message_t reply = {0};
    if (!soc_boot_exchange(pyld->bus, info0, 8, false, SOC_BOOT_OPCODE_FlashInfo, 0, 2000, 4, &reply)) return false;
    if (!soc_boot_check_exchange(&reply)) return false;

    // The CRC frame erases the staging slot. One attempt: a second copy would land while the erase is still running.
    uint8_t info1[8] = {SOC_BOOT_OPCODE_FlashInfo, SOC_BOOT_STATUS_CmdSent, 1, 0, 0, 0, 0, 0};
    memcpy(info1 + 3, &pyld->image_crc, sizeof(pyld->image_crc));
    if (!soc_boot_exchange(pyld->bus, info1, 8, false, SOC_BOOT_OPCODE_FlashInfo, 1, 90000, 1, &reply)) return false;
    soc_boot_check_exchange(&reply);
    return false;
}

bool soc_handle_flash_data(uint32_t msg_id, void* payload) {
    (void)msg_id;
    SOCFlashDataPayload* pyld = (SOCFlashDataPayload*)payload;
    ASSERT_LOCAL(pyld->length > 0 && pyld->length <= SOC_FLASH_CHUNK_BYTES, false,
        "SOC flash chunk length %u is outside 1..%u", pyld->length, SOC_FLASH_CHUNK_BYTES);
    ASSERT_LOCAL(pyld->offset <= 0xFFFFFFu, false, "SOC flash offset 0x%X does not fit in a CAN frame", pyld->offset);

    uint32_t at = pyld->offset;
    uint32_t sent = 0;
    while (sent < pyld->length) {
        uint32_t room = 256u - (at % 256u);
        uint8_t n = 3;
        if (room < n) n = (uint8_t)room;
        if ((uint32_t)n > pyld->length - sent) n = (uint8_t)(pyld->length - sent);

        uint8_t frame[8] = {
            SOC_BOOT_OPCODE_FlashData, SOC_BOOT_STATUS_CmdSent,
            (uint8_t)(at & 0xFFu), (uint8_t)((at >> 8) & 0xFFu), (uint8_t)((at >> 16) & 0xFFu),
            0, 0, 0
        };
        memcpy(frame + 5, pyld->data + sent, n);
        CAN_message_t reply = {0};
        if (!soc_boot_exchange(pyld->bus, frame, (uint8_t)(5u + n), false, SOC_BOOT_OPCODE_FlashData, at, 2000, 6, &reply)) {
            return false;
        }
        if (!soc_boot_check_exchange(&reply)) return false;
        at += n;
        sent += n;
    }
    return false;
}

bool soc_handle_flash_end(uint32_t msg_id, void* payload) {
    (void)msg_id;
    SOCFlashEndPayload* pyld = (SOCFlashEndPayload*)payload;
    uint8_t frame[2] = {SOC_BOOT_OPCODE_FlashEnd, SOC_BOOT_STATUS_CmdSent};
    CAN_message_t reply = {0};
    // Copying the staged image into its slot is one long command. Do not send it twice.
    if (!soc_boot_exchange(pyld->bus, frame, 2, false, SOC_BOOT_OPCODE_FlashEnd, 0, 120000, 1, &reply)) return false;
    soc_boot_check_exchange(&reply);
    return false;
}
