#include "soc_helper.h"
#include "boot_service.hpp"
#include "qdefs/soc_bridge_qdef.h"
#include "qdefs/socboot_qdef.h"
#include <stddef.h>
#include <string.h>


static CanMsg response;
static uint8_t response_pending;
static uint8_t reboot_after_reply;
static uint8_t gate_state;
static uint64_t last_i2c_stop_us;

// Map I2C status to our own status code.
static inline uint8_t map_i2c_status(uint8_t status) {
    switch (status) {
        case 0:  return SOC_BRIDGE_STATUS_OK;
        case 1:  return SOC_BRIDGE_STATUS_I2C_DATA_TOO_LONG;
        case 2:  return SOC_BRIDGE_STATUS_I2C_ADDRESS_NACK;
        case 3:  return SOC_BRIDGE_STATUS_I2C_DATA_NACK;
        default: 
            Serial.printf("Unknown I2C status: %d\n", status);
            return SOC_BRIDGE_STATUS_I2C_OTHER_ERROR;
    }
}

/**
 * Makes sure there has been at least I2C_BUS_FREE_US microseconds since the last I2C operation, to satisfy the I2C
 * bus free time requirement. If not, sleep until the bus is ready.
 */
static void wait_for_i2c_bus_free(void) {
    if (last_i2c_stop_us == 0) return;
    uint64_t now_us = time_us_64();
    uint64_t ready_us = last_i2c_stop_us + I2C_BUS_FREE_US;
    if (now_us < ready_us) sleep_us((uint32_t)(ready_us - now_us));
}

// Read 2 bytes of data from the I2C bus from the given address and register.
static uint8_t read_register(uint8_t address, uint8_t reg, uint8_t *val_a, uint8_t *val_b) {
    wait_for_i2c_bus_free();
    while (Wire.available()) Wire.read();  // Clear any stale bytes on I2C bus

    // Send the address/register to the slave device. If it fails, return the status.
    Wire.beginTransmission(address);
    Wire.write(reg);
    uint8_t pointer_status = Wire.endTransmission(false);
    if (pointer_status != 0) {
        last_i2c_stop_us = time_us_64();
        return map_i2c_status(pointer_status);
    }

    // Request the 2 bytes of data from the slave device. If it fails, return the status.
    size_t received = Wire.requestFrom(address, (size_t)2);
    last_i2c_stop_us = time_us_64();
    if (received != 2) {
        while (Wire.available()) Wire.read();  // Clear any stale bytes on I2C bus
        return SOC_BRIDGE_STATUS_I2C_SHORT_READ;
    }

    *val_a = (uint8_t)Wire.read();
    *val_b = (uint8_t)Wire.read();
    return SOC_BRIDGE_STATUS_OK;
}

// Write a value on the I2C bus to the given address and register.
static uint8_t write_register(uint8_t address, uint8_t reg, uint8_t val_a, uint8_t val_b) {
    wait_for_i2c_bus_free();

    Wire.beginTransmission(address);
    Wire.write(reg);
    Wire.write(val_a);
    Wire.write(val_b);

    uint8_t status = Wire.endTransmission(true);
    last_i2c_stop_us = time_us_64();
    return map_i2c_status(status);
}

static void process_request(const CanMsg *request) {
    uint8_t boot_reply[8];
    const int boot = boot_handle(request->isStandardId(), request->getStandardId(),
                                  request->data, request->data_length, boot_reply);
    if (boot != BOOT_NOT_OURS) {
        if (boot == BOOT_IGNORED) return;
        memset(response.data, 0, sizeof(response.data));
        memcpy(response.data, boot_reply, sizeof(boot_reply));
        response.id = CanStandardId(SOCBOOT_CAN_ID);
        response.data_length = FRAME_LENGTH;
        response_pending = 1;
        reboot_after_reply = boot == BOOT_REPLY_REBOOT ? 1 : 0;
        return;
    }

    // Make sure the request is meant for us and should be responded to
    if ((request->id & 0xE0000000UL) != 0 || !request->isStandardId() || request->getStandardId() != SOCBRIDGE_CAN_ID) {
        return;
    }
    response.id = CanStandardId(SOCBRIDGE_CAN_ID);
    reboot_after_reply = 0;

    // Need at least a header to validate status / echo cmd.
    if (request->data_length < sizeof(SOCBridgePayloadHeader)) {
        if (request->data_length < 1) return;
        memset(response.data, 0, sizeof(response.data));
        ((SOCBridgePayloadHeader *)response.data)->cmd = request->data[0];
        ((SOCBridgePayloadHeader *)response.data)->status = SOC_BRIDGE_STATUS_BAD_DLC;
        response_pending = 1;
        return;
    }

    // Get the header from the request, and ignore any non-sent commands.
    SOCBridgePayloadHeader *header = (SOCBridgePayloadHeader *)request->data;
    if (header->status != SOC_BRIDGE_STATUS_CMD_SENT) {
        return;
    }

    memset(response.data, 0, sizeof(response.data));
    ((SOCBridgePayloadHeader *)response.data)->cmd = header->cmd;
    response_pending = 1;  // Set the response pending flag as we will always respond to requests.

    // Macro to get the payload from the request and ensure the DLC is large enough.
    #define GET_PYLD_RESP(pyld_type, resp_type) \
        if (request->data_length < sizeof(pyld_type)) { \
            ((SOCBridgePayloadHeader *)response.data)->status = SOC_BRIDGE_STATUS_BAD_DLC; \
            return; \
        } \
        pyld_type *pyld = (pyld_type *)request->data; \
        resp_type *resp = (resp_type *)response.data;

    if (header->cmd == SOC_BRIDGE_CMD_READ_REGISTER) {
        GET_PYLD_RESP(SOCBridgeRegisterReadCommandPayload, SOCBridgeRegisterReadResponsePayload);
        resp->header.status = read_register(pyld->slave_addr, pyld->reg_addr, &resp->value_a, &resp->value_b);
        resp->slave_addr = pyld->slave_addr;
        resp->reg_addr = pyld->reg_addr;

    } else if (header->cmd == SOC_BRIDGE_CMD_WRITE_REGISTER) {
        GET_PYLD_RESP(SOCBridgeRegisterWriteCommandPayload, SOCBridgeRegisterWriteResponsePayload);
        resp->header.status = write_register(pyld->slave_addr, pyld->reg_addr, pyld->value_a, pyld->value_b);
        resp->slave_addr = pyld->slave_addr;
        resp->reg_addr = pyld->reg_addr;
        resp->value_a = pyld->value_a;
        resp->value_b = pyld->value_b;

    } else if (header->cmd == SOC_BRIDGE_CMD_GATE_GET) {
        GET_PYLD_RESP(SOCBridgeGateGetCommandPayload, SOCBridgeGateGetResponsePayload);
        resp->header.status = SOC_BRIDGE_STATUS_OK;
        resp->gate_state = gate_state;

    } else if (header->cmd == SOC_BRIDGE_CMD_GATE_SET) {
        GET_PYLD_RESP(SOCBridgeGateSetCommandPayload, SOCBridgeGateSetResponsePayload);
        gate_state = pyld->gate_state > 0 ? 1 : 0;
        gpio_put(GATE_PIN, gate_state != 0);
        resp->header.status = SOC_BRIDGE_STATUS_OK;

    } else {  // An unknown operation.
        GET_PYLD_RESP(SOCBridgePayloadHeader, SOCBridgePayloadHeader);
        resp->status = SOC_BRIDGE_STATUS_BAD_OPERATION;
    }

    #undef GET_PYLD_RESP
}

void soc_setup(void) {
    Serial.begin(115200);

    // Initialize gate
    gpio_init(GATE_PIN);
    gpio_put(GATE_PIN, true);
    gpio_set_dir(GATE_PIN, GPIO_OUT);
    gate_state = 1;

    // Initialize I2C
    pinMode(SDA_PIN, INPUT);
    pinMode(SCL_PIN, INPUT);
    delay(10);
    Wire.setSDA(SDA_PIN);
    Wire.setSCL(SCL_PIN);
    Wire.begin();
    Wire.setClock(I2C_HZ);

    // Initialize CAN lines
    CAN.setTX(CAN_TX_PIN);
    CAN.setRX(CAN_RX_PIN);
    CAN.begin(CAN_BAUD_RATE, CAN_RX_QUEUE_LENGTH);
    boot_arm_poll();

    response_pending = 0;
    reboot_after_reply = 0;
    last_i2c_stop_us = 0;
    boot_keep_marker();

    // This will always be our response ID
    response.id = CanStandardId(SOCBRIDGE_CAN_ID);
    response.data_length = FRAME_LENGTH;
}

void soc_loop(void) {
    CanMsg msg;
    // Frames come from the bootloader poll, not from a private CAN read. That
    // poll answers RebootInto itself, and boot_pet resets us if it stops.
    if (boot_take_frame(msg) && !response_pending) {
        process_request(&msg);
    }
    boot_pet();

    if (response_pending && CAN.write(response) > 0) {
        response_pending = 0;
        if (reboot_after_reply) {
            reboot_after_reply = 0;
            delay(20);
            boot_reboot();
        }
    }
}
