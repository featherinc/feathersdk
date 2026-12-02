from quill import UINT8, UINT16, QuillConstant, QuillEnum, QuillPackedStruct


SOCBRIDGE_CAN_ID = QuillConstant("SOCBRIDGE_CAN_ID", UINT16, 0x601)
"""The CAN ID of the rp2040 pico that is running the soc_bridge firmware."""


class SOCBridgeCmd(QuillEnum):
    """Commands that can be sent to the soc_bridge firmware."""
    _DATA_TYPE = UINT8
    READ_REGISTER = 0
    """Read a register from a i2c slave device."""
    WRITE_REGISTER = 1
    """Write to a register of a i2c slave device."""
    GATE_SET = 2
    """Set the gate state (open or closed) of the soc_bridge firmware."""
    GATE_GET = 3
    """Get the gate state (open or closed) of the soc_bridge firmware."""


class SOCBridgeStatus(QuillEnum):
    """Status codes that can be returned by the soc_bridge firmware."""
    _DATA_TYPE = UINT8
    CMD_SENT = 0
    """Status value that should be used when the command is sent to the soc_bridge firmware."""
    OK = 1
    """Command was successful."""
    BAD_DLC = 2
    """The DLC of the CAN frame is too small for the command."""
    BAD_OPERATION = 3
    """The command is not valid."""
    I2C_DATA_TOO_LONG = 4
    """The data to read is too long."""
    I2C_ADDRESS_NACK = 5
    """The address of the i2c slave device was not acknowledged."""
    I2C_DATA_NACK = 6
    """The data of the i2c slave device was not acknowledged."""
    I2C_OTHER_ERROR = 7
    """An unknown I2C error occurred."""
    I2C_SHORT_READ = 8
    """The read data was shorter than expected."""


class SOCBridgePayloadHeader(QuillPackedStruct):
    """Header for a payload, in both send/recv directions."""
    cmd = UINT8
    """The command code. Should always be SOCBridgeCmd.READ_REGISTER."""
    status = UINT8
    """The status of the command. Should be 0 on a sent command, 1 on a successful response, and > 1 on an error response."""

_PYLD_HEADER = SOCBridgePayloadHeader()


class SOCBridgeRegisterReadCommandPayload(QuillPackedStruct):
    """Payload for the READ_REGISTER command, in both send/recv directions."""
    header = _PYLD_HEADER
    """The header of the payload."""
    slave_addr = UINT8
    """The address of the i2c slave device."""
    reg_addr = UINT8
    """The address of the register to read."""


class SOCBridgeRegisterReadResponsePayload(QuillPackedStruct):
    """Payload for the READ_REGISTER response, in both send/recv directions."""
    header = _PYLD_HEADER
    """The header of the payload."""
    slave_addr = UINT8
    """The address of the i2c slave device."""
    reg_addr = UINT8
    """The address of the register that was read."""
    value_a = UINT8
    """The first byte of the value read from the register. Can be little-endian or big-endian depending on the slave device."""
    value_b = UINT8
    """The second byte of the value read from the register. Can be little-endian or big-endian depending on the slave device."""


class SOCBridgeRegisterWriteCommandPayload(QuillPackedStruct):
    """Payload for the WRITE_REGISTER command, in both send/recv directions."""
    header = _PYLD_HEADER
    """The header of the payload."""
    slave_addr = UINT8
    """The address of the i2c slave device."""
    reg_addr = UINT8
    """The address of the register to write."""
    value_a = UINT8
    """The first byte of the value to write to the register. Can be little-endian or big-endian depending on the slave device."""
    value_b = UINT8
    """The second byte of the value to write to the register. Can be little-endian or big-endian depending on the slave device."""


class SOCBridgeRegisterWriteResponsePayload(QuillPackedStruct):
    """Payload for the WRITE_REGISTER response, in both send/recv directions."""
    header = _PYLD_HEADER
    """The header of the payload."""
    slave_addr = UINT8
    """The address of the i2c slave device."""
    reg_addr = UINT8
    """The address of the register that was written to."""
    value_a = UINT8
    """The first byte of the value that was written to the register. Can be little-endian or big-endian depending on the slave device."""
    value_b = UINT8
    """The second byte of the value that was written to the register. Can be little-endian or big-endian depending on the slave device."""


class SOCBridgeGateSetCommandPayload(QuillPackedStruct):
    """Payload for the GATE_SET command, in both send/recv directions."""
    header = _PYLD_HEADER
    """The header of the payload."""
    gate_state = UINT8
    """The state of the gate. 0 for closed, 1 for open."""


class SOCBridgeGateSetResponsePayload(QuillPackedStruct):
    """Payload for the GATE_SET response, in both send/recv directions."""
    header = _PYLD_HEADER
    """The header of the payload."""


class SOCBridgeGateGetCommandPayload(QuillPackedStruct):
    """Payload for the GATE_GET command, in both send/recv directions."""
    header = _PYLD_HEADER
    """The header of the payload."""


class SOCBridgeGateGetResponsePayload(QuillPackedStruct):
    """Payload for the GATE_GET response, in both send/recv directions."""
    header = _PYLD_HEADER
    """The header of the payload."""
    gate_state = UINT8
    """The state of the gate. 0 for closed, 1 for open."""
