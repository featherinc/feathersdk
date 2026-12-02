from quill import (
    BOOL, CONST_STRING, FLOAT32, INT64, UINT8, UINT16, UINT32, UINT64, Language, QuillArray, QuillConstant, QuillEnum,
    QuillMacro, QuillStruct
)


MAX_NUM_ACTUATORS = QuillConstant("MAX_NUM_ACTUATORS", UINT8, 0x80, use_macro=True)
"""The maximum number of actuators that can be supported."""


MAX_NUM_ACTUATOR_PARAM_TELEMETRIES = QuillConstant("MAX_NUM_ACTUATOR_PARAM_TELEMETRIES", UINT8, 65, use_macro=True)
"""The maximum number of telemetry indices that can be supported per actuator parameter."""


TEENSY_HOST = QuillConstant("TEENSY_HOST", CONST_STRING, "feather-teensy.local", use_macro=True)
"""mDNS name of the Teensy. The firmware hostname is this name without the `.local` suffix."""


TEENSY_MAC = QuillConstant("TEENSY_MAC", CONST_STRING, "04:e9:e5:00:00:01", use_macro=True)
"""Ethernet MAC of the Teensy."""


TEENSY_PORT = QuillConstant("TEENSY_PORT", UINT16, 6613, use_macro=True)
"""TCP port of the Teensy command server."""


SRC_HASH_START = QuillConstant("SRC_HASH_START", CONST_STRING, "__FEATHER_SOURCE_HASH__", use_macro=True)
"""Prefix wrapped around the decimal firmware source hash."""


SRC_HASH_END = QuillConstant("SRC_HASH_END", CONST_STRING, "__END_FEATHER_SOURCE_HASH__", use_macro=True)
"""Suffix wrapped around the decimal firmware source hash."""


class GetBoardTimeResponsePayload(QuillStruct):
    """Response payload for the get board time command."""
    board_time_nanos = UINT64
    """The board time in nanoseconds."""


class CommsConfig(QuillStruct):
    """Configuration for the comms system."""
    server_run_time_nanos = UINT32
    """Max time to run server loop for in nanoseconds."""
    can_read_run_time_nanos = UINT32
    """Max time to poll the CAN lines for in nanoseconds."""
    max_can_rate = FLOAT32
    """Maximum messages per second that can be sent on a CAN interface."""
    can_leniency = FLOAT32
    """Amount of leniency allowed when checking for CAN bus overload."""

_COMMS_CONFIG = CommsConfig()


class InitializeConfig(QuillStruct):
    """Configuration for the initialize command."""
    comms_config = _COMMS_CONFIG
    """Configuration for the comms system."""


# Used to check that we are passing correct values to Quill
_DEFAULT_COMMS_CONFIG_CHECKED = _COMMS_CONFIG(
    name="DEFAULT_COMMS_CONFIG",
    server_run_time_nanos=100000,
    can_read_run_time_nanos=100000,
    max_can_rate=3000.0,
    can_leniency=100.0,
)

# This needed to be a macro in order to statically initialize the default comms config in the teensy firmware
# Remove the trailing semicolon since the macro is used in C tests as `func_call(&(CommsConfig)DEFAULT_COMMS_CONFIG)`
DEFAULT_COMMS_CONFIG = QuillMacro(
    name="DEFAULT_COMMS_CONFIG", 
    language=Language.C, 
    definition=_DEFAULT_COMMS_CONFIG_CHECKED.generate_code(Language.C).partition('=')[2].strip().rstrip(';')
)
"""Default comms configuration."""


class TeensyCommandOpcode(QuillEnum):
    """The opcode for a Teensy command."""
    _DATA_TYPE = UINT32

    # Responses ------------------------------
    RESP_SUCCESS = 0
    """A success response. Payload is empty."""
    RESP_ERROR = 1
    """An error occured in the last command."""
    RESP_ECHO = 2
    """A response to the echo command. Used for testing"""
    RESP_ACTUATOR_TELEMETRY = 3
    """A response to the get actuator telemetry command. Contains the telemetry for all actuators."""
    RESP_CANDUMP = 4
    """A response to the get candump command. Contains the candump telemetry for all CAN lines."""
    RESP_BOARD_TIME = 5
    """A response to the get board time command. Contains the board time in nanoseconds."""
    RESP_SRC_HASH = 6
    """A response to the get src hash command. Contains the source hash of the firmware."""
    RESP_NUM_CAN_LINES = 7
    """A response to the get num can lines command. Contains the number of CAN lines."""

    RESERVED_FOR_FUTURE_USE_8 = 8
    RESERVED_FOR_FUTURE_USE_9 = 9

    # Utility commands -----------------------
    CMD_ECHO = 10
    """A command to echo a message to the client. Used for testing"""
    CMD_INITIALIZE = 11
    """A command to initialize the comms system. Contains the comms configuration."""
    CMD_GET_GLOBAL_ERROR_MSG = 12
    """A command to get the global error message."""
    CMD_GET_ACTUATOR_TELEMETRY = 13
    """A command to get the actuator telemetry."""
    CMD_GET_CANDUMP = 14
    """A command to get the candump telemetry."""
    CMD_GET_BOARD_TIME = 15
    """A command to get the board time."""
    CMD_SET_LOGGING = 16
    """A command to set whether the teensy should log to the serial port."""
    CMD_SET_TIMESTAMP_OFFSET = 17
    """A command to set the teensy board's timestamp offset."""
    CMD_FLASH_TEENSY = 18
    """A command to start the process of flashing the teensy firmware."""
    CMD_REBOOT = 19
    """A command to reboot the teensy."""
    CMD_GET_SRC_HASH = 20
    """A command to get the source hash of the firmware."""
    CMD_GET_NUM_CAN_LINES = 21
    """A command to get the number of CAN lines."""
    CMD_SEND_CAN = 22
    """A command to send a plain CAN frame on a given bus."""

    RESERVED_FOR_FUTURE_USE_23 = 23
    RESERVED_FOR_FUTURE_USE_24 = 24
    RESERVED_FOR_FUTURE_USE_25 = 25
    RESERVED_FOR_FUTURE_USE_26 = 26
    RESERVED_FOR_FUTURE_USE_27 = 27
    RESERVED_FOR_FUTURE_USE_28 = 28
    RESERVED_FOR_FUTURE_USE_29 = 29

    # RobStride commands -----------------------
    CMD_ROB_INITIALIZE_MOTOR = 30
    """A command to initialize a RobStride motor."""
    CMD_ROB_GET_DEVICE_ID = 31
    """A command to get the device ID of a RobStride motor. Will be present in actuator telemetry."""
    CMD_ROB_OPERATION_CONTROL = 32
    """A command to send an operation control command to a RobStride motor."""
    CMD_ROB_ENABLE = 33
    """A command to enable a RobStride motor."""
    CMD_ROB_DISABLE = 34
    """A command to disable a RobStride motor."""
    CMD_ROB_ZERO_POSITION = 35
    """A command to zero the position of a RobStride motor."""
    CMD_ROB_SET_ID = 36
    """A command to set the ID of a RobStride motor."""
    CMD_ROB_BEGIN_FLASH = 37
    """A command to begin the process of flashing a RobStride motor."""
    CMD_ROB_FLASH_FILE_INFO = 38
    """A command to send the flashing file info of a RobStride motor."""
    CMD_ROB_FLASH_DATA = 39
    """A command to send the flashing data of a RobStride motor."""
    CMD_ROB_END_FLASH = 40
    """A command to end the process of flashing a RobStride motor."""
    CMD_ROB_READ_PARAM = 41
    """A command to read a robstride parameter."""
    CMD_ROB_WRITE_PARAM = 42
    """A command to write a robstride parameter."""
    CMD_ROB_SAVE_MOTOR_DATA = 43
    """Unknown what this actually does"""
    CMD_ROB_SET_ACTIVE_REPORTING = 44
    """A command to set the active reporting of a RobStride motor. Motor will now send can feedback messages at a set
       interval."""
    CMD_ROB_SET_SKIP_WRITE_PARAM_CHECKS = 45
    """A command to set the skip write param checks of a RobStride motor."""
    CMD_ROB_GET_FIRMWARE_VERSION = 46
    """A command to read the firmware version of a RobStride motor. Will be present in actuator telemetry."""

    RESERVED_FOR_FUTURE_USE_47 = 47
    RESERVED_FOR_FUTURE_USE_48 = 48
    RESERVED_FOR_FUTURE_USE_49 = 49

    # EZMotion commands -----------------------
    CMD_EZ_MOTION_INITIALIZE_MOTOR = 50
    """A command to initialize an EZMotion motor."""
    CMD_EZ_MOTION_READ_PARAM = 51
    """A command to read an EZMotion parameter."""
    CMD_EZ_MOTION_WRITE_PARAM = 52
    """A command to write an EZMotion parameter."""
    CMD_EZ_MOTION_SET_CONTROL_WORD = 53
    """A command to set the control word of an EZMotion motor."""
    CMD_EZ_MOTION_SET_ADMIN_PARAMS = 54
    """A command to set the admin parameters of an EZMotion motor."""

    RESERVED_FOR_FUTURE_USE_55 = 55
    RESERVED_FOR_FUTURE_USE_56 = 56
    RESERVED_FOR_FUTURE_USE_57 = 57
    RESERVED_FOR_FUTURE_USE_58 = 58
    RESERVED_FOR_FUTURE_USE_59 = 59

    # SOC commands -----------------------
    CMD_SOC_INITIALIZE_SOC = 60
    """A command to initialize the SOC."""
    CMD_SOC_READ_PARAM = 61
    """A command to read a SOC parameter."""
    CMD_SOC_WRITE_PARAM = 62
    """A command to write a SOC parameter."""
    CMD_SOC_GET_BOOT_STATE = 63
    """Read the SOC bootloader state on one CAN bus. The response payload is ``SOCBootStateResponse``."""
    CMD_SOC_REBOOT_INTO = 64
    """Store a SOC boot state and reboot the board into it."""
    CMD_SOC_FLASH_INFO = 65
    """Open a SOC flash session for one image: slot, size, and CRC."""
    CMD_SOC_FLASH_DATA = 66
    """Write the next bytes of the open SOC flash session."""
    CMD_SOC_FLASH_END = 67
    """Finish the SOC flash session: check the CRC, copy the image into its slot, and commit metadata."""

    RESERVED_FOR_FUTURE_USE_68 = 68
    RESERVED_FOR_FUTURE_USE_69 = 69

    # RealHand commands ---------------------
    CMD_REALHAND_INITIALIZE_MOTOR = 70
    """A command to initialize a RealHand O6 hand."""
    CMD_REALHAND_READ_PARAM = 71
    """A command to query a RealHand parameter. The hand replies on the same CAN id."""
    CMD_REALHAND_WRITE_PARAM = 72
    """A command to write a 6-byte RealHand parameter (one byte per finger)."""

    RESERVED_FOR_FUTURE_USE_73 = 73
    RESERVED_FOR_FUTURE_USE_74 = 74
    RESERVED_FOR_FUTURE_USE_75 = 75
    RESERVED_FOR_FUTURE_USE_76 = 76
    RESERVED_FOR_FUTURE_USE_77 = 77
    RESERVED_FOR_FUTURE_USE_78 = 78
    RESERVED_FOR_FUTURE_USE_79 = 79

    # Damiao commands -----------------------
    CMD_DAMIAO_INITIALIZE_MOTOR = 80
    """A command to initialize a Damiao motor."""
    CMD_DAMIAO_ENABLE = 81
    """A command to enable a Damiao motor."""
    CMD_DAMIAO_DISABLE = 82
    """A command to disable a Damiao motor."""
    CMD_DAMIAO_CLEAR_ERROR = 83
    """A command to clear a Damiao motor's fault, e.g. after its communication watchdog tripped."""
    CMD_DAMIAO_SAVE_ZERO = 84
    """A command to save a Damiao motor's current position as its zero."""
    CMD_DAMIAO_MIT_CONTROL = 85
    """A command to send an MIT-mode control frame to a Damiao motor."""
    CMD_DAMIAO_READ_PARAM = 86
    """A command to read a Damiao register parameter. Will be present in actuator telemetry."""

    CMD_DAMIAO_WRITE_PARAM = 87
    """A command to write a writable Damiao register (MASTER_ID, ESC_ID). Takes effect at once, but is lost at power off
    unless saved with `CMD_DAMIAO_SAVE_PARAMS`."""
    CMD_DAMIAO_SAVE_PARAMS = 88
    """A command to save a Damiao motor's registers to flash. The motor must be disabled. It sends no acknowledgement."""

    RESERVED_FOR_FUTURE_USE_89 = 89

    # TCHL commands -------------------------
    CMD_TCHL_INITIALIZE_MOTOR = 90
    """A command to initialize a TCHL motor."""
    CMD_TCHL_READ_PARAM = 91
    """A command to read a TCHL register parameter. Will be present in actuator telemetry."""
    CMD_TCHL_WRITE_PARAM = 92
    """A command to write a writable TCHL register parameter. The motor's acknowledgement echoes the value, which will
    be present in actuator telemetry."""
    CMD_TCHL_SET_CONTROL_WORD = 93
    """A command to send a TCHL motor its control word: enable, pause and emergency stop. The motor does not reply."""
    CMD_TCHL_POSITION_CONTROL = 94
    """A command to send a position target to a TCHL motor in position mode. The motor replies with feedback frame 1."""
    CMD_TCHL_VELOCITY_CONTROL = 95
    """A command to send a speed target to a TCHL motor in speed mode. The motor replies with feedback frame 1."""
    CMD_TCHL_TORQUE_CONTROL = 96
    """A command to send a torque target to a TCHL motor in torque mode. The motor replies with feedback frame 1."""
    CMD_TCHL_REQUEST_FEEDBACK = 97
    """A command to ask a TCHL motor for one of its feedback frames. Will be present in actuator telemetry."""

    RESERVED_FOR_FUTURE_USE_98 = 98
    RESERVED_FOR_FUTURE_USE_99 = 99


class ClientCommandHeader(QuillStruct):
    """Header that is present in every sent/received command message to/from the client."""
    msg_id = UINT32
    """The message ID."""
    opcode = TeensyCommandOpcode()
    """The command opcode."""
    payload_size = UINT32
    """The payload size."""


class SetLoggingPayload(QuillStruct):
    """Payload for the set logging command."""
    enabled = BOOL
    """Whether the teensy should log to the serial port."""


class SetTimestampOffsetPayload(QuillStruct):
    """Payload for the set timestamp offset command."""
    offset = INT64
    """The timestamp offset."""


class GetNumCanLinesResponsePayload(QuillStruct):
    """Payload for the get num can lines command."""
    num_can_lines = UINT32
    """The number of CAN lines."""


class SendCanPayload(QuillStruct):
    """Payload for the send CAN command."""
    can_bus = UINT8
    """CAN bus index to send on."""
    extended = BOOL
    """Whether the message is an extended (29-bit) frame."""
    dlc = UINT8
    """Number of data bytes (0–8)."""
    can_id = UINT32
    """CAN ID of the message."""
    data = QuillArray("data", UINT8, 8)
    """Data bytes to send (only the first ``dlc`` bytes are used)."""


ECHO_PAYLOAD_SIZE = QuillConstant("ECHO_PAYLOAD_SIZE", UINT8, 16)
"""The size of the echo payload."""
