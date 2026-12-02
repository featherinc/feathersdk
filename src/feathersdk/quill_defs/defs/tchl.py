from typing import Tuple

from quill import (
    BOOL, INT16, INT32, INT64, UINT8, UINT16, UINT32, Language, QuillArray, QuillConstant, QuillEnum, QuillMacro,
    QuillStruct,
)

from .data_type import DataType, quill_dtype
from .telemetry_param import LARGE_TELEMETRY_SIZE, SMALL_TELEMETRY_SIZE, TelemetryParam, finalize_params


def _int_range(dtype: int) -> Tuple[int, int]:
    """The smallest and largest value an integer data type can hold."""
    limits = quill_dtype(dtype)
    assert isinstance(limits.min_value, int) and isinstance(limits.max_value, int), f"{dtype} is not an integer type"
    return limits.min_value, limits.max_value


_U16_MAX = _int_range(DataType.U16)[1]
_U32_MAX = _int_range(DataType.U32)[1]
_I32_MIN, _I32_MAX = _int_range(DataType.I32)


class TCHLControlMode(QuillEnum):
    """TCHL control modes (`CONTROL_MODE` register, 0x1A00).

    The synchronous modes are listed so a mode read back from the motor can be decoded. The SDK does not drive them:
    they need instruction frame 1 and the sync remote frame, which are not implemented.
    """
    _DATA_TYPE = UINT8
    POSITION = 1
    """Position mode: the motor plans its own path to the target sent in a position command."""
    VELOCITY = 2
    """Speed mode: the motor ramps to the speed sent in a velocity command."""
    TORQUE = 3
    """Torque mode: the motor ramps to the torque sent in a torque command."""
    ZERO = 4
    """Zeroing mode: enabling the motor in this mode makes its current position the zero position."""
    SYNC_POSITION = 8
    """Synchronous position mode. Not supported by the SDK."""
    SYNC_VELOCITY = 9
    """Synchronous speed mode. Not supported by the SDK."""
    SYNC_TORQUE = 10
    """Synchronous torque mode. Not supported by the SDK."""

_TCHL_CONTROL_MODE = TCHLControlMode()


class TCHLState(QuillEnum):
    """The 2-bit fault state a TCHL motor reports in feedback frame 1 and in bits 2-3 of its status word."""
    _DATA_TYPE = UINT8
    NORMAL = 0
    """No warning or fault."""
    WARNING = 1
    """A warning is active. The motor keeps running."""
    FAULT = 2
    """A fault is active. The motor has stopped."""


class TCHLStatusFlag(QuillEnum):
    """Bit masks of the single-bit flags in the TCHL status word (`FB_STATUS_WORD`, register 0x1A21).

    Bits 2-3 are not a flag: they hold a `TCHLState`.
    """
    _DATA_TYPE = UINT16
    ENABLED = 0x01
    """The motor is enabled."""
    TARGET_REACHED = 0x02
    """The position target has been reached (see `POSITION_REACHED_WINDOW` and `POSITION_REACHED_TIME`)."""
    PAUSED = 0x10
    """The pause bit of the control word is in effect."""
    EMERGENCY_STOP = 0x20
    """The emergency stop bit of the control word is in effect."""
    ZEROED = 0x40
    """In zeroing mode: the current position was set as zero."""


class TCHLFeedbackFrame(QuillEnum):
    """Which feedback frame to ask a TCHL motor for (instruction frame 5)."""
    _DATA_TYPE = UINT8
    FRAME_1 = 0
    """Actual position, speed and torque, with the fault state and the enabled bit."""
    FRAME_2 = 1
    """The position, speed and torque the motor is currently demanding of itself."""
    FRAME_3 = 2
    """Position deviation, status word and fault code."""

_TCHL_FEEDBACK_FRAME = TCHLFeedbackFrame()


class TCHLFaultCode(QuillEnum):
    """TCHL fault and warning codes: the hex digits after `Er.` in the manual's alarm table.

    Most faults can be cleared with a fault reset. The ones marked "not resettable" need a power cycle.
    """
    _DATA_TYPE = UINT16
    NO_FAULT = 0x000
    """No fault."""
    HARDWARE_SHORT_CIRCUIT = 0x001
    """Short-circuit protection of the power stage tripped. Not resettable."""
    SOFTWARE_OVERCURRENT = 0x002
    """Excessive phase current detected. Not resettable."""
    EEPROM_READ = 0x003
    """EEPROM read error. Not resettable."""
    EEPROM_WRITE = 0x004
    """EEPROM write error, or the EEPROM is written too often. Not resettable."""
    EEPROM_INIT = 0x005
    """EEPROM initialization failed, or the system parameters are abnormal. Not resettable."""
    ADC_SAMPLING = 0x006
    """ADC module failure. Not resettable."""
    ENCODER_DISCONNECTED = 0x007
    """Encoder wire break."""
    ENCODER_CRC = 0x008
    """Encoder CRC check failed."""
    ENCODER_COUNT = 0x009
    """Internal counting error in the encoder."""
    BUS_UNDERVOLTAGE = 0x00A
    """Bus voltage is below 36 V."""
    BUS_OVERVOLTAGE = 0x00B
    """Bus voltage is above its limit (59 V by default)."""
    CURRENT_SAMPLING = 0x00C
    """Phase current sampling failure. Not resettable."""
    MOTOR_OVERLOAD = 0x00D
    """The load exceeded the motor's rated capacity for too long."""
    DRIVE_OVERLOAD = 0x00E
    """The load exceeded the drive's rated capacity for too long."""
    MOTOR_OVERHEAT = 0x00F
    """Motor temperature is above its fault threshold."""
    DRIVE_OVERHEAT = 0x010
    """Driver MOSFET temperature is above its fault threshold."""
    OVERSPEED = 0x012
    """Motor speed is above the drive's maximum speed."""
    POSITION_DEVIATION = 0x013
    """Position deviation is above `POSITION_DEVIATION_THRESHOLD`."""
    ENCODER_OVERHEAT = 0x018
    """Encoder temperature is above its limit."""
    ENCODER_BATTERY_LOW_WARNING = 0x019
    """Encoder battery voltage is below 3.1 V."""
    ENCODER_BATTERY_LOW = 0x01A
    """Encoder battery voltage is below 2.5 V."""
    MOTOR_MISMATCH = 0x01B
    """The drive and motor do not match (wrong motor code). Not resettable."""
    MAIN_POWER_FAILURE = 0x01D
    """Phase loss on the main power supply input."""
    MOTOR_STALL = 0x01E
    """Motor stalled."""
    SECOND_ENCODER_DISCONNECTED = 0x02C
    """The second encoder's cable is open-circuit."""
    SECOND_ENCODER_INTERNAL = 0x02D
    """The second encoder could not parse its position."""
    SECOND_ENCODER_CRC = 0x02E
    """The second encoder had consecutive CRC errors."""
    SECOND_ENCODER_CONFIG = 0x02F
    """The second encoder is configured wrongly. Not resettable."""
    SECOND_ENCODER_VOLTAGE_LOW = 0x030
    """The second encoder's voltage is low."""
    SECOND_ENCODER_VOLTAGE_LOW_WARNING = 0x031
    """The second encoder's voltage is getting low."""
    SPEED_COMMAND_OVER_LIMIT = 0x032
    """The speed command the position loop produced is above the allowed limit."""
    TORQUE_DEVIATION = 0x033
    """The torque loop's feedback is far from its command."""
    TORQUE_SENSOR_DISCONNECTED = 0x034
    """Lost communication with the built-in torque sensor."""
    EEPROM_VALIDATION = 0x035
    """The configuration parameters failed validation. Not resettable."""
    SPEED_ANOMALY = 0x036
    """Speed control is abnormal. Not resettable."""
    MOTOR_OVERHEAT_WARNING = 0xE81
    """Motor temperature is above its warning threshold."""
    DRIVE_OVERHEAT_WARNING = 0xE82
    """Drive temperature is above its warning threshold."""
    MOTOR_OVERLOAD_WARNING = 0xE83
    """The motor is overloaded and heading for `MOTOR_OVERLOAD`."""
    DRIVE_OVERLOAD_WARNING = 0xE84
    """The drive is overloaded and heading for `DRIVE_OVERLOAD`."""
    POSITION_DEVIATION_WARNING = 0xE85
    """Position deviation is above its warning range."""
    BRAKE_OVERLOAD_WARNING = 0xE86
    """Brake overload."""
    POSITIVE_OVERTRAVEL_WARNING = 0xE87
    """Position is past `POSITION_LIMIT_POSITIVE`."""
    NEGATIVE_OVERTRAVEL_WARNING = 0xE88
    """Position is past `POSITION_LIMIT_NEGATIVE`."""


class TCHLParam(TelemetryParam):
    """One TCHL motor parameter.

    Register parameters are read and written over the read/write frame. Feedback parameters are decoded from the
    feedback frames the motor sends, and have no register address here.

    Values are kept in the motor's own units: positions in motor encoder counts, speeds scaled so that
    `TCHL_SPEED_FULL_SCALE` is `TCHL_SPEED_FULL_SCALE_RPM` at the motor, and torques in 0.1% of rated torque.
    """
    address = UINT16
    """The register address, or 0 if the value does not come from a register."""
    min_value = INT64
    """The smallest value that may be written (inclusive). Only meaningful for writable registers."""
    max_value = INT64
    """The largest value that may be written (inclusive). Only meaningful for writable registers."""

_TCHL_PARAM = TCHLParam()


TCHL_ENCODER_COUNTS_PER_MOTOR_REV = QuillConstant("TCHL_ENCODER_COUNTS_PER_MOTOR_REV", UINT32, 131072)
"""Position counts per revolution of the motor, before the gearbox. One revolution of the output is this times the
`REDUCTION_RATIO` register."""
TCHL_SPEED_FULL_SCALE = QuillConstant("TCHL_SPEED_FULL_SCALE", INT16, 32767)
"""The speed value that stands for `TCHL_SPEED_FULL_SCALE_RPM`. Also the largest speed that can be commanded."""
TCHL_SPEED_FULL_SCALE_RPM = QuillConstant("TCHL_SPEED_FULL_SCALE_RPM", UINT16, 6000)
"""The motor speed in rpm, before the gearbox, that `TCHL_SPEED_FULL_SCALE` stands for."""
TCHL_TORQUE_LIMIT = QuillConstant("TCHL_TORQUE_LIMIT", INT16, 3000)
"""The largest torque that can be commanded, in 0.1% of rated torque (so 300% of rated torque)."""
TCHL_MIN_CAN_ID = QuillConstant("TCHL_MIN_CAN_ID", UINT8, 1)
"""The smallest CAN ID a TCHL motor can have. 0 is the broadcast address of the control frame."""
TCHL_MAX_CAN_ID = QuillConstant("TCHL_MAX_CAN_ID", UINT8, 127)
"""The largest CAN ID a TCHL motor can have."""
TCHL_SAVE_CONFIG_VALUE = QuillConstant("TCHL_SAVE_CONFIG_VALUE", UINT16, 55)
"""Write this to the `SAVE_CONFIG` register to store the motor's registers so they survive a power cycle."""
TCHL_BRAKE_RELEASE_VALUE = QuillConstant("TCHL_BRAKE_RELEASE_VALUE", UINT16, 128)
"""Write this to the `FORCE_BRAKE_RELEASE` register to release the brake of a disabled motor. Write 0 to engage it."""

_SPEED_UNIT = "Speed units: 32767 is 6000 rpm at the motor."
_TORQUE_UNIT = "In 0.1% of rated torque."
_COUNT_UNIT = "In motor encoder counts."


def _feedback_param(name: str, dtype: int, frame: int, docstring: str) -> QuillConstant:
    """A value decoded from feedback frame `frame`.

    The values of one frame share one `FEEDBACK{frame}_TS` timestamp, written after the frame's values, so a reader
    can tell that values it read together came from the same frame.
    """
    return _TCHL_PARAM(
        param_name=name, address=0, dtype=dtype, min_value=0, max_value=0, max_telemetry_size=LARGE_TELEMETRY_SIZE,
        readable=False, writable=False, _generic_type=int, docstring=docstring, _shared_ts_name=f"FEEDBACK{frame}",
    )


def _register_param(
    name: str, address: int, dtype: int, docstring: str, writable: bool = False, min_value: int = 0, max_value: int = 0,
) -> QuillConstant:
    """A motor register, read on request. `min_value` and `max_value` bound what may be written to it."""
    assert dtype in (DataType.U16, DataType.I16, DataType.U32, DataType.I32), f"{name}: registers are 16 or 32 bits"
    dtype_min, dtype_max = _int_range(dtype)
    assert dtype_min <= min_value <= max_value <= dtype_max, f"{name}: write range does not fit dtype"
    assert writable or (min_value == 0 and max_value == 0), f"{name}: a write range needs a writable register"
    return _TCHL_PARAM(
        param_name=name, address=address, dtype=dtype, min_value=min_value, max_value=max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, readable=True, writable=writable, _generic_type=int,
        docstring=docstring,
    )


# The Teensy keeps one telemetry ring per pcode, timestamps included, and allows 65 per actuator. This list is 64. The
# motor has more registers than fit: the live values that the feedback frames already report, the sync-mode and CAN-FD
# settings, the CAN baud rate, the stop deceleration times, the output encoder and the serial number are left out.
_unfinalized_tchl_params = [
    # Feedback frame 1 (0x480 + id): sent in reply to every position, velocity and torque command, and on request.
    _feedback_param("FB_POSITION", DataType.I32, 1, f"Actual position. {_COUNT_UNIT}"),
    _feedback_param("FB_VELOCITY", DataType.I16, 1, f"Actual speed. {_SPEED_UNIT}"),
    _feedback_param("FB_TORQUE", DataType.I16, 1, f"Actual torque. {_TORQUE_UNIT}"),
    _feedback_param("FB_STATE", DataType.U8, 1, "Whether a warning or fault is active. See `TCHLState`."),
    _feedback_param("FB_ENABLED", DataType.U8, 1, "1 if the motor is enabled, 0 if it is disabled."),
    # Feedback frame 2 (0x500 + id): on request.
    _feedback_param("FB_POSITION_DEMAND", DataType.I32, 2,
                    f"The position the motor is currently demanding of itself. {_COUNT_UNIT}"),
    _feedback_param("FB_VELOCITY_DEMAND", DataType.I16, 2,
                    f"The speed the motor is currently demanding of itself. {_SPEED_UNIT}"),
    _feedback_param("FB_TORQUE_DEMAND", DataType.I16, 2,
                    f"The torque the motor is currently demanding of itself. {_TORQUE_UNIT}"),
    # Feedback frame 3 (0x580 + id): on request.
    _feedback_param("FB_POSITION_DEVIATION", DataType.I32, 3,
                    f"Difference between the demanded and the actual position. {_COUNT_UNIT}"),
    _feedback_param("FB_STATUS_WORD", DataType.U16, 3,
                    "Status word. Bits 2-3 hold a `TCHLState`; see `TCHLStatusFlag` for the other bits."),
    _feedback_param("FB_FAULT_CODE", DataType.U16, 3, "The active fault or warning. See `TCHLFaultCode`."),
    # Fault frame (0x80 + id): sent by the motor on its own when a fault occurs.
    _TCHL_PARAM(
        param_name="FAULT_CODE", address=0, dtype=DataType.U16, min_value=0, max_value=0,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, readable=False, writable=False, _generic_type=int,
        docstring="The fault the motor last announced by itself in a fault frame. See `TCHLFaultCode`. It is not "
                  "cleared when the fault is: use `FB_FAULT_CODE` for the fault that is active now.",
    ),
    # Reply metadata
    _TCHL_PARAM(
        param_name="BUS", address=0, dtype=DataType.U8, min_value=0, max_value=0,
        max_telemetry_size=LARGE_TELEMETRY_SIZE, readable=False, writable=False, _generic_type=int,
        docstring="CAN bus index the motor's latest frame arrived on. Lets the host tell which bus a reply really "
                  "came from.",
    ),
    # Registers
    _register_param("CONTROL_MODE", 0x1A00, DataType.U16,
                    "Control mode. See `TCHLControlMode`. Only the non-synchronous modes can be written.",
                    writable=True, min_value=_TCHL_CONTROL_MODE.enum_values["POSITION"],
                    max_value=_TCHL_CONTROL_MODE.enum_values["ZERO"]),
    _register_param("FAULT_STOP_MODE", 0x1A06, DataType.U16,
                    "How the motor stops on a fault. 0: coast. 1: decelerate to zero speed.",
                    writable=True, min_value=0, max_value=1),
    _register_param("DISABLE_STOP_MODE", 0x1A07, DataType.U16,
                    "How the motor stops when it is disabled. 0: coast. 1: decelerate to zero speed.",
                    writable=True, min_value=0, max_value=1),
    _register_param("FAULT_RESET", 0x1A08, DataType.U16, "Write 1 to clear a resettable fault.",
                    writable=True, min_value=0, max_value=1),
    _register_param("SOFT_RESET", 0x1A09, DataType.U16,
                    "Write 1 to restart the drive. Needed after saving a new `CAN_ID`.",
                    writable=True, min_value=0, max_value=1),
    _register_param("ACCELERATION_TIME", 0x1A11, DataType.U16,
                    "Acceleration time in position and speed mode, in milliseconds.",
                    writable=True, min_value=50, max_value=_U16_MAX),
    _register_param("DECELERATION_TIME", 0x1A12, DataType.U16,
                    "Deceleration time in position and speed mode, in milliseconds.",
                    writable=True, min_value=50, max_value=_U16_MAX),
    _register_param("TORQUE_SPEED_LIMIT", 0x1A17, DataType.I16, "Speed limit in torque mode, in rpm at the motor.",
                    writable=True, min_value=-6000, max_value=6000),
    _register_param("TORQUE_RAMP", 0x1A18, DataType.U32,
                    "How fast the torque changes in torque mode, in 0.1% of rated torque per second.",
                    writable=True, min_value=0, max_value=_U32_MAX),
    _register_param("BUS_VOLTAGE", 0x1A2A, DataType.U32, "Bus voltage in millivolts."),
    _register_param("MOS_TEMPERATURE", 0x1A2C, DataType.U16, "Driver MOSFET temperature in degrees Celsius."),
    _register_param("POSITION_REACHED_WINDOW", 0x1A2E, DataType.U16,
                    "The position counts as reached once the position deviation has been below this many encoder "
                    "counts for `POSITION_REACHED_TIME`.",
                    writable=True, min_value=0, max_value=_U16_MAX),
    _register_param("POSITION_REACHED_TIME", 0x1A2F, DataType.U16,
                    "How long, in milliseconds, the position deviation must stay within `POSITION_REACHED_WINDOW` "
                    "for the position to count as reached.",
                    writable=True, min_value=0, max_value=_U16_MAX),
    _register_param("POSITION_LIMIT_POSITIVE", 0x1A30, DataType.I32,
                    f"Positive position limit. 0 turns the limit off. {_COUNT_UNIT}",
                    writable=True, min_value=_I32_MIN, max_value=_I32_MAX),
    _register_param("POSITION_LIMIT_NEGATIVE", 0x1A32, DataType.I32,
                    f"Negative position limit. 0 turns the limit off. {_COUNT_UNIT}",
                    writable=True, min_value=_I32_MIN, max_value=_I32_MAX),
    _register_param("REDUCTION_RATIO", 0x1A33, DataType.U16,
                    "Gear reduction ratio: motor revolutions per revolution of the output."),
    _register_param("MAX_SPEED", 0x1A34, DataType.I16, f"The largest speed the motor will run at. {_SPEED_UNIT}",
                    writable=True, min_value=0, max_value=TCHL_SPEED_FULL_SCALE.data),
    _register_param("MAX_TORQUE", 0x1A35, DataType.I16, f"The largest torque the motor will apply. {_TORQUE_UNIT}",
                    writable=True, min_value=0, max_value=TCHL_TORQUE_LIMIT.data),
    _register_param("POSITION_DEVIATION_THRESHOLD", 0x1A36, DataType.U32,
                    "A position deviation above this many encoder counts raises the `POSITION_DEVIATION` fault.",
                    writable=True, min_value=0, max_value=_U32_MAX),
    _register_param("CAN_ID", 0x1A3A, DataType.U16,
                    "The motor's CAN ID. A new ID takes effect after it is saved with `SAVE_CONFIG` and the drive "
                    "is restarted with `SOFT_RESET`.",
                    writable=True, min_value=TCHL_MIN_CAN_ID.data, max_value=TCHL_MAX_CAN_ID.data),
    _register_param("SAVE_CONFIG", 0x1A3C, DataType.U16,
                    "Write `TCHL_SAVE_CONFIG_VALUE` to store the registers so they survive a power cycle. The motor "
                    "also accepts 66 here, which restores the factory configuration; the SDK does not send it.",
                    writable=True, min_value=TCHL_SAVE_CONFIG_VALUE.data, max_value=TCHL_SAVE_CONFIG_VALUE.data),
    _register_param("FORCE_BRAKE_RELEASE", 0x1A40, DataType.U16,
                    "Write `TCHL_BRAKE_RELEASE_VALUE` to release the brake of a disabled motor, 0 to engage it. "
                    "Goes back to 0 by itself the next time the motor is enabled and then disabled.",
                    writable=True, min_value=0, max_value=TCHL_BRAKE_RELEASE_VALUE.data),
    _register_param("FIRMWARE_VERSION", 0x1A50, DataType.U32, "Program version of the drive."),
]

_TCHL_ALL_PARAMS, TCHLParamCode, tchl_all_params, TCHL_PARAMETERS_PY_CODE = finalize_params(
    params=_unfinalized_tchl_params,
    timestamp_kwargs={"address": 0, "min_value": 0, "max_value": 0},
    actuator_name="TCHL",
    act_class_prefix="TCHL",
)

# Pcodes are assigned in name order, and two things depend on that order:
#   - The Teensy stamps a parameter that has its own `{NAME}_TS` by writing to the pcode right after the parameter's, so
#     no other parameter's name may sort between the two.
#   - Telemetry reaches the host in pcode order, and a reader of a feedback frame trusts that the frame's values arrive
#     before its shared `FEEDBACK{n}_TS`, so every feedback value must sort before its timestamp.
for _param in _TCHL_ALL_PARAMS:
    if _param.data["is_timestamp_param"]:
        continue
    _name, _pcode, _ts_pcode = _param.data["param_name"], _param.data["pcode"], _param.data["timestamp_pcode"]
    if _param._shared_ts_name is None:  # type: ignore
        assert _ts_pcode == _pcode + 1, f"{_name}: another parameter's name sorts between it and its timestamp"
    else:
        assert _pcode < _ts_pcode, f"{_name}: sorts after the timestamp it shares"

# C enum members are prefixed (TCHL_PARAM_CODE_*), so insert that prefix here.
TCHL_ADDRESS_TO_PCODE_SWITCH_C_MACRO = QuillMacro(
    name="TCHL_ADDRESS_TO_PCODE_SWITCH",
    language=Language.C,
    definition="\n".join(
        f"case 0x{param.data['address']:04X}: return TCHL_PARAM_CODE_{param.data['param_name']};"
        for param in _TCHL_ALL_PARAMS if not param.data["is_timestamp_param"] and param.data["address"] != 0
    ),
)
"""Fill switch statement with TCHL register address to pcode map."""


class TCHLVersion(QuillEnum):
    """A TCHL joint module model. The name is the model: reducer size, then reduction ratio.

    Adding a model means a new member here and one more entry in `tchl_reduction_ratio`, in the same order. The motor
    reports its own ratio in the `REDUCTION_RATIO` register, and `TCHLMotor` checks the two agree.
    """
    _DATA_TYPE = UINT8
    TCHL_17_101 = 0
    """Size-17 harmonic reducer, reduction ratio 101."""

_TCHL_VERSION = TCHLVersion()


_TCHL_REDUCTION_RATIOS = [101]
"""Gear reduction of each `TCHLVersion`, in enum order: motor revolutions per revolution of the output."""
assert len(_TCHL_REDUCTION_RATIOS) == _TCHL_VERSION.num_enum_members, "one reduction ratio per TCHL version"
tchl_reduction_ratio = QuillArray("ratio", UINT16, _TCHL_VERSION.num_enum_members)(
    _TCHL_REDUCTION_RATIOS, name="tchl_reduction_ratio",
)
"""Gear reduction of each `TCHLVersion`: motor revolutions per revolution of the output."""


class TCHLMotorConfig(QuillStruct):
    """The config for a TCHL motor: which model it is, and the safety limits the firmware enforces on every command."""
    version = _TCHL_VERSION
    """Which `TCHLVersion` this motor is."""
    max_speed = INT16
    """Largest speed, in either direction, the firmware will command. Speed units: 32767 is 6000 rpm at the motor."""
    max_torque = INT16
    """Largest torque, in either direction, the firmware will command. In 0.1% of rated torque."""


class TCHLMotorInitPayload(QuillStruct):
    actuator_id = UINT8
    """The actuator ID to initialize. Same as the motor's CAN ID."""
    allow_reinit = BOOL
    """Whether to allow re-initialization of the motor."""
    config = TCHLMotorConfig()
    """Motor configuration."""
    telem_inds = QuillArray("telem_inds", UINT16, TCHLParamCode.num_enum_members)
    """Host telemetry indices for each pcode."""
    max_telemetry_size = UINT16
    """Cap on each parameter telemetry ring. Allocated depth is min(param.max_telemetry_size, this)."""


class TCHLReadParamPayload(QuillStruct):
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    pcode = UINT8
    """The parameter code to read. Must be a register param."""


class TCHLWriteParamPayload(QuillStruct):
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    pcode = UINT8
    """The parameter code to write. Must be a writable register param."""
    value = INT64
    """The value to write. Must be within the param's `min_value` and `max_value`."""


class TCHLSetControlWordPayload(QuillStruct):
    """Payload for the control frame. The motor takes the whole control word at once, so every bit is always sent."""
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    enable = BOOL
    """Enable the motor (control word bit 0)."""
    pause = BOOL
    """Pause the motor (control word bit 1)."""
    emergency_stop = BOOL
    """Emergency stop the motor (control word bit 2)."""


class TCHLPositionControlPayload(QuillStruct):
    """Payload for a position command (instruction frame 2). The motor must be in position mode."""
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    position = INT32
    """Target position in motor encoder counts."""
    speed = INT16
    """Speed to move at. Speed units: 32767 is 6000 rpm at the motor. Must be within [0, config.max_speed]."""
    relative = BOOL
    """If True, `position` is relative to the current target. Otherwise it is absolute."""


class TCHLVelocityControlPayload(QuillStruct):
    """Payload for a velocity command (instruction frame 3). The motor must be in speed mode."""
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    speed = INT16
    """Target speed. Speed units: 32767 is 6000 rpm at the motor. Must be within +/- config.max_speed."""


class TCHLTorqueControlPayload(QuillStruct):
    """Payload for a torque command (instruction frame 4). The motor must be in torque mode."""
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    torque = INT16
    """Target torque in 0.1% of rated torque. Must be within +/- config.max_torque."""


class TCHLRequestFeedbackPayload(QuillStruct):
    """Payload for asking the motor to send one feedback frame (instruction frame 5)."""
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    frame = UINT8
    """Which feedback frame to send. See `TCHLFeedbackFrame`."""
