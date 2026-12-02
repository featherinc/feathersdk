from quill import (
    BOOL, FLOAT32, INT8, INT16, INT64, UINT8, UINT16, UINT32, Language, QuillArray, QuillConstant, QuillEnum, 
    QuillMacro, QuillStruct,
)
from typing import Any

from .data_type import DataType, quill_dtype
from .telemetry_param import SMALL_TELEMETRY_SIZE, LARGE_TELEMETRY_SIZE, TelemetryParam, finalize_params

_U16 = quill_dtype(DataType.U16)
_U32 = quill_dtype(DataType.U32)
_I32 = quill_dtype(DataType.I32)


_CONTROL_WORD_DOC = """Used to send setup/control commands to the motor via bit flags.

    ::

        Bits  | Name           | Description
        ------|----------------|------------
        15:11 | Op-specific    | Depends on the operation mode. See below.
        10    | Reserved       | Unused
        9     | Op-specific    | Depends on the operation mode. See below.
        8     | Halt           | Enable halt
        7     | Fault Reset    | Change from 0 to 1 to reset internal fault registers
        6:4   | Op-specific    | Depends on the operation mode. See below.
        3     | Enable Op      | Enable operation mode
        2     | Quick Stop     | Enable quick stop mode
        1     | Enable Voltage | Enable voltage to the motor
        0     | Switch On      | Enable the power stage switch

    Operation-specific bits:

    - Position (PP) Mode:
      * 15-9, 5: Unused
      * 6: 0 = absolute position mode, 1 = relative position mode
      * 4: Set new target position. On rising edge, new target position/profile parameters are applied.

    - Homing Mode:
      * 15-9, 6-5: Unused
      * 4: 0 = no homing, 1 = homing enabled
"""

_STATUS_WORD_DOC = """Shows current state of the motor.

    ::

        Bits  | Name                  | Description
        ------|-----------------------|------------
        15:12 | Op-specific           | Depends on the operation mode. See below.
        11    | Internal Limit Active | 1 if in position mode and the position limit is reached
        10    | Op-specific           | Depends on the operation mode. See below.
        9     | Remote                | If set, parameters may be modified by communication
        8     | Op-specific           | Depends on the operation mode. See below.
        7     | Warning               | If set, a warning condition is present
        6     | Switch On Disabled    | If set, the driver is in the switch on disabled state
        5     | Quick Stop            | 1 = quick stop is able to perform, 0 = quick stop is active
        4     | Voltage Enabled       | Always set to 1
        3     | Fault                 | If a fault occurs, this bit is set
        2     | Operation Enabled     | Whether the current operation mode is active/enabled
        1     | Switch On             | If set, the driver is in the switch on state
        0     | Ready to Switch On    | If set, the driver is ready to switch on

    Operation-specific bits:

    - Position (PP) Mode:
      * 15-14, 8: Unused
      * 13: 1 = a new set point is allowed, 0 = previous set point is still in progress
      * 12: following error - 1 if position following error is too large
      * 10: target reached - 1 if the target position has been reached

    - Homing Mode:
      * 15-14, 8: Unused
      * 13: homing error - 1 if homing error is present, 0 if no error
      * 12: homing complete - 1 if homing is complete, 0 if not complete
      * 10: target reached - 1 if the set point is reached
"""


class EZMotionControlMode(QuillEnum):
    """EZMotion motor control modes."""
    _DATA_TYPE = INT8
    AUTO_TUNING = -4
    """Auto-tuning mode."""
    INL_CALIBRATION = -3
    """INL calibration mode."""
    ROTOR_ALIGNMENT = -2
    """Rotor alignment mode."""
    POSITION = 1
    """Position (PP) mode."""
    VELOCITY = 3
    """Velocity mode."""
    TORQUE = 4
    """Torque mode."""
    HOMING = 6
    """Homing mode."""
    CSP = 8
    """Cyclic synchronous position mode."""
    CSV = 9
    """Cyclic synchronous velocity mode."""
    CST = 10
    """Cyclic synchronous torque mode."""

_EZ_CONTROL_MODE = EZMotionControlMode()


class EZMotionHomingMethod(QuillEnum):
    """EZMotion homing methods."""
    _DATA_TYPE = INT8
    TORQUE_UP = -3
    """Home using max torque in the positive direction."""
    TORQUE_DOWN = -2
    """Home using max torque in the negative direction."""
    RESERVED = -1
    """Reserved / unused homing method."""
    NO_HOMING = 0
    """No homing."""
    INDEX_PULSE_EARLIER = 33
    """Home on index pulse (earlier edge)."""
    INDEX_PULSE_LATER = 34
    """Home on index pulse (later edge)."""

_EZ_HOMING_METHOD = EZMotionHomingMethod()


class EZMotionHaltOption(QuillEnum):
    """EZMotion halt option codes (0x605D): how the motor stops when the control word's halt bit is set."""
    _DATA_TYPE = INT16
    SLOW_DOWN_RAMP = 1
    """Slow down on the profile deceleration (0x6084) and stay in Operation Enabled."""
    QUICK_STOP_RAMP = 2
    """Slow down on the quick stop deceleration (0x6085) and stay in Operation Enabled."""
    CURRENT_LIMIT = 3
    """Slow down on the current limit and stay in Operation Enabled."""
    VOLTAGE_LIMIT = 4
    """Slow down on the voltage limit and stay in Operation Enabled."""

_EZ_HALT_OPTION = EZMotionHaltOption()


class EZMotionParam(TelemetryParam):
    """CANopen SDO parameter metadata for EZMotion motors."""
    default_value = INT64
    """The default value of the parameter."""
    min_value = INT64
    """The minimum allowed value (inclusive)."""
    max_value = INT64
    """The maximum allowed value (inclusive)."""
    param_id = UINT16
    """The CANopen object dictionary index."""
    subindex = UINT8
    """The CANopen object dictionary subindex."""

_EZ_PARAM = EZMotionParam()


EZ_MOTION_ENCODER_COUNTS_PER_ROTATION = QuillConstant(
    "EZ_MOTION_ENCODER_COUNTS_PER_ROTATION", UINT32, 65536,
)
"""The number of encoder counts per rotation of the motor."""
EZ_MOTION_STRPARAM_VALUE = QuillConstant(
    "EZ_MOTION_STRPARAM_VALUE", UINT32, 0x65766173,
)
"""Write this value to the store_parameters object to persist admin param changes."""
EZ_MOTION_UPDATE_PARAMS_VALUE = QuillConstant(
    "EZ_MOTION_UPDATE_PARAMS_VALUE", UINT32, 0xAA5555AA,
)
"""Write this value to 0x200D to apply newly written control parameters without storing them."""
EZ_MOTION_MAX_TEMPERATURE = FLOAT32(50.0, name="EZ_MOTION_MAX_TEMPERATURE")
"""Maximum operating temperature of an EZMotion motor, in degrees Celsius."""


# Real EZMotion params. Timestamp companions and pcodes are created by finalize_params.
_unfinalized_ez_params = [
    _EZ_PARAM(
        param_name="CONTROL_WORD", param_id=0x6040, subindex=0x00, readable=True, writable=True,
        dtype=DataType.U16, default_value=0, min_value=_U16.min_value, max_value=_U16.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int, docstring=_CONTROL_WORD_DOC,
    ),
    _EZ_PARAM(
        param_name="STATUS_WORD", param_id=0x6041, subindex=0x00, readable=True, writable=False,
        dtype=DataType.U16, default_value=0, min_value=_U16.min_value, max_value=_U16.max_value,
        max_telemetry_size=LARGE_TELEMETRY_SIZE, _generic_type=int, docstring=_STATUS_WORD_DOC,
    ),
    _EZ_PARAM(
        param_name="OPERATION_MODE", param_id=0x6060, subindex=0x00, readable=True, writable=True,
        dtype=DataType.I8,
        default_value=0,
        min_value=_EZ_CONTROL_MODE.min_enum_member,
        max_value=_EZ_CONTROL_MODE.max_enum_member,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="The current operation mode of the motor.",
    ),
    _EZ_PARAM(
        param_name="POSITION", param_id=0x6064, subindex=0x00, readable=True, writable=False,
        dtype=DataType.I32, default_value=0, min_value=_I32.min_value, max_value=_I32.max_value,
        max_telemetry_size=LARGE_TELEMETRY_SIZE, _generic_type=int,
        docstring="The current position of the motor in encoder counts.",
    ),
    _EZ_PARAM(
        param_name="TARGET_POSITION", param_id=0x607A, subindex=0x00, readable=True, writable=True,
        dtype=DataType.I32, default_value=0, min_value=_I32.min_value, max_value=_I32.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="The target position of the motor in encoder counts.",
    ),
    _EZ_PARAM(
        param_name="MIN_POSITION_LIMIT", param_id=0x607D, subindex=0x01, readable=True, writable=True,
        dtype=DataType.I32, default_value=_I32.min_value, min_value=_I32.min_value, max_value=_I32.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="The minimum position limit of the motor in encoder counts.",
    ),
    _EZ_PARAM(
        param_name="MAX_POSITION_LIMIT", param_id=0x607D, subindex=0x02, readable=True, writable=True,
        dtype=DataType.I32, default_value=_I32.max_value, min_value=_I32.min_value, max_value=_I32.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="The maximum position limit of the motor in encoder counts.",
    ),
    _EZ_PARAM(
        param_name="PROFILE_VELOCITY", param_id=0x6081, subindex=0x00, readable=True, writable=True,
        dtype=DataType.U32, default_value=655360, min_value=_U32.min_value, max_value=_U32.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="The target velocity of the motor in encoder counts per second.",
    ),
    _EZ_PARAM(
        param_name="PROFILE_ACCELERATION", param_id=0x6083, subindex=0x00, readable=True, writable=True,
        dtype=DataType.U32, default_value=3276800, min_value=_U32.min_value, max_value=_U32.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="The target acceleration of the motor in encoder counts per second squared.",
    ),
    _EZ_PARAM(
        param_name="PROFILE_DECELERATION", param_id=0x6084, subindex=0x00, readable=True, writable=True,
        dtype=DataType.U32, default_value=3276800, min_value=_U32.min_value, max_value=_U32.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="The target deceleration of the motor in encoder counts per second squared.",
    ),
    _EZ_PARAM(
        param_name="HOMING_TORQUE", param_id=0x2070, subindex=0x01, readable=True, writable=True,
        dtype=DataType.U16, default_value=500, min_value=_U16.min_value, max_value=_U16.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="The torque to trigger homing detection in per-mil of rated torque.",
    ),
    _EZ_PARAM(
        param_name="HOMING_OFFSET", param_id=0x607C, subindex=0x00, readable=True, writable=True,
        dtype=DataType.I32, default_value=0, min_value=_I32.min_value, max_value=_I32.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="After finding homing position, move this many encoder counts away to set zero position.",
    ),
    _EZ_PARAM(
        param_name="HOMING_METHOD", param_id=0x6098, subindex=0x00, readable=True, writable=True,
        dtype=DataType.I8,
        default_value=_EZ_HOMING_METHOD.enum_values["NO_HOMING"],
        min_value=_EZ_HOMING_METHOD.min_enum_member,
        max_value=_EZ_HOMING_METHOD.max_enum_member,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="The method to use for homing.",
    ),
    _EZ_PARAM(
        param_name="HOMING_SPEED_OTHER", param_id=0x6099, subindex=0x01, readable=True, writable=True,
        dtype=DataType.U32, default_value=655360, min_value=_U32.min_value, max_value=_U32.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="Speed used during homing outside of zero-position detection (e.g. switch homing).",
    ),
    _EZ_PARAM(
        param_name="HOMING_SPEED_ZERO", param_id=0x6099, subindex=0x02, readable=True, writable=True,
        dtype=DataType.U32, default_value=65536, min_value=_U32.min_value, max_value=_U32.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="Speed used for homing when detecting the zero position (e.g. torque homing).",
    ),
    _EZ_PARAM(
        param_name="HOMING_ACCELERATION", param_id=0x609A, subindex=0x00, readable=True, writable=True,
        dtype=DataType.U32, default_value=0, min_value=_U32.min_value, max_value=_U32.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="The acceleration to use for homing.",
    ),
    _EZ_PARAM(
        param_name="ERROR_STATUS", param_id=0x200B, subindex=0x0B, readable=True, writable=False,
        dtype=DataType.U16, default_value=0, min_value=_U16.min_value, max_value=_U16.max_value,
        max_telemetry_size=LARGE_TELEMETRY_SIZE, _generic_type=int,
        docstring="Current error status of the motor.",
    ),
    _EZ_PARAM(
        param_name="VELOCITY", param_id=0x606C, subindex=0x00, readable=True, writable=False,
        dtype=DataType.I32, default_value=0, min_value=_I32.min_value, max_value=_I32.max_value,
        max_telemetry_size=LARGE_TELEMETRY_SIZE, _generic_type=int,
        docstring="The current velocity of the motor in encoder counts per second.",
    ),
    _EZ_PARAM(
        param_name="TORQUE", param_id=0x6077, subindex=0x00, readable=True, writable=False,
        dtype=DataType.I16, default_value=0, min_value=-3000, max_value=3000,
        max_telemetry_size=LARGE_TELEMETRY_SIZE, _generic_type=int,
        docstring="The current torque of the motor in per-mil of rated torque.",
    ),
    _EZ_PARAM(
        param_name="CURRENT", param_id=0x6078, subindex=0x00, readable=True, writable=False, _generic_type=int,
        dtype=DataType.I16, default_value=0, min_value=-3000, max_value=3000, max_telemetry_size=LARGE_TELEMETRY_SIZE,
        docstring="The current of the motor in per-mil of rated current.",
    ),
    _EZ_PARAM(
        param_name="TEMPERATURE", param_id=0x2040, subindex=0x00, readable=True, writable=False, _generic_type=int,
        dtype=DataType.I16, default_value=0, min_value=-40, max_value=125, max_telemetry_size=LARGE_TELEMETRY_SIZE,
        docstring="The temperature of the motor in degrees Celsius.",
    ),
    _EZ_PARAM(
        param_name="FIRMWARE_VERSION", param_id=0x2000, subindex=0x04, readable=True, writable=False,
        dtype=DataType.U16, default_value=0, min_value=_U16.min_value, max_value=_U16.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="Firmware version of the motor controller.",
    ),
    _EZ_PARAM(
        param_name="ENCODER_PART_NUMBER", param_id=0x2000, subindex=0x03, readable=True, writable=False,
        dtype=DataType.U16, default_value=0, min_value=_U16.min_value, max_value=_U16.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="Encoder part number of the motor.",
    ),
    _EZ_PARAM(
        param_name="SERIAL_NUMBER", param_id=0x1018, subindex=0x04, readable=True, writable=False,
        dtype=DataType.U32, default_value=0, min_value=_U32.min_value, max_value=_U32.max_value,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="Unique serial number of the motor.",
    ),
    _EZ_PARAM(
        param_name="HALT_OPTION_CODE", param_id=0x605D, subindex=0x00, readable=True, writable=True, dtype=DataType.I16,
        default_value=_EZ_HALT_OPTION.enum_values["SLOW_DOWN_RAMP"], min_value=_EZ_HALT_OPTION.min_enum_member,
        max_value=_EZ_HALT_OPTION.max_enum_member, max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="Which ramp the control word's halt bit (bit 8) slows the motor down on. See `EZMotionHaltOption`.",
    ),
    _EZ_PARAM(
        param_name="BRAKE_ENABLE", param_id=0x2108, subindex=0x01, readable=True, writable=True,
        dtype=DataType.U8, default_value=0, min_value=0, max_value=1,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="Whether a disable engages the brake before turning off the motor. 0 turns the motor off immediately.",
    ),
    _EZ_PARAM(
        param_name="BRAKE_OFF_SPEED", param_id=0x2108, subindex=0x02, readable=True, writable=True,
        dtype=DataType.U16, default_value=30, min_value=0, max_value=1000,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="Motor speed in rpm below which the brake engages after a disable during motion or an error.",
    ),
    _EZ_PARAM(
        param_name="BRAKE_OFF_DELAY", param_id=0x2108, subindex=0x03, readable=True, writable=True,
        dtype=DataType.U16, default_value=1000, min_value=1, max_value=65535,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="Milliseconds after a disable during motion or an error before the brake engages at any speed.",
    ),
    _EZ_PARAM(
        param_name="BRAKE_STOP_DELAY", param_id=0x2108, subindex=0x04, readable=True, writable=True,
        dtype=DataType.U16, default_value=1, min_value=1, max_value=65535,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring="Milliseconds the motor stays on after the brake engages on a disable, when `BRAKE_ENABLE` is 1.",
    ),
    _EZ_PARAM(
        param_name="UPDATE_CONTROL_PARAMETERS", param_id=0x200D, subindex=0x00, readable=False, writable=True,
        dtype=DataType.U32, default_value=EZ_MOTION_UPDATE_PARAMS_VALUE.data,
        min_value=EZ_MOTION_UPDATE_PARAMS_VALUE.data, max_value=EZ_MOTION_UPDATE_PARAMS_VALUE.data,
        max_telemetry_size=SMALL_TELEMETRY_SIZE, _generic_type=int,
        docstring=(
            "Write `EZ_MOTION_UPDATE_PARAMS_VALUE` to apply newly written control parameters, such as the brake "
            "parameters. Writes to most parameters read back immediately but have no effect until this is written."
        ),
    ),
]

_EZ_ALL_PARAMS_DATA, EZMotionParamCode, ezmotion_all_params, EZ_PARAMETERS_PY_CODE = finalize_params(
    params=_unfinalized_ez_params,
    timestamp_kwargs={"param_id": 0, "subindex": 0, "default_value": 0, "min_value": 0, "max_value": 0,},
    actuator_name="EZMotion",
    act_class_prefix="EZMotion",
)

# Create a switch-statement macro for converting ezmotion param id to correct pcode.
# C enum members are prefixed (EZ_MOTION_PARAM_CODE_*), so insert that prefix here.
EZMOTION_ID_TO_PCODE_SWITCH_C_MACRO = QuillMacro(
    name="EZMOTION_ID_TO_PCODE_SWITCH",
    language=Language.C,
    definition="\n".join(
        f"case (0x{param.data['param_id']:04X} << 8) | 0x{param.data['subindex']:02X}: "
        f"return EZ_MOTION_PARAM_CODE_{param.data['param_name']};"
        for param in _EZ_ALL_PARAMS_DATA if not param.data["is_timestamp_param"]
    ),
)
"""Fill switch statement with EZMotion param ID | subindex map to pcode."""


def _internal_param(const_name: str, **kwargs: Any) -> QuillConstant:
    """A parameter that is not part of the public pcode enum."""
    param = _EZ_PARAM(_generic_type=int, **kwargs)
    param.name = const_name
    num = EZMotionParamCode.num_enum_members
    param.data["pcode"] = num
    param.data["timestamp_pcode"] = num
    return param


# Extra internal parameters that are not exposed to the user.
EZParamStoreParameters = _internal_param(
    "EZParamStoreParameters",
    param_name="STORE_PARAMETERS", param_id=0x200D, subindex=0x00, readable=False, writable=True,
    dtype=DataType.U32,
    default_value=EZ_MOTION_STRPARAM_VALUE.data,
    min_value=EZ_MOTION_STRPARAM_VALUE.data,
    max_value=EZ_MOTION_STRPARAM_VALUE.data,
    max_telemetry_size=0,
    docstring="Store the parameters of the motor. For internal use only.",
)
EZParamNodeId = _internal_param(
    "EZParamNodeId",
    param_name="NODE_ID", param_id=0x2101, subindex=0x00, readable=False, writable=True,
    dtype=DataType.U8, default_value=2, min_value=1, max_value=127,
    max_telemetry_size=0,
    docstring="Set the node ID of the motor. For internal use only.",
)
EZParamVoltageUpperLimit = _internal_param(
    "EZParamVoltageUpperLimit",
    param_name="VOLTAGE_UPPER_LIMIT", param_id=0x200B, subindex=0x09, readable=False, writable=True,
    dtype=DataType.U16, default_value=0, min_value=18, max_value=72,
    max_telemetry_size=0,
)
EZParamVoltageLowerLimit = _internal_param(
    "EZParamVoltageLowerLimit",
    param_name="VOLTAGE_LOWER_LIMIT", param_id=0x200B, subindex=0x0A, readable=False, writable=True,
    dtype=DataType.U16, default_value=0, min_value=18, max_value=72,
    max_telemetry_size=0,
)


class EZMotionMotorConfig(QuillStruct):
    """The config for the EZMotion motor."""
    _unused = UINT8
    """Placeholder until motor-specific config fields are needed."""


class EZMotionMotorInitPayload(QuillStruct):
    actuator_id = UINT8
    """The actuator ID to initialize."""
    allow_reinit = BOOL
    """Whether to allow re-initialization of the motor."""
    config = EZMotionMotorConfig()
    """Motor configuration."""
    telem_inds = QuillArray("telem_inds", UINT16, EZMotionParamCode.num_enum_members)
    """Host telemetry indices for each pcode."""
    max_telemetry_size = UINT16
    """Cap on each parameter telemetry ring. Allocated depth is min(param.max_telemetry_size, this)."""


class EZMotionSetControlWordPayload(QuillStruct):
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    enable_operation = BOOL
    """Enable operation mode (control word bit 3)."""
    quick_stop = BOOL
    """Enable quick stop mode (control word bit 2)."""
    fault_reset = BOOL
    """Reset faults (control word bit 7)."""
    switch_on = BOOL
    """Switch on the power stage (control word bit 0)."""
    disable_power = BOOL
    """Disable motor power (control word bits 1:0)."""
    transition_position = BOOL
    """Begin transitioning to a new target position (control word bit 4)."""
    halt = BOOL
    """Halt the motor on the ramp selected by `HALT_OPTION_CODE` (control word bit 8)."""


class EZMotionReadParamPayload(QuillStruct):
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    pcode = UINT8
    """The parameter code to read."""


class EZMotionWriteParamPayload(QuillStruct):
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    pcode = UINT8
    """The parameter code to write."""
    value = INT64
    """The value to write."""


class EZMotionSetAdminParamsPayload(QuillStruct):
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    node_id = UINT8
    """The new CANopen node ID."""
    voltage_upper_limit = UINT16
    """Upper voltage limit in volts."""
    voltage_lower_limit = UINT16
    """Lower voltage limit in volts."""
