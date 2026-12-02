from quill import (
    BOOL, FLOAT32, UINT8, UINT16, UINT32, Language, QuillArray, QuillConstant, QuillEnum, QuillMacro, QuillStruct,
)

from .data_type import DataType
from .telemetry_param import LARGE_TELEMETRY_SIZE, SMALL_TELEMETRY_SIZE, TelemetryParam, finalize_params


class DamiaoStatus(QuillEnum):
    """Damiao status codes reported in the feedback frame."""
    _DATA_TYPE = UINT8
    DISABLED = 0x0
    """Motor is disabled."""
    ENABLED = 0x1
    """Motor is enabled and has no fault."""
    OVER_VOLTAGE = 0x8
    """Supply over voltage."""
    UNDER_VOLTAGE = 0x9
    """Supply under voltage."""
    OVER_CURRENT = 0xA
    """Over current."""
    MOS_OVER_TEMPERATURE = 0xB
    """Driver MOSFET over temperature."""
    ROTOR_OVER_TEMPERATURE = 0xC
    """Rotor over temperature."""
    LOSS_OF_COMMUNICATION = 0xD
    """No command arrived within the `TIMEOUT` watchdog. Must be cleared before re-enabling."""
    OVERLOAD = 0xE
    """Overload."""


class DamiaoControlMode(QuillEnum):
    """Damiao control modes (`CTRL_MODE` register)."""
    _DATA_TYPE = UINT8
    MIT = 1
    """MIT mode: position, velocity, kp, kd and feedforward torque in one frame. The only mode the SDK uses."""
    POSITION_VELOCITY = 2
    """Position-velocity mode."""
    VELOCITY = 3
    """Velocity mode."""
    TORQUE_POSITION = 4
    """Torque-position mode."""


class DamiaoParam(TelemetryParam):
    """One Damiao motor parameter.

    Feedback values are decoded from the 8-byte frame the motor sends in reply to every command. Registers are read
    with a request to CAN ID 0x7FF.
    """
    register_id = UINT8
    """The register ID to read via CAN ID 0x7FF, or 0 if the value does not come from a register."""

_DM_PARAM = DamiaoParam()


DAMIAO_REGISTER_CAN_ID = QuillConstant("DAMIAO_REGISTER_CAN_ID", UINT16, 0x7FF)
"""CAN ID for register read/write/save requests to any Damiao motor."""
DAMIAO_MASTER_ID_OFFSET = QuillConstant("DAMIAO_MASTER_ID_OFFSET", UINT8, 0x10)
"""A Damiao motor must reply on (ESC_ID + this offset), i.e. its `MASTER_ID` register must be set to that. The firmware
routes replies by this rule. Same as I2RT's `ReceiveMode.p16`."""
DAMIAO_KP_MAX = QuillConstant("DAMIAO_KP_MAX", FLOAT32, 500.0)
"""Upper end of the MIT-mode kp encoding range. Fixed by the protocol, not a register."""
DAMIAO_KD_MAX = QuillConstant("DAMIAO_KD_MAX", FLOAT32, 5.0)
"""Upper end of the MIT-mode kd encoding range. Fixed by the protocol, not a register."""


def _feedback_param(name: str, dtype: int, docstring: str) -> QuillConstant:
    """A value decoded from every feedback frame.

    All feedback values share one `FEEDBACK_TS` timestamp, written after the frame's values, so a reader can tell that
    values it read together came from the same frame.
    """
    return _DM_PARAM(
        param_name=name, register_id=0, dtype=dtype, max_telemetry_size=LARGE_TELEMETRY_SIZE,
        readable=False, writable=False, _generic_type=float if dtype == DataType.F32 else int, docstring=docstring,
        _shared_ts_name="FEEDBACK",
    )


def _register_param(name: str, register_id: int, dtype: int, docstring: str, writable: bool = False) -> QuillConstant:
    """A motor register, read on request. Only the ids are writable, for changing a motor's CAN id."""
    return _DM_PARAM(
        param_name=name, register_id=register_id, dtype=dtype, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        readable=True, writable=writable, _generic_type=float if dtype == DataType.F32 else int, docstring=docstring,
    )


_unfinalized_damiao_params = [
    # Feedback frame values
    _feedback_param("FB_STATUS", DataType.U8,
                    "Motor status/error code from the high nibble of feedback byte 0. See `DamiaoStatus`."),
    _feedback_param("FB_POSITION", DataType.F32, "Output position in radians."),
    _feedback_param("FB_VELOCITY", DataType.F32, "Output velocity in radians per second."),
    _feedback_param("FB_TORQUE", DataType.F32, "Output torque in Nm."),
    _feedback_param("FB_TEMPERATURE_MOS", DataType.U8, "Driver MOSFET temperature in degrees Celsius."),
    _feedback_param("FB_TEMPERATURE_ROTOR", DataType.U8, "Rotor temperature in degrees Celsius."),
    # Registers
    _register_param("MASTER_ID", 7, DataType.U32, "CAN ID the motor sends its replies on. Must be ESC_ID + DAMIAO_MASTER_ID_OFFSET.",
                    writable=True),
    _register_param("ESC_ID", 8, DataType.U32, "CAN ID the motor listens on.", writable=True),
    _register_param("TIMEOUT", 9, DataType.U32,
                    "Communication watchdog in units of 50us. The motor disables itself if no command arrives in "
                    "time. 0 = off."),
    _register_param("CTRL_MODE", 10, DataType.U32, "Control mode. See `DamiaoControlMode`."),
    _register_param("SW_VERSION", 14, DataType.U32, "Firmware version."),
    _register_param("PMAX", 21, DataType.F32,
                    "Position scaling range in radians. Commands and feedback encode position within [-PMAX, PMAX]."),
    _register_param("VMAX", 22, DataType.F32,
                    "Velocity scaling range in rad/s. Commands and feedback encode velocity within [-VMAX, VMAX]."),
    _register_param("TMAX", 23, DataType.F32,
                    "Torque scaling range in Nm. Commands and feedback encode torque within [-TMAX, TMAX]."),
    # Reply metadata
    _DM_PARAM(
        param_name="BUS", register_id=0, dtype=DataType.U8, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        readable=False, writable=False, _generic_type=int,
        docstring="CAN bus index the motor's latest reply arrived on. Lets the host tell which bus a reply really "
                  "came from.",
    ),
]

_DM_ALL_PARAMS, DamiaoParamCode, damiao_all_params, DAMIAO_PARAMETERS_PY_CODE = finalize_params(
    params=_unfinalized_damiao_params,
    timestamp_kwargs={"register_id": 0},
    actuator_name="Damiao",
    act_class_prefix="Damiao",
)

DAMIAO_REGISTER_TO_PCODE_SWITCH_C_MACRO = QuillMacro(
    name="DAMIAO_REGISTER_TO_PCODE_SWITCH",
    language=Language.C,
    definition="\n".join(
        f"case {param.data['register_id']}: return DAMIAO_PARAM_CODE_{param.data['param_name']};"
        for param in _DM_ALL_PARAMS if not param.data["is_timestamp_param"] and param.data["register_id"] != 0
    ),
)
"""Fill switch statement with Damiao register ID to pcode map."""


class DamiaoMotorConfig(QuillStruct):
    """The config for a Damiao motor.

    `pmax`, `vmax` and `tmax` are the motor's own scaling registers. They start at 0 (unknown) and are filled in by the
    firmware when the register replies arrive. They are kept separate from the safety limits on purpose: using a safety
    limit as the encoding range scales every command and reading by the wrong factor.
    """
    pmax = FLOAT32
    """Position scaling range (rad), learned from the PMAX register. 0 until read."""
    vmax = FLOAT32
    """Velocity scaling range (rad/s), learned from the VMAX register. 0 until read."""
    tmax = FLOAT32
    """Torque scaling range (Nm), learned from the TMAX register. 0 until read."""
    max_torque = FLOAT32
    """Safety limit: largest absolute torque the firmware will command (Nm)."""
    max_kp = FLOAT32
    """Safety limit: largest kp the firmware will command."""
    max_kd = FLOAT32
    """Safety limit: largest kd the firmware will command."""


class DamiaoMotorInitPayload(QuillStruct):
    actuator_id = UINT8
    """The actuator ID to initialize. Same as the motor's CAN ID."""
    allow_reinit = BOOL
    """Whether to allow re-initialization of the motor."""
    config = DamiaoMotorConfig()
    """Motor configuration."""
    telem_inds = QuillArray("telem_inds", UINT16, DamiaoParamCode.num_enum_members)
    """Host telemetry indices for each pcode."""
    max_telemetry_size = UINT16
    """Cap on each parameter telemetry ring. Allocated depth is min(param.max_telemetry_size, this)."""


class DamiaoCommandPayload(QuillStruct):
    """Payload for the commands that only need to address a motor: enable, disable, clear error, save zero."""
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""


class DamiaoMITControlPayload(QuillStruct):
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    position = FLOAT32
    """Target position (rad)."""
    velocity = FLOAT32
    """Target velocity (rad/s)."""
    kp = FLOAT32
    """Position gain."""
    kd = FLOAT32
    """Velocity gain."""
    torque = FLOAT32
    """Feedforward torque (Nm)."""
    clamp = BOOL
    """If True, clamp out-of-range values to the safety limits. Otherwise reject the command."""


class DamiaoReadParamPayload(QuillStruct):
    actuator_id = UINT8
    """The actuator ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    pcode = UINT8
    """The parameter code to read. Must be a register param."""


class DamiaoWriteParamPayload(QuillStruct):
    actuator_id = UINT8
    """The actuator ID, which is the motor's current CAN ID."""
    can_bus = UINT8
    """The CAN bus to send on."""
    pcode = UINT8
    """The parameter code to write. Must be a writable register param."""
    value = UINT32
    """The register's 4 bytes, sent little-endian. A float register's value is its IEEE-754 bit pattern."""
