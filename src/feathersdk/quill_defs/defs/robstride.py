import math
from typing import List, TypeVar
from quill import BOOL, FLOAT32, INT8, UINT8, UINT16, UINT32, UINT64, QuillArray, QuillConstant, QuillEnum, QuillStruct
from .data_type import DataType
from .telemetry_param import TelemetryParam, SMALL_TELEMETRY_SIZE, LARGE_TELEMETRY_SIZE, NAN, INF, NINF, finalize_params


T = TypeVar("T", int, float)
"""Type variable for numeric types."""


############################
# Robstride Protocol Enums #
############################


class RobVersion(QuillEnum):
    _DATA_TYPE = UINT8
    RS00 = 0
    """The RS00 robstride motor version."""
    RS01 = 1
    """The RS01 robstride motor version."""
    RS02 = 2
    """The RS02 robstride motor version."""
    RS03 = 3
    """The RS03 robstride motor version."""
    RS04 = 4
    """The RS04 robstride motor version."""
    RS05 = 5
    """The RS05 robstride motor version."""
    RS06 = 6
    """The RS06 robstride motor version."""

_ROB_VERSION = RobVersion()


class RobOperation(QuillEnum):
    _DATA_TYPE = UINT8
    GET_DEVICE_ID = 0x00
    OPERATION_CONTROL = 0x01
    MOTOR_FEEDBACK = 0x02
    ENABLE = 0x03
    DISABLE = 0x04
    ZERO_POS = 0x06
    SET_ID = 0x07
    BEGIN_FLASH = 0x0B
    FLASH_FILE_INFO = 0x0C
    FLASH_DATA = 0x0D
    END_FLASH = 0x0E
    READ_PARAM = 0x11
    WRITE_PARAM = 0x12
    FAULT_FEEDBACK = 0x15
    SAVE_MOTOR_DATA = 0x16
    SET_MOTOR_BAUD_RATE = 0x17
    SET_ACTIVE_REPORTING = 0x18
    SET_MOTOR_PROTOCOL = 0x19

_ROB_OPERATION = RobOperation()


class RobRunMode(QuillEnum):
    _DATA_TYPE = UINT8
    OPERATION = 0
    POSITION_PP = 1
    VELOCITY = 2
    CURRENT = 3

_ROB_RUN_MODE = RobRunMode()


class RobMotorError(QuillEnum):
    """Error values reported by the motor, either in a fault feedback message, or in the motor feedback frame.
    
    Enum values correspond to the bit location in the robstride motor error telemetry values.
    """
    _DATA_TYPE = UINT8

    # Present in the motor feedback frame
    UNDER_VOLTAGE = 0
    OVER_CURRENT = 1
    OVER_TEMPERATURE = 2
    MAGNETIC_ENCODING = 3
    GRIDLOCK_OVERLOAD = 4

    # Present in the fault feedback message
    DRIVER_CHIP_FAULT = 5
    OVER_VOLTAGE = 6
    ENCODER_NOT_CALIBRATED = 7
    A_PHASE_OVERCURRENT = 8
    B_PHASE_OVERCURRENT = 9
    C_PHASE_OVERCURRENT = 10
    HARDWARE_IDENTIFICATION_FAULT = 11
    POSITION_INITIALIZATION_FAULT = 12

# Bit-packed error flags from RobstrideMotorError (bits 0..12)
_MAX_ERR_FLAGS = sum(1 << i for i in range(RobMotorError().max_enum_member + 1))


class RobMotorMode(QuillEnum):
    """What operational state the motor is in. EG: whether it is able to move or disabled, etc."""
    _DATA_TYPE = UINT8
    RESET = 0
    """The motor is disabled"""
    CALIBRATION = 1
    """The motor is in calibration mode"""
    RUN = 2
    """The motor is able to move"""
    UNKNOWN = 3
    """This mode is unused, but since there are 2 bits that store the mode, we should define it as unknown"""

_ROB_MOTOR_MODE = RobMotorMode()


################################
# Robstride Protocol Constants #
################################


_ROB_CURR_LIM = [16.0, 23.0, 23.0, 43.0, 90.0, 11.0, 57.0]
_ROB_N_CURR_LIM = [-1 * x for x in _ROB_CURR_LIM]
_ROB_SPD_LIM = [33.0, 44.0, 44.0, 20.0, 15.0, 50.0, 50.0]
_ROB_N_SPD_LIM = [-1 * x for x in _ROB_SPD_LIM]
_ROB_TORQUE_LIM = [14.0, 17.0, 17.0, 60.0, 120.0, 5.5, 36.0]
_ROB_N_TORQUE_LIM = [-1 * x for x in _ROB_TORQUE_LIM]
_ROB_KP_LIM = [500.0, 500.0, 500.0, 5000.0, 5000.0, 500.0, 5000.0]
_ROB_KD_LIM = [5.0, 5.0, 5.0, 100.0, 100.0, 5.0, 100.0]

_rob_float_lim_type = QuillArray("lim", FLOAT32, _ROB_VERSION.num_enum_members)
rob_curr_lim = _rob_float_lim_type(_ROB_CURR_LIM, name="rob_curr_lim")
rob_n_curr_lim = _rob_float_lim_type(_ROB_N_CURR_LIM, name="rob_n_curr_lim")
rob_spd_lim = _rob_float_lim_type(_ROB_SPD_LIM, name="rob_spd_lim")
rob_n_spd_lim = _rob_float_lim_type(_ROB_N_SPD_LIM, name="rob_n_spd_lim")
rob_torque_lim = _rob_float_lim_type(_ROB_TORQUE_LIM, name="rob_torque_lim")
rob_n_torque_lim = _rob_float_lim_type(_ROB_N_TORQUE_LIM, name="rob_n_torque_lim")
rob_kp_lim = _rob_float_lim_type(_ROB_KP_LIM, name="rob_kp_lim")
rob_kd_lim = _rob_float_lim_type(_ROB_KD_LIM, name="rob_kd_lim")

ROB_ANGLE_MAX = FLOAT32(4.0 * math.pi, name="ROB_ANGLE_MAX")
ROB_ANGLE_MIN = FLOAT32(-4.0 * math.pi, name="ROB_ANGLE_MIN")
ROB_MAX_ACCELERATION = FLOAT32(200.0, name="ROB_MAX_ACCELERATION")
ROB_MAX_TEMPERATURE = FLOAT32(50.0, name="ROB_MAX_TEMPERATURE")
"""Maximum operating temperature of a Robstride motor, in degrees Celsius."""

ROB_PARAM_BASE = QuillConstant("ROB_PARAM_BASE", UINT16, 0x7000)
"""The base ID for robstride parameters."""


########################
# Robstride Parameters #
########################


class RobParam(TelemetryParam):
    """Contains all the information about a robstride parameter."""
    default_float = QuillArray('default_float', FLOAT32, _ROB_VERSION.num_enum_members)
    """The default float value of the parameter, one for each robot version. Only used if `dtype` is a float type."""
    default_int = QuillArray('default_int', UINT64, _ROB_VERSION.num_enum_members)
    """The default int value of the parameter, one for each robot version. Only used if `dtype` is an int type."""
    min_float = QuillArray('min_float', FLOAT32, _ROB_VERSION.num_enum_members)
    """The minimum float value of the parameter, one for each robot version. Only used if `dtype` is a float type."""
    min_int = QuillArray('min_int', UINT64, _ROB_VERSION.num_enum_members)
    """The minimum int value of the parameter, one for each robot version. Only used if `dtype` is an int type."""
    max_float = QuillArray('max_float', FLOAT32, _ROB_VERSION.num_enum_members)
    """The maximum float value of the parameter, one for each robot version. Only used if `dtype` is a float type."""
    max_int = QuillArray('max_int', UINT64, _ROB_VERSION.num_enum_members)
    """The maximum int value of the parameter, one for each robot version. Only used if `dtype` is an int type."""
    param_id = UINT16
    """The robstride-side ID of the parameter."""
    
    is_direction_param = BOOL
    """Whether the parameter is a direction parameter. These require -1 direction-based multiplication."""
    is_location_param = BOOL
    """Whether the parameter is a location parameter. These require -1 direction-based multiplication and homing offset"""
    is_feedback_param = BOOL
    """Whether the parameter is a feedback parameter. These all share the same timestamp parameter."""


_ROB_PARAM = RobParam()


def _vdef(value: T) -> List[T]:
    """Copy the value once for each robstride version."""
    return [value] * _ROB_VERSION.num_enum_members


# Real robstride params + timestamps. Make sure the names match the ending of the pcode enum names. EG: `RUN_MODE`
# corresponds to `RUN_MODE`
_unfinalized_rob_params = [
    _ROB_PARAM(
        param_name="RUN_MODE", param_id=0x7005, dtype=DataType.U8, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=int, default_float=_vdef(NAN), default_int=_vdef(_ROB_RUN_MODE.min_enum_member),
        min_float=_vdef(NAN), min_int=_vdef(_ROB_RUN_MODE.min_enum_member),
        max_float=_vdef(NAN), max_int=_vdef(_ROB_RUN_MODE.max_enum_member), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Run mode selector (0: operation, 1: position PP, 2: velocity, 3: current)",
    ),
    _ROB_PARAM(
        param_name="IQ_REF", param_id=0x7006, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.0), default_int=_vdef(0),
        min_float=_ROB_N_CURR_LIM, min_int=_vdef(0),
        max_float=_ROB_CURR_LIM, max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Current mode Iq command (A)",
    ),
    _ROB_PARAM(
        param_name="SPD_REF", param_id=0x700A, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.0), default_int=_vdef(0),
        min_float=_ROB_N_SPD_LIM, min_int=_vdef(0),
        max_float=_ROB_SPD_LIM, max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=True, is_location_param=False, is_feedback_param=False,
        docstring="Velocity mode rotational speed command (rad/s)",
    ),
    _ROB_PARAM(
        param_name="LIMIT_TORQUE", param_id=0x700B, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(4.0), default_int=_vdef(0),
        min_float=_vdef(0.0), min_int=_vdef(0),
        max_float=_ROB_TORQUE_LIM, max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Torque limit (Nm)",
    ),
    _ROB_PARAM(
        param_name="CUR_KP", param_id=0x7010, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.17), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Current loop Kp",
    ),
    _ROB_PARAM(
        param_name="CUR_KI", param_id=0x7011, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.012), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Current loop Ki",
    ),
    _ROB_PARAM(
        param_name="CUR_FILT_GAIN", param_id=0x7014, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.1), default_int=_vdef(0),
        min_float=_vdef(0.0), min_int=_vdef(0),
        max_float=_vdef(1.0), max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Current loop filter gain",
    ),
    _ROB_PARAM(
        param_name="LOC_REF", param_id=0x7016, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.0), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=True, is_location_param=True, is_feedback_param=False,
        docstring="Position mode angle command (rad)",
    ),
    _ROB_PARAM(
        param_name="LIMIT_SPD", param_id=0x7017, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.0), default_int=_vdef(0),
        min_float=_vdef(0.0), min_int=_vdef(0),
        max_float=_ROB_SPD_LIM, max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="CSP mode speed limit (rad/s)",
    ),
    _ROB_PARAM(
        param_name="LIMIT_CUR", param_id=0x7018, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(10.0), default_int=_vdef(0),
        min_float=_vdef(0.0), min_int=_vdef(0),
        max_float=_ROB_CURR_LIM, max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Velocity/position mode current limit (A)",
    ),
    _ROB_PARAM(
        param_name="IQF", param_id=0x701A, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.0), default_int=_vdef(0),
        min_float=_ROB_N_CURR_LIM, min_int=_vdef(0),
        max_float=_ROB_CURR_LIM, max_int=_vdef(0), readable=True, writable=False, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Iq filter value (A)",
    ),
    _ROB_PARAM(
        param_name="VBUS", param_id=0x701C, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.0), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=True, writable=False, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Bus voltage (V)",
    ),
    _ROB_PARAM(
        param_name="LOC_KP", param_id=0x701E, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(4.0), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Position loop Kp",
    ),
    _ROB_PARAM(
        param_name="SPD_KP", param_id=0x701F, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(2.0), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Velocity loop Kp",
    ),
    _ROB_PARAM(
        param_name="SPD_KI", param_id=0x7020, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.02), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Velocity loop Ki",
    ),
    _ROB_PARAM(
        param_name="SPD_FILT_GAIN", param_id=0x7021, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.1), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Speed filter gain",
    ),
    _ROB_PARAM(
        param_name="ACC_RAD", param_id=0x7022, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=[20.0, 20.0, 20.0, 20.0, 15.0, 20.0, 20.0], default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Velocity mode acceleration (rad/s^2)",
    ),
    _ROB_PARAM(
        param_name="VEL_MAX", param_id=0x7024, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(5.0), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="PP mode speed (rad/s)",
    ),
    _ROB_PARAM(
        param_name="ACC_SET", param_id=0x7025, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(10.0), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="PP mode acceleration (rad/s^2)",
    ),
    _ROB_PARAM(
        param_name="EPSCAN_TIME", param_id=0x7026, dtype=DataType.U16, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=int, default_float=_vdef(NAN), default_int=_vdef(10),
        min_float=_vdef(NAN), min_int=_vdef(0),
        max_float=_vdef(NAN), max_int=_vdef(2**16 - 1), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Active report interval (1 -> 10ms, +1 adds 5ms)",
    ),
    _ROB_PARAM(
        param_name="CAN_TIMEOUT", param_id=0x7028, dtype=DataType.U32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=int, default_float=_vdef(NAN), default_int=_vdef(0),
        min_float=_vdef(NAN), min_int=_vdef(0),
        max_float=_vdef(NAN), max_int=_vdef(2**32 - 1), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="CAN timeout threshold (20000 = 1s)",
    ),
    _ROB_PARAM(
        param_name="ZERO_STA", param_id=0x7029, dtype=DataType.U8, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=int, default_float=_vdef(NAN), default_int=_vdef(0),
        min_float=_vdef(NAN), min_int=_vdef(0),
        max_float=_vdef(NAN), max_int=_vdef(1), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Zero flag (0: [0, 2π], 1: [-pi, pi])",
    ),
    _ROB_PARAM(
        param_name="DAMPER", param_id=0x702A, dtype=DataType.U8, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=int, default_float=_vdef(NAN), default_int=_vdef(0),
        min_float=_vdef(NAN), min_int=_vdef(0),
        max_float=_vdef(NAN), max_int=_vdef(2**8 - 1), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Damping switch",
    ),
    _ROB_PARAM(
        param_name="ADD_OFFSET", param_id=0x702B, dtype=DataType.F32, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.0), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=True, writable=True, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Zero offset",
    ),

    # Special telemetry for the device ID. Read using the `rob_get_device_id` command.
    _ROB_PARAM(
        param_name="DEVICE_ID", param_id=0x0, dtype=DataType.U64, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=int, default_float=_vdef(NAN), default_int=_vdef(0),
        min_float=_vdef(NAN), min_int=_vdef(0),
        max_float=_vdef(NAN), max_int=_vdef(2**64 - 1), readable=False, writable=False, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="64-bit device ID",
    ),

    # Special telemetry for the firmware version. Read using the `rob_get_firmware_version` command.
    _ROB_PARAM(
        param_name="FIRMWARE_VERSION", param_id=0x0, dtype=DataType.U64, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=int, default_float=_vdef(NAN), default_int=_vdef(0),
        min_float=_vdef(NAN), min_int=_vdef(0),
        max_float=_vdef(NAN), max_int=_vdef(2**64 - 1), readable=False, writable=False, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="64-bit firmware version",
    ),

    # Special telemetry for flash replies. Stores the received RobOperation code (uint8, same as that enum).
    _ROB_PARAM(
        param_name="FLASH_INFO", param_id=0x0, dtype=DataType.U8, max_telemetry_size=SMALL_TELEMETRY_SIZE,
        _generic_type=int, default_float=_vdef(NAN), default_int=_vdef(_ROB_OPERATION.min_enum_member),
        min_float=_vdef(NAN), min_int=_vdef(_ROB_OPERATION.min_enum_member),
        max_float=_vdef(NAN), max_int=_vdef(_ROB_OPERATION.max_enum_member), readable=False, writable=False, 
        is_direction_param=False, is_location_param=False, is_feedback_param=False,
        docstring="Last received flash operation (`RobOperation`, uint8)",
    ),

    # Feedback updates (not readable/writable; values from the feedback message)
    _ROB_PARAM(
        param_name="FB_POSITION", param_id=0, dtype=DataType.F32, max_telemetry_size=LARGE_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.0), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=False, writable=False, 
        is_direction_param=False, is_location_param=False, is_feedback_param=True,
        docstring="Mechanical angle of the loading coil (rad)", _shared_ts_name="FEEDBACK",
    ),
    _ROB_PARAM(
        param_name="FB_VELOCITY", param_id=0, dtype=DataType.F32, max_telemetry_size=LARGE_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.0), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=False, writable=False, 
        is_direction_param=False, is_location_param=False, is_feedback_param=True,
        docstring="Load speed (rad/s)", _shared_ts_name="FEEDBACK",
    ),
    _ROB_PARAM(
        param_name="FB_TORQUE", param_id=0, dtype=DataType.F32, max_telemetry_size=LARGE_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.0), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=False, writable=False, 
        is_direction_param=False, is_location_param=False, is_feedback_param=True,
        docstring="Last received torque (Nm)", _shared_ts_name="FEEDBACK",
    ),
    _ROB_PARAM(
        param_name="FB_TEMP", param_id=0, dtype=DataType.F32, max_telemetry_size=LARGE_TELEMETRY_SIZE,
        _generic_type=float, default_float=_vdef(0.0), default_int=_vdef(0),
        min_float=_vdef(NINF), min_int=_vdef(0),
        max_float=_vdef(INF), max_int=_vdef(0), readable=False, writable=False, 
        is_direction_param=False, is_location_param=False, is_feedback_param=True,
        docstring="Last received temperature (C)", _shared_ts_name="FEEDBACK",
    ),
    _ROB_PARAM(
        param_name="FB_ERRORS", param_id=0, dtype=DataType.U16, max_telemetry_size=LARGE_TELEMETRY_SIZE,
        _generic_type=int, default_float=_vdef(NAN), default_int=_vdef(0),
        min_float=_vdef(NAN), min_int=_vdef(0),
        max_float=_vdef(NAN), max_int=_vdef(_MAX_ERR_FLAGS), readable=False, writable=False, 
        is_direction_param=False, is_location_param=False, is_feedback_param=True, _shared_ts_name="FEEDBACK",
        docstring="Bit-packed RobMotorError flags. Feedback and fault errors together. Cleared with clear_faults.",
    ),
    _ROB_PARAM(
        param_name="FB_MODE", param_id=0, dtype=DataType.U8, max_telemetry_size=LARGE_TELEMETRY_SIZE,
        _generic_type=int, default_float=_vdef(NAN), default_int=_vdef(_ROB_MOTOR_MODE.min_enum_member),
        min_float=_vdef(NAN), min_int=_vdef(_ROB_MOTOR_MODE.min_enum_member),
        max_float=_vdef(NAN), max_int=_vdef(_ROB_MOTOR_MODE.max_enum_member), readable=False, writable=False, 
        is_direction_param=False, is_location_param=False, is_feedback_param=True,
        docstring="Last received motor mode - EG: Reset=0, Calibration=1, Run=2, Unknown=3", _shared_ts_name="FEEDBACK",
    ),
]

_ROB_ALL_PARAMS_DATA, RobParamCode, rob_all_params, ROB_PARAMETERS_PY_CODE = finalize_params(
    params=_unfinalized_rob_params,
    timestamp_kwargs={
        "param_id": 0, "default_float": _vdef(0.0), "default_int": _vdef(0),
        "min_float": _vdef(0.0), "min_int": _vdef(0), "max_float": _vdef(INF), "max_int": _vdef(0),
        "is_direction_param": False, "is_location_param": False, "is_feedback_param": False,
    },
    actuator_name="Robstride",
    act_class_prefix="Rob",
)

# Build the array that maps robstride param IDs (minus 0x7000) to pcode indices.
# For gaps between known params, we use the pcode value NUM_RobParamCode.
_rpmap = {param.data["param_id"] - ROB_PARAM_BASE.data: param.data["pcode"] 
             for param in _ROB_ALL_PARAMS_DATA if param.data["param_id"] >= ROB_PARAM_BASE.data}
_rpmap = {i: (_rpmap[i] if i in _rpmap else RobParamCode.num_enum_members) for i in range(max(_rpmap.keys()) + 1)}
rob_id_pcode_map = QuillArray("rob_id_pcode_map", UINT8, max(_rpmap.keys()) + 1)(list(_rpmap.values()))
"""Array that maps robstride param IDs (minus 0x7000) to pcode indices."""


#############################
# Teensy Robstride Commands #
#############################


class RobMotorConfig(QuillStruct):
    skip_write_param_checks = BOOL
    version = _ROB_VERSION
    max_velocity = FLOAT32
    max_torque = FLOAT32
    max_acceleration = FLOAT32
    cal_range_min = FLOAT32
    cal_range_max = FLOAT32
    homing_offset = FLOAT32
    direction = INT8


class RobMotorInitPayload(QuillStruct):
    actuator_id = UINT8
    allow_reinit = BOOL
    config = RobMotorConfig()
    telem_inds = QuillArray("telem_inds", UINT16, RobParamCode.num_enum_members)
    max_telemetry_size = UINT16
    """Cap on each parameter telemetry ring. Allocated depth is min(param.max_telemetry_size, this)."""


class RobGetDeviceIdPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8


class RobGetFirmwareVersionPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8


class RobEnablePayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8


class RobZeroPositionPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8


class RobSaveMotorDataPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8


class RobOperationControlPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8
    torque = FLOAT32
    angle = FLOAT32
    velocity = FLOAT32
    kp = FLOAT32
    kd = FLOAT32
    clamp = BOOL


class RobDisablePayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8
    clear_faults = BOOL


class RobSetIdPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8
    new_id = UINT8


class RobBeginFlashPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8
    device_id = QuillArray("device_id", UINT8, 8)


class RobFlashFileInfoPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8
    file_size = UINT32
    num_packets = UINT32


class RobFlashDataPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8
    packet_index = UINT32
    data = QuillArray("data", UINT8, 8)


class RobEndFlashPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8
    num_packets = UINT32


class RobReadParamPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8
    pcode = UINT8


class RobWriteParamPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8
    pcode = UINT8
    value = FLOAT32
    clamp = BOOL


class RobSetActiveReportingPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8
    active = BOOL


class RobSetSkipWriteParamChecksPayload(QuillStruct):
    motor_id = UINT8
    can_bus = UINT8
    skip_write_param_checks = BOOL