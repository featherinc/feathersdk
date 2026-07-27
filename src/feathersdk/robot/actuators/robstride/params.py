"""Data classes and enums for the Robstride motor parameters/types"""
from feathersdk.utils.feathertypes import *
import numpy as np
import math
import struct
from feathersdk.utils import NumericRange, FrozenEnumKeyedDict
from feathersdk.logging import warning
from feathersdk.telemetry import TelemetryParameter, TelemetryParameterSet, UnknownTelemetryParamError
from feathersdk.configs import PyDField, pyd_model_validator


if TYPE_CHECKING:
    from .robstride_motor import RobstrideMotor


class RobstrideVersion(UniqueEnum):
    RS00 = 0x00
    RS01 = 0x01
    RS02 = 0x02
    RS03 = 0x03
    RS04 = 0x04
    RS05 = 0x05
    RS06 = 0x06


RobstrideVersionType = Union[int, str, RobstrideVersion]


def get_robstride_version(ver: RobstrideVersionType) -> RobstrideVersion:
    """Get the RobstrideVersion enum from the input. Can pass int, str, or RobstrideVersion.
    
    EG: 2, '4', RobstrideVersion.RS02, 'RS04'
    """
    if isinstance(ver, RobstrideVersion):
        return ver
    if isinstance(ver, int):
        return RobstrideVersion(ver)
    if isinstance(ver, str):
        try:
            int_ver = int(ver)
        except ValueError:
            int_ver = None
        if int_ver is not None:
            return RobstrideVersion(int_ver)
        else:
            ver_str = ver.lower().replace("robstrideversion.", "")
            for v in RobstrideVersion:
                if v.name.lower() == ver_str:
                    return v
            raise ValueError(f"Invalid version string: \"{ver}\"")
    raise TypeError(f"Invalid version type: {type(ver)}")


class RobstrideRunMode(UniqueIntEnum):
    Operation = 0
    """Operation Mode"""
    Position = 1
    """Position Mode (PP)"""
    Velocity = 2
    """Velocity Mode"""
    Current = 3
    """Current Mode"""
    CSP = 5
    """Position Mode (CSP)"""


class RobstrideMotorError(UniqueEnum):
    """Errors that can be returned in the CAN ID of a feedback message.
    
    Positive values are for motor feedback errors, negative values are for fault feedback errors. All errors 
    are powers of 2. So abs(value) is the error bit position.
    """
    UnderVoltage = 0
    OverCurrent = 1
    OverTemperature = 2
    MagneticEncoding = 3
    GridlockOverload = 4

    # Not in the CAN ID, but in the fault feedback message
    DriverChipFault = 5
    OverVoltage = 6
    EncoderNotCalibrated = 7
    APhaseOvercurrent = 8
    BPhaseOvercurrent = 9
    CPhaseOvercurrent = 10
    HardwareIdentificationFault = 11
    PositionInitializationFault = 12

    @staticmethod
    def _motor_error_bits() -> Dict[int, 'RobstrideMotorError']:
        return {
            1 << 0: RobstrideMotorError.UnderVoltage, 
            1 << 1: RobstrideMotorError.OverCurrent, 
            1 << 2: RobstrideMotorError.OverTemperature, 
            1 << 3: RobstrideMotorError.MagneticEncoding, 
            1 << 4: RobstrideMotorError.GridlockOverload
        }

    @staticmethod
    def _fault_error_bits() -> Dict[int, 'RobstrideMotorError']:
        # Note: Bits 6, 15 and 17 can be set?
        return {
            1 << 0: RobstrideMotorError.OverTemperature,
            1 << 1: RobstrideMotorError.DriverChipFault,
            1 << 2: RobstrideMotorError.UnderVoltage,
            1 << 3: RobstrideMotorError.OverVoltage,
            1 << 4: RobstrideMotorError.BPhaseOvercurrent,
            1 << 5: RobstrideMotorError.CPhaseOvercurrent,
            1 << 7: RobstrideMotorError.EncoderNotCalibrated,
            1 << 8: RobstrideMotorError.HardwareIdentificationFault,
            1 << 9: RobstrideMotorError.PositionInitializationFault,
            1 << 14: RobstrideMotorError.GridlockOverload,
            1 << 16: RobstrideMotorError.APhaseOvercurrent,
        }

    @staticmethod
    def _parse_bits(value: int, bits: Dict[int, 'RobstrideMotorError'], name: str) -> int:
        ret = set(error for bit, error in bits.items() if bit & value)

        if value < 0 or value & ~sum(bits.keys()) != 0:
            warning(f"{name} value {value:0b} has unknown error bits, or is negative")
        
        return sum(1 << error.value for error in ret) if len(ret) > 0 else 0

    @staticmethod
    def parse_motor_feedback_errors(extra_byte: int) -> int:
        """Parse the errors from the extra byte of the can_id of a feedback message into a bit-packed integer.
        
        Can be unpacked with the `RobstrideMotorError.packed_int_to_errors` method.
        """
        return RobstrideMotorError._parse_bits(extra_byte, RobstrideMotorError._motor_error_bits(), "Motor feedback")
    
    @staticmethod
    def parse_fault_feedback_errors(fault_bytes: int) -> int:
        """Parse the fault feedback errors from the fault feedback message into a bit-packed integer.
        
        Can be unpacked with the `RobstrideMotorError.packed_int_to_errors` method.
        """
        return RobstrideMotorError._parse_bits(fault_bytes, RobstrideMotorError._fault_error_bits(), "Fault feedback")
    
    @staticmethod
    def errors_to_packed_int(errors: Iterable['RobstrideMotorError']) -> int:
        """Convert an iterable of errors to an integer with the bits set for the errors."""
        return sum(1 << error.value for error in errors)
    
    @staticmethod
    def packed_int_to_errors(packed_int: int) -> Set['RobstrideMotorError']:
        """Convert a packed integer to an iterable of errors."""
        return set(error for error in RobstrideMotorError if packed_int & (1 << error.value))
    
    @staticmethod
    def max_value() -> int:
        """Get the maximum value for a bit-packed integer of errors."""
        return sum(1 << error.value for error in RobstrideMotorError)


class RobstrideMotorMode(UniqueIntEnum):
    """Motor modes that can be returned in the CAN ID of a feedback message."""
    Reset = 0
    Calibration = 1
    Run = 2
    Unknown = 3

    @staticmethod
    def parse_mode(extra_byte: int) -> 'RobstrideMotorMode':
        """Parse the mode from the extra byte of the can_id of a feedback message."""
        if (ret := RobstrideMotorMode((extra_byte & 0b1100_0000) >> 6)) is RobstrideMotorMode.Unknown:
            warning(f"Unknown Robstride motor mode parsed: {extra_byte}")
        return ret


class RobstrideMotorMsg(UniqueEnum):
    GetDeviceId = 0x00
    OperationControl = 0x01
    MotorFeedback = 0x02
    Enable = 0x03
    Disable = 0x04
    ZeroPos = 0x06
    SetID = 0x07
    BeginFlash = 0x0b
    FlashFileInfo = 0x0c
    FlashData = 0x0d
    EndFlash = 0x0e
    ReadParam = 0x11
    WriteParam = 0x12
    FaultFeedback = 0x15
    SaveMotorData = 0x16
    SetMotorBaudRate = 0x17
    SetMotorActiveReporting = 0x18
    SetMotorProtocol = 0x19


ROBSTRIDE_HAS_DUAL_ENCODER = FrozenEnumKeyedDict(RobstrideVersion, {
    RobstrideVersion.RS00: True,
    RobstrideVersion.RS01: False,
    RobstrideVersion.RS02: True,
    RobstrideVersion.RS03: True,
    RobstrideVersion.RS04: True,
    RobstrideVersion.RS05: True,
    RobstrideVersion.RS06: True,
})


class RobstrideFeedbackMessageBounds:
    """Bounds for the feedback message."""
    ANGLE_MAP = FrozenEnumKeyedDict(RobstrideVersion, {
        v: NumericRange(-4 * math.pi, 4 * math.pi) for v in RobstrideVersion
    })
    VELOCITY_MAP = FrozenEnumKeyedDict(RobstrideVersion, {
        RobstrideVersion.RS00: NumericRange(-33.0, 33.0),
        RobstrideVersion.RS01: NumericRange(-44.0, 44.0),
        RobstrideVersion.RS02: NumericRange(-44.0, 44.0),
        RobstrideVersion.RS03: NumericRange(-20.0, 20.0),
        RobstrideVersion.RS04: NumericRange(-15.0, 15.0),
        RobstrideVersion.RS05: NumericRange(-50.0, 50.0),
        RobstrideVersion.RS06: NumericRange(-50.0, 50.0),
    })
    TORQUE_MAP = FrozenEnumKeyedDict(RobstrideVersion, {
        RobstrideVersion.RS00: NumericRange(-14.0, 14.0),
        RobstrideVersion.RS01: NumericRange(-17.0, 17.0),
        RobstrideVersion.RS02: NumericRange(-17.0, 17.0),
        RobstrideVersion.RS03: NumericRange(-60.0, 60.0),
        RobstrideVersion.RS04: NumericRange(-120.0, 120.0),
        RobstrideVersion.RS05: NumericRange(-5.5, 5.5),
        RobstrideVersion.RS06: NumericRange(-36.0, 36.0),
    })
    TEMP_DIVISOR = 10  # Same for all versions


class RobstrideOperationCommand:
    """Command builder for Robstride motor operation control messages.
    
    Args:
        motor: The RobstrideMotor instance to send the command to.
        target_torque: Target torque in Nm. Must be within version-specific torque bounds.
        target_angle: Target angle in radians. Must be within [-4π, 4π].
        target_velocity: Target velocity in rad/s. Must be within version-specific velocity bounds.
        kp: Proportional gain. Must be within version-specific KP bounds.
        kd: Derivative gain. Must be within version-specific KD bounds.
    """

    KP_BOUNDS_MAP = FrozenEnumKeyedDict(RobstrideVersion, {
        RobstrideVersion.RS00: NumericRange(0.0, 500.0),
        RobstrideVersion.RS01: NumericRange(0.0, 500.0),
        RobstrideVersion.RS02: NumericRange(0.0, 500.0),
        RobstrideVersion.RS03: NumericRange(0.0, 5000.0),
        RobstrideVersion.RS04: NumericRange(0.0, 5000.0),
        RobstrideVersion.RS05: NumericRange(0.0, 500.0),
        RobstrideVersion.RS06: NumericRange(0.0, 5000.0),
    })

    KD_BOUNDS_MAP = FrozenEnumKeyedDict(RobstrideVersion, {
        RobstrideVersion.RS00: NumericRange(0.0, 5.0),
        RobstrideVersion.RS01: NumericRange(0.0, 5.0),
        RobstrideVersion.RS02: NumericRange(0.0, 5.0),
        RobstrideVersion.RS03: NumericRange(0.0, 100.0),
        RobstrideVersion.RS04: NumericRange(0.0, 100.0),
        RobstrideVersion.RS05: NumericRange(0.0, 5.0),
        RobstrideVersion.RS06: NumericRange(0.0, 100.0),
    })

    def __init__(
        self, 
        motor: 'RobstrideMotor', 
        target_torque: float, 
        target_angle: float, 
        target_velocity: float, 
        kp: float, 
        kd: float
    ):
        self.motor: 'RobstrideMotor' = motor
        self.target_torque = target_torque
        self.target_angle = target_angle
        self.target_velocity = target_velocity
        self.kp = kp
        self.kd = kd
    
    def _validate(self):
        version = self.motor.config.version
        for name, value, bounds in [
            ("target_torque", self.target_torque, RobstrideFeedbackMessageBounds.TORQUE_MAP[version]), 
            ("target_angle", self.target_angle, RobstrideFeedbackMessageBounds.ANGLE_MAP[version]), 
            ("target_velocity", self.target_velocity, RobstrideFeedbackMessageBounds.VELOCITY_MAP[version]), 
            ("kp", self.kp, RobstrideOperationCommand.KP_BOUNDS_MAP[version]), 
            ("kd", self.kd, RobstrideOperationCommand.KD_BOUNDS_MAP[version])
        ]:
            bounds.assert_in_range(value, obj_name=name)


# Type for the union of all possible parameter value types
RobstrideParamValueType = Union[float, int, RobstrideRunMode, RobstrideMotorMode]
TRobParamVal = TypeVar("TRobParamVal", bound=RobstrideParamValueType)


# Global bytes for padding quickly
_ZB3 = bytes([0] * 3)
_ZB2 = bytes([0] * 2)


class RobstrideParam(TelemetryParameter[TRobParamVal], Generic[TRobParamVal]):
    id: int = PyDField(ge=-0xFFFF, le=0xFFFF)
    """Parameter ID. Allows negative IDs for params that aren't used in param commands"""
    default: FrozenEnumKeyedDict[RobstrideVersion, TRobParamVal]
    """The default value for the parameter."""
    range: FrozenEnumKeyedDict[RobstrideVersion, NumericRange]
    """The range of values for the parameter."""
    build: Callable[[TRobParamVal], bytes] = PyDField(init=False, default=lambda x: None, exclude=True)
    """Builds the data bytes to send to the motor for the parameter"""
    extract: Callable[[bytes], TRobParamVal] = PyDField(init=False, default=lambda x: None, exclude=True)
    """Extracts parameter value from data bytes received from the motor. Assumes the needed bytes start at index 4"""
    id_bytes: bytes = PyDField(init=False, default=bytes())
    """Id param encoded into 4 bytes"""


    @pyd_model_validator(mode='after')
    def _set_build_extract_id_bytes(self):
        self.id_bytes = (self.id.to_bytes(2, "little") + bytes([0] * 2)) if self.id >= 0 else bytes([0] * 4)

        if self.is_floating and self.itemsize == 4:
            self.build = self._robstride_build_float4
            self.extract = self._robstride_extract_float4
        elif self.itemsize == 1 and not self.is_signed:
            self.build = self._robstride_build_uint8
            self.extract = self._robstride_extract_uint8
        elif self.itemsize == 2 and not self.is_signed:
            self.build = self._robstride_build_uint16
            self.extract = self._robstride_extract_uint16
        elif self.itemsize == 4 and not self.is_signed:
            self.build = self._robstride_build_uint32
            self.extract = self._robstride_extract_uint32
        elif self.itemsize == 8 and not self.is_signed:
            self.build = self._robstride_build_uint64
            self.extract = self._robstride_extract_uint64
        else:
            raise ValueError(f"Unsupported itemsize: {self.itemsize}, signed: {self.is_signed}")
        
        return self
    
    def is_within_range(self, value: NumericType, version: RobstrideVersion) -> bool:
        """Checks if value is within the acceptible range for the parameter for the given robstride motor version"""
        return value in self.range[version]
    
    def unpack_and_clamp(self, data: bytes, version: RobstrideVersion) -> TRobParamVal:
        """Unpack the data and clamp it to the range for the parameter."""
        return self.default[version].__class__(self.range[version].clamp(self.extract(data)))
    
    def _robstride_build_float4(self, x: float) -> bytes:
        return self.id_bytes + struct.pack("<f", x)
    def _robstride_extract_float4(self, b: bytes) -> float:
        return struct.unpack("<f", b[4:])[0]
    def _robstride_build_uint8(self, x: int) -> bytes:
        return self.id_bytes + x.to_bytes(1, "little") + _ZB3
    def _robstride_extract_uint8(self, b: bytes) -> int:
        return b[4]
    def _robstride_build_uint16(self, x: int) -> bytes:
        return self.id_bytes + x.to_bytes(2, "little") + _ZB2
    def _robstride_extract_uint16(self, b: bytes) -> int:
        return int.from_bytes(b[4:6], "little")
    def _robstride_build_uint32(self, x: int) -> bytes:
        return self.id_bytes + x.to_bytes(4, "little")
    def _robstride_extract_uint32(self, b: bytes) -> int:
        return int.from_bytes(b[4:], "little")
    def _robstride_build_uint64(self, x: int) -> bytes:
        return x.to_bytes(8, "big")   # Only device_id is 8-byte, and it's big endian
    def _robstride_extract_uint64(self, b: bytes) -> int:
        return int.from_bytes(b, "big")   # Only device_id is 8-byte, and it's big endian


_CURRENT_LIMIT_MAP = FrozenEnumKeyedDict(RobstrideVersion, {
    RobstrideVersion.RS00: 16.0,
    RobstrideVersion.RS01: 23.0,
    RobstrideVersion.RS02: 23.0,  # Says 16 in docs, but seen motors with both 23 and 27 as limits? firmware changed?
    RobstrideVersion.RS03: 43.0,
    RobstrideVersion.RS04: 90.0,
    RobstrideVersion.RS05: 11.0,
    RobstrideVersion.RS06: 57.0,
})

_SPEED_LIMIT_MAP = FrozenEnumKeyedDict(RobstrideVersion, {
    RobstrideVersion.RS00: 33.0,
    RobstrideVersion.RS01: 44.0,
    RobstrideVersion.RS02: 33.0,
    RobstrideVersion.RS03: 20.0,
    RobstrideVersion.RS04: 20.0,
    RobstrideVersion.RS05: 50.0,
    RobstrideVersion.RS06: 50.0,
})


def _vrange(
    _min: Union[NumericType, Dict[RobstrideVersion, NumericType], Dict[RobstrideVersion, NumericRange], UniqueEnum],
    _max: Union[NumericType, Dict[RobstrideVersion, NumericType], Dict[RobstrideVersion, NumericRange], None] = None,
    override: Optional[Dict[RobstrideVersion, NumericRange]] = None,
) -> FrozenEnumKeyedDict[RobstrideVersion, NumericRange]:
    """Helper function to create a range for a parameter.

    Can be called multiple different ways:
    - _vrange(_min=Number, _max=Number) -> (float(_min), float(_max)) per version
    - _vrange(_min=Dict[RobstrideVersion, Number], _max=None) -> (-Dict[v], Dict[v]) per version
    - _vrange(_min=Dict[RobstrideVersion, Number], _max=Number) -> (Dict[v], _max) per version
    - _vrange(_min=Dict[RobstrideVersion, NumbericRange], _max=Number) -> (Dict[v].min, _max) per version
    - _vrange(_min=Number, _max=Dict[RobstrideVersion, Number]) -> (_min, Dict[v]) per version
    - _vrange(_min=Number, _max=Dict[RobstrideVersion, NumbericRange]) -> (_min, Dict[v].max) per version
    - _vrange(_min=Enum, _max=None) -> (min_enum_value, max_enum_value) per version

    override can be a dictionary of values to override the default range for specific versions.
    """
    def _get_min_value(v: RobstrideVersion) -> NumericType:
        return float(_min[v]) if isinstance(_min[v], get_union_types(NumericType)) else float(_min[v].min)
    def _get_max_value(v: RobstrideVersion) -> NumericType:
        return float(_max[v]) if isinstance(_max[v], get_union_types(NumericType)) else float(_max[v].max)
    
    if isinstance(_min, get_union_types(NumericType)) and isinstance(_max, get_union_types(NumericType)):
        ret = {v: NumericRange(float(_min), float(_max)) for v in RobstrideVersion}
    elif isinstance(_min, dict):
        if isinstance(_max, get_union_types(NumericType)):
            ret = {v: NumericRange(_get_min_value(v), float(_max)) for v in RobstrideVersion}
        else:
            assert _max is None
            ret = {v: NumericRange(float(-_min[v]), float(_min[v])) for v in RobstrideVersion}
    elif isinstance(_max, dict):
        assert isinstance(_min, get_union_types(NumericType))
        ret = {v: NumericRange(float(_min), _get_max_value(v)) for v in RobstrideVersion}
    elif isclass(_min) and issubclass(_min, UniqueIntEnum):
        ret = {v: _min.range() for v in RobstrideVersion}
    else:
        raise TypeError(f"Bad args: {_min}, {_max}")
    
    ret.update({} if override is None else override)
    return FrozenEnumKeyedDict(RobstrideVersion, ret)

# Used to mark a (-inf, inf) range as one that is unknown, as opposed to a testing infinity range
_NO_KNOWN_RANGE = _vrange(float('-inf'), float('inf'))


def _vdef(default: T, override: Optional[Dict[RobstrideVersion, T]] = None) -> FrozenEnumKeyedDict[RobstrideVersion, T]:
    """Helper function to create a default value for a parameter for all versions
    
    If default is an enum class, will return the `0` enum value for all versions.
    """
    if isclass(default) and issubclass(default, UniqueEnum):
        ret = {v: default(0) for v in RobstrideVersion}
    else:
        ret = {v: default for v in RobstrideVersion}
    ret.update({} if override is None else override)
    return FrozenEnumKeyedDict(RobstrideVersion, ret)


class RobstrideParamSet(TelemetryParameterSet[RobstrideParam[TRobParamVal], TRobParamVal]):
    """Collection of all Robstride parameters"""
    run_mode: RobstrideParam[RobstrideRunMode] = RobstrideParam(
        id=0x7005, mode="rw", dtype=np.uint8, default=_vdef(RobstrideRunMode), range=_vrange(RobstrideRunMode),
    )
    "Run mode selector (0: operation, 1: position PP, 2: velocity, 3: current)"
    iq_ref: RobstrideParam[float] = RobstrideParam(
        id=0x7006, mode="rw", dtype=np.float32, default=_vdef(0.0), range=_vrange(_CURRENT_LIMIT_MAP),
    )
    "Current mode Iq command (A)"
    spd_ref: RobstrideParam[float] = RobstrideParam(
        id=0x700A, mode="rw", dtype=np.float32, default=_vdef(0.0), range=_vrange(_SPEED_LIMIT_MAP),
    )
    "Velocity mode rotational speed command (rad/s)"
    limit_torque: RobstrideParam[float] = RobstrideParam(
        id=0x700B, mode="rw", dtype=np.float32, default=_vdef(4.0),
        range=_vrange(0.0, RobstrideFeedbackMessageBounds.TORQUE_MAP)
        # NOTE: docs say RS02 lim is 14nm but actual limit matches torque map at 17nm for operation command
    )
    "Torque limit (Nm)"
    cur_kp: RobstrideParam[float] = RobstrideParam(
        id=0x7010, mode="rw", dtype=np.float32, default=_vdef(0.17), range=_vrange(float('-inf'), float('inf')),
    )
    "Current loop Kp"
    cur_ki: RobstrideParam[float] = RobstrideParam(
        id=0x7011, mode="rw", dtype=np.float32, default=_vdef(0.012), range=_vrange(float('-inf'), float('inf')),
    )
    "Current loop Ki"
    cur_filt_gain: RobstrideParam[float] = RobstrideParam(
        id=0x7014, mode="rw", dtype=np.float32, default=_vdef(0.1), range=_vrange(0, 1.0),
    )
    "Current loop filter gain"
    loc_ref: RobstrideParam[float] = RobstrideParam(
        id=0x7016, mode="rw", dtype=np.float32, default=_vdef(0.0), range=_vrange(float('-inf'), float('inf')),
    )
    "Position mode angle command (rad)"
    limit_spd: RobstrideParam[float] = RobstrideParam(
        id=0x7017, mode="rw", dtype=np.float32, default=_vdef(0.0), range=_vrange(0.0, _SPEED_LIMIT_MAP),
    )
    "CSP mode speed limit (rad/s)"
    limit_cur: RobstrideParam[float] = RobstrideParam(
        id=0x7018, mode="rw", dtype=np.float32, default=_vdef(10.0), range=_vrange(0.0, _CURRENT_LIMIT_MAP),
    )
    "Velocity/position mode current limit (A)"
    mech_pos: RobstrideParam[float] = RobstrideParam(
        id=0x7019, mode="r", dtype=np.float32, default=_vdef(0.0), range=_NO_KNOWN_RANGE
    )
    "Mechanical angle of the loading coil (rad)"
    iqf: RobstrideParam[float] = RobstrideParam(
        id=0x701A, mode="r", dtype=np.float32, default=_vdef(0.0), range=_vrange(_CURRENT_LIMIT_MAP),
    )
    "Iq filter value (A)"
    mech_vel: RobstrideParam[float] = RobstrideParam(
        id=0x701B, mode="r", dtype=np.float32, default=_vdef(0.0), range=_vrange(_SPEED_LIMIT_MAP),
    )
    "Load speed (rad/s)"
    vbus: RobstrideParam[float] = RobstrideParam(
        id=0x701C, mode="r", dtype=np.float32, default=_vdef(0.0), range=_NO_KNOWN_RANGE,
    )
    "Bus voltage (V)"
    loc_kp: RobstrideParam[float] = RobstrideParam(
        id=0x701E, mode="rw", dtype=np.float32, range=_vrange(float('-inf'), float('inf')), 
        default=_vdef(8.0, override={RobstrideVersion.RS03: 8.0, RobstrideVersion.RS04: 8.0}),
    )
    "Position loop Kp"
    spd_kp: RobstrideParam[float] = RobstrideParam(
        id=0x701F, mode="rw", dtype=np.float32, default=_vdef(6.0), range=_vrange(float('-inf'), float('inf')),
    )
    "Velocity loop Kp"
    spd_ki: RobstrideParam[float] = RobstrideParam(
        id=0x7020, mode="rw", dtype=np.float32, default=_vdef(0.02), range=_vrange(float('-inf'), float('inf')),
    )
    "Velocity loop Ki"
    spd_filt_gain: RobstrideParam[float] = RobstrideParam(
        id=0x7021, mode="rw", dtype=np.float32, default=_vdef(0.1), range=_vrange(float('-inf'), float('inf')),
    )
    "Speed filter gain"
    acc_rad: RobstrideParam[float] = RobstrideParam(
        id=0x7022, mode="rw", dtype=np.float32, range=_vrange(float('-inf'), float('inf')), 
        default=_vdef(20.0, override={RobstrideVersion.RS04: 15.0}),  # Idk if this is actually different
    )
    "Velocity mode acceleration (rad/s^2)"
    vel_max: RobstrideParam[float] = RobstrideParam(
        id=0x7024, mode="rw", dtype=np.float32, default=_vdef(5.0), range=_NO_KNOWN_RANGE,
    )
    "PP mode speed (rad/s)"
    acc_set: RobstrideParam[float] = RobstrideParam(
        id=0x7025, mode="rw", dtype=np.float32, default=_vdef(10.0), range=_NO_KNOWN_RANGE,
    )
    "PP mode acceleration (rad/s^2)"
    epscan_time: RobstrideParam[int] = RobstrideParam(
        id=0x7026, mode="rw", dtype=np.uint16, default=_vdef(10), range=_vrange(0, 2**16 - 1),
    )
    "Active report interval (1 -> 10ms, +1 adds 5ms)"
    can_timeout: RobstrideParam[int] = RobstrideParam(
        id=0x7028, mode="rw", dtype=np.uint32, default=_vdef(0), range=_vrange(0, 2**32 - 1),
    )
    "CAN timeout threshold (20000 = 1s)"
    zero_sta: RobstrideParam[int] = RobstrideParam(
        id=0x7029, mode="rw", dtype=np.uint8, default=_vdef(0), range=_vrange(0, 1),
    )
    "Zero flag (0: [0, 2π], 1: [-pi, pi])"
    damper: RobstrideParam[int] = RobstrideParam(
        id=0x702A, mode="rw", dtype=np.uint8, default=_vdef(0), range=_vrange(0, 2**8 - 1),
    )
    "Damping switch"
    add_offset: RobstrideParam[float] = RobstrideParam(
        id=0x702B, mode="rw", dtype=np.float32, default=_vdef(0.0), range=_vrange(float('-inf'), float('inf')),
    )
    "Zero offset"

    
    # Parameters that are set/reported by commands other than the read/write param commands
    mode: RobstrideParam[RobstrideMotorMode] = RobstrideParam(
        id=0x101, mode="x", dtype=np.uint8, default=_vdef(RobstrideMotorMode), range=_vrange(RobstrideMotorMode),
    )
    "Last received motor mode - EG: Reset=0, Calibration=1, Run=2, Unknown=3"
    torque: RobstrideParam[float] = RobstrideParam(
        id=0x102, mode="x", dtype=np.float32, default=_vdef(0.0), range=_vrange(float('-inf'), float('inf')),
    )
    "Last received torque (Nm)"
    temp: RobstrideParam[float] = RobstrideParam(
        id=0x103, mode="x", dtype=np.float32, default=_vdef(0.0), range=_vrange(float('-inf'), float('inf')),
    )
    "Last received temperature (C)"
    errors: RobstrideParam[int] = RobstrideParam(
        id=0x104, mode="x", dtype=np.uint16, default=_vdef(0), range=_vrange(0, RobstrideMotorError.max_value()),
    )
    "Last received bit-packed error flags"
    device_id: RobstrideParam[int] = RobstrideParam(
        id=0x105, mode="x", dtype=np.uint64, default=_vdef(0), range=_vrange(0, 2**64 - 1),
    )
    "64-bit device ID"

    def get_param_from_id(self, id: int) -> RobstrideParam[TRobParamVal]:
        """Get the parameter from the given ID."""
        if not hasattr(self, "_id_to_param"):
            object.__setattr__(self, "_id_to_param", {p.id: p for p in self})
        if id not in self._id_to_param:
            raise UnknownTelemetryParamError(param_key=id)
        return self._id_to_param[id]



RPS = RobstrideParamSet()
"""Robstride parameter set."""


ROBSTRIDE_DIRECTION_PARAMS = set([RPS.torque, RPS.mech_pos, RPS.mech_vel, RPS.spd_ref, RPS.loc_ref])
"""Parameters that are affected by the motor's direction."""
ROBSTRIDE_LOCATION_PARAMS = set([RPS.mech_pos, RPS.loc_ref])
"""Parameters that are affected by the motor's location."""


def parse_robstride_can_id(can_id: int, motor_to_host: bool = True) -> Tuple[RobstrideMotorMsg, int, int, int]:
    """Parses the CAN ID into named tuple of (msg_op, motor_id, host_id, extra_byte)
    
    CAN_ID format: [CAN_FLAGS (3 bits)] [MSG_OP (4 bits)] [EXTRA_BYTE (8 bits)] [ID_1 (8 bits)] [ID_2 (8 bits)]
                       31-29                28-24             23-16                 15-8            7-0

    The extra_byte value is only used in some robstride messages, such as OperationControl or MotorFeedback frames.

    Args:
        can_id: The CAN ID to parse.
        motor_to_host: If True, then it is assumed the message is sent from the motor to the host, in which case ID_1 
            is the motor ID and ID_2 is the host ID. If False, then the reverse is true and ID_1 is the host ID
            and ID_2 is the motor ID.
    
    Returns:
        Tuple[RobstrideMotorMsg, int, int, int]: (msg_op, motor_id, host_id, extra_byte)
    """
    msg_op = RobstrideMotorMsg((can_id & 0x1F00_0000) >> 24)
    extra_byte = (can_id & 0x00FF_0000) >> 16
    motor_id = (can_id & 0x0000_FF00) >> 8
    host_id = can_id & 0x0000_00FF

    if not motor_to_host:
        motor_id, host_id = host_id, motor_id
    
    return (msg_op, motor_id, host_id, extra_byte)


__checksum__ = [RobstrideVersion, RobstrideMotorError, RobstrideMotorMode, RobstrideMotorMsg, RobstrideOperationCommand,
                RobstrideFeedbackMessageBounds, RobstrideRunMode, RPS, ROBSTRIDE_HAS_DUAL_ENCODER]
