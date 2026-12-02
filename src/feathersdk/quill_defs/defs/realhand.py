"""RealHand protocol shared by the host and the Teensy.

Standard 11-bit frames. The arbitration id is the hand's configured id and is also the Teensy actuator slot.
``data[0]`` is the frame property. A one-byte frame is a query; a write is that byte plus six finger values.
The hand replies on the same id with the property echoed in ``data[0]``. A reply that is only that property
byte carries no value and is ignored.

Finger order is ``[thumb_flexion, thumb_abduction, index, middle, ring, pinky]``. ``255`` is fully open.
"""

from typing import List

from quill import (
    BOOL, UINT8, UINT16, UINT64, Language, QuillArray, QuillConstant, QuillEnum, QuillMacro, QuillStruct,
)

from .data_type import DataType
from .telemetry_param import LARGE_TELEMETRY_SIZE, SMALL_TELEMETRY_SIZE, TelemetryParam, finalize_params


REALHAND_FINGER_COUNT = QuillConstant("REALHAND_FINGER_COUNT", UINT8, 6)
"""Fingers in one RealHand O6 frame."""
# Six finger bytes, packed big-endian into the low 48 bits of a uint64 (thumb flexion is the highest byte).
REALHAND_VALUE_MAX = QuillConstant("REALHAND_VALUE_MAX", UINT64, (1 << (8 * 6)) - 1)
"""Largest value a 6-byte finger frame can hold."""


class RealHandVersion(QuillEnum):
    """RealHand hardware generation. Values are contiguous from 0 so ``available_on[version]`` is valid."""
    _DATA_TYPE = UINT8
    O6 = 0
    """The O6 hand."""
    L6 = 1
    """The L6 hand."""

_REALHAND_VERSION = RealHandVersion()


class RealHandParam(TelemetryParam):
    """One RealHand frame property and the limits of its packed finger value."""
    default_value = UINT64
    """Packed default. Finger bytes are big-endian in the low 48 bits."""
    min_value = UINT64
    """Minimum packed value, inclusive."""
    max_value = UINT64
    """Maximum packed value, inclusive."""
    param_id = UINT8
    """Frame property sent in ``data[0]``."""
    available_on = QuillArray("available_on", UINT8, _REALHAND_VERSION.num_enum_members)
    """1 if this ``RealHandVersion`` answers the parameter, 0 if it does not. Indexed by the enum value."""

_REALHAND_PARAM = RealHandParam()


def _supported(*versions: int) -> List[int]:
    """1 at each version index that answers the parameter."""
    flags = [0] * _REALHAND_VERSION.num_enum_members
    for version in versions:
        flags[version] = 1
    return flags


_BOTH = _supported(RealHandVersion.O6, RealHandVersion.L6)
_O6 = _supported(RealHandVersion.O6)
_L6 = _supported(RealHandVersion.L6)


def _param(
    name: str,
    param_id: int,
    *,
    readable: bool,
    writable: bool,
    default: int,
    large: bool,
    available_on: List[int],
    docstring: str,
) -> QuillConstant:
    return _REALHAND_PARAM(
        param_name=name,
        param_id=param_id,
        dtype=DataType.U64,
        default_value=default,
        min_value=0,
        max_value=REALHAND_VALUE_MAX.data,
        max_telemetry_size=LARGE_TELEMETRY_SIZE if large else SMALL_TELEMETRY_SIZE,
        readable=readable,
        writable=writable,
        available_on=available_on,
        _generic_type=int,
        docstring=docstring,
    )


_unfinalized_realhand_params = [
    _param("POSITION", 0x01, readable=True, writable=True, default=0, large=True, available_on=_BOTH,
           docstring="Joint positions, 0 closed to 255 fully open."),
    _param("TORQUE_LIMIT", 0x02, readable=True, writable=True, default=100, large=False, available_on=_BOTH,
           docstring="Per-finger torque limits, 0-255."),
    _param("SPEED", 0x05, readable=True, writable=True, default=255, large=False, available_on=_O6,
           docstring="Per-finger speeds, 0-255. The L6 does not answer a speed query."),
    _param("NORMAL_FORCE", 0x20, readable=True, writable=False, default=0, large=True, available_on=_L6,
           docstring="Normal pressure, one byte per finger. The O6 does not answer this query."),
    _param("TANGENTIAL_FORCE", 0x21, readable=True, writable=False, default=0, large=True, available_on=_L6,
           docstring="Tangential pressure, one byte per finger. The O6 does not answer this query."),
    _param("TANGENTIAL_DIR", 0x22, readable=True, writable=False, default=0, large=True, available_on=_L6,
           docstring="Tangential pressure direction, one byte per finger. The O6 does not answer this query."),
    _param("APPROACH", 0x23, readable=True, writable=False, default=0, large=True, available_on=_L6,
           docstring="Proximity / approach induction, one byte per finger. The O6 does not answer this query."),
    _param("TEMPERATURE", 0x33, readable=True, writable=False, default=0, large=True, available_on=_BOTH,
           docstring="Motor temperatures, one byte per finger."),
    _param("ERRORS", 0x35, readable=True, writable=False, default=0, large=True, available_on=_BOTH,
           docstring="Motor fault codes, one byte per finger."),
    _param("VERSION", 0xC2, readable=True, writable=False, default=0, large=False, available_on=_BOTH,
           docstring="Firmware version, queried with property 0xC2."),
]

_REALHAND_ALL, RealHandParamCode, realhand_all_params, REALHAND_PARAMETERS_PY_CODE = finalize_params(
    params=_unfinalized_realhand_params,
    timestamp_kwargs={
        "param_id": 0, "default_value": 0, "min_value": 0, "max_value": 0, "available_on": _supported(),
    },
    actuator_name="RealHand",
    act_class_prefix="RealHand",
)

REALHAND_ID_TO_PCODE_SWITCH = QuillMacro(
    name="REALHAND_ID_TO_PCODE_SWITCH",
    language=Language.C,
    definition="\n".join(
        f"case 0x{param.data['param_id']:02X}: return REAL_HAND_PARAM_CODE_{param.data['param_name']};"
        for param in _REALHAND_ALL if not param.data["is_timestamp_param"]
    ),
)
"""Switch arms mapping a RealHand frame property to its pcode."""


class RealHandMotorConfig(QuillStruct):
    """Teensy-side hand config. The hand id is the actuator slot, so no extra fields are required."""
    _unused = UINT8
    """Present so the config struct is non-empty. ``init_actuator`` rejects a zero-sized config."""


class RealHandMotorInitPayload(QuillStruct):
    actuator_id = UINT8
    """Hand CAN id, taken from the actuator config, and the Teensy actuator slot."""
    allow_reinit = BOOL
    """Replace an existing slot with this id."""
    config = RealHandMotorConfig()
    telem_inds = QuillArray("telem_inds", UINT16, RealHandParamCode.num_enum_members)
    """Host telemetry index for each pcode, including timestamps."""
    max_telemetry_size = UINT16
    """Cap on each Teensy ring. Allocated depth is min(param.max_telemetry_size, this)."""


class RealHandReadParamPayload(QuillStruct):
    actuator_id = UINT8
    """Hand CAN id."""
    can_bus = UINT8
    """CAN bus index to query on."""
    pcode = UINT8
    """Parameter code to query."""


class RealHandWriteParamPayload(QuillStruct):
    actuator_id = UINT8
    """Hand CAN id."""
    can_bus = UINT8
    """CAN bus index to write on."""
    pcode = UINT8
    """Parameter code to write."""
    value = UINT64
    """Six finger bytes, big-endian in the low 48 bits."""
