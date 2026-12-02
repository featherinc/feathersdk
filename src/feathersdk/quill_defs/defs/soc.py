from quill import BOOL, UINT8, UINT16, UINT32, QuillArray, QuillConstant, QuillStruct
from .data_type import DataType
from .telemetry_param import TelemetryParam, finalize_params


INA_I2C_ADDR = QuillConstant("INA_I2C_ADDR", UINT8, 0x40)
"""7-bit I2C address of the INA238 on the SOC board."""

BQ_I2C_ADDR = QuillConstant("BQ_I2C_ADDR", UINT8, 0x55)
"""7-bit I2C address of the BQ34Z100-G1 on the SOC board."""


class SOCParam(TelemetryParam):
    """I2C register metadata for one SOC parameter, read through the soc_bridge protocol."""
    slave_addr = UINT8
    """7-bit I2C address of the device that owns this register."""
    reg_addr = UINT8
    """Register address on that device."""
    big_endian = BOOL
    """True when the two wire bytes are MSB then LSB (INA). False for LSB then MSB (BQ)."""

_SOC_PARAM = SOCParam()


SOC_TELEM_SIZE = QuillConstant("SOC_TELEM_SIZE", UINT16, 10)
"""The size of the telemetry ring buffer for each SOC parameter."""


def _ina(name: str, reg: int, *, writable: bool = False, dtype: int = DataType.U16) -> QuillConstant:
    return _SOC_PARAM(
        param_name=name, slave_addr=0x40, reg_addr=reg, big_endian=True, readable=True, writable=writable,
        dtype=dtype, max_telemetry_size=SOC_TELEM_SIZE.data, _generic_type=int,
    )


def _bq(name: str, reg: int, *, writable: bool = False, dtype: int = DataType.U16) -> QuillConstant:
    return _SOC_PARAM(
        param_name=name, slave_addr=0x55, reg_addr=reg, big_endian=False, readable=True, writable=writable,
        dtype=dtype, max_telemetry_size=SOC_TELEM_SIZE.data, _generic_type=int,
    )


# Real SOC params. Timestamp companions and pcodes are created by finalize_params.
# INA238 register map (TI SBOSA20). POWER is 24-bit; the bridge returns the first two wire bytes.
# BQ34Z100-G1 standard SBS command addresses.
# BQ capacity and current registers report in 10 mAh / 10 mA units. The Teensy scales them to mAh / mA,
# so they are 32-bit to avoid overflow. Current is signed (negative while discharging).
_unfinalized_soc_params = [
    _ina("INA_CONFIG", 0x00, writable=True),
    _ina("INA_ADC_CONFIG", 0x01, writable=True),
    _ina("INA_SHUNT_CAL", 0x02, writable=True),
    _ina("INA_VSHUNT", 0x04),
    _ina("INA_VBUS", 0x05),
    _ina("INA_DIETEMP", 0x06),
    _ina("INA_CURRENT", 0x07),
    _ina("INA_POWER", 0x08, dtype=DataType.U32),
    _ina("INA_DIAG_ALRT", 0x0B, writable=True),
    _ina("INA_SOVL", 0x0C, writable=True),
    _ina("INA_SUVL", 0x0D, writable=True),
    _ina("INA_BOVL", 0x0E, writable=True),
    _ina("INA_BUVL", 0x0F, writable=True),
    _ina("INA_TEMP_LIMIT", 0x10, writable=True),
    _ina("INA_PWR_LIMIT", 0x11, writable=True),
    _ina("INA_MANUFACTURER_ID", 0x3E),
    _ina("INA_DEVICE_ID", 0x3F),
    _bq("BQ_CONTROL", 0x00, writable=True),
    _bq("BQ_STATE_OF_CHARGE", 0x02),
    _bq("BQ_REMAINING_CAPACITY", 0x04, dtype=DataType.U32),
    _bq("BQ_FULL_CHARGE_CAPACITY", 0x06, dtype=DataType.U32),
    _bq("BQ_VOLTAGE", 0x08),
    _bq("BQ_AVERAGE_CURRENT", 0x0A, dtype=DataType.I32),
    _bq("BQ_TEMPERATURE", 0x0C),
    _bq("BQ_FLAGS", 0x0E),
    _bq("BQ_CURRENT", 0x10, dtype=DataType.I32),
    _bq("BQ_INTERNAL_TEMPERATURE", 0x2A),
]

_SOC_ALL_PARAMS_DATA, SOCParamCode, soc_all_params, SOC_PARAMETERS_PY_CODE = finalize_params(
    params=_unfinalized_soc_params,
    timestamp_kwargs={
        "slave_addr": 0,
        "reg_addr": 0,
        "big_endian": False,
    },
    actuator_name="SOC",
    act_class_prefix="SOC",
)


class SOCConfig(QuillStruct):
    """The config for the SOC."""
    _unused = UINT8
    """Placeholder until SOC-specific config fields are needed."""


class SOCInitPayload(QuillStruct):
    """Payload for the initialize SOC command."""
    actuator_id = UINT8
    """The actuator ID to initialize."""
    allow_reinit = BOOL
    """Whether to allow re-initialization of the SOC."""
    config = SOCConfig()
    """SOC configuration."""
    telem_inds = QuillArray("telem_inds", UINT16, SOCParamCode.num_enum_members)
    """Host telemetry indices for each pcode."""


class SOCReadParamPayload(QuillStruct):
    """Payload for the read SOC parameter command."""
    bus = UINT8
    """The CAN bus to send the soc_bridge frame on."""
    node_id = UINT8
    """Unused. The bridge CAN ID is fixed at ``SOCBRIDGE_CAN_ID``."""
    pcode = UINT8
    """The parameter code to read."""


class SOCWriteParamPayload(QuillStruct):
    """Payload for the write SOC parameter command."""
    bus = UINT8
    """The CAN bus to send the soc_bridge frame on."""
    node_id = UINT8
    """Unused. The bridge CAN ID is fixed at ``SOCBRIDGE_CAN_ID``."""
    pcode = UINT8
    """The parameter code to write."""
    value = UINT32
    """The value to write. The bridge transfers the low 16 bits, in the device's byte order."""


_SOC_FLASH_CHUNK_BYTES = 192

SOC_FLASH_CHUNK_BYTES = QuillConstant("SOC_FLASH_CHUNK_BYTES", UINT16, _SOC_FLASH_CHUNK_BYTES, use_macro=True)
"""Most bytes one ``CMD_SOC_FLASH_DATA`` command carries. The Teensy splits them into CAN frames."""


class SOCGetBootStatePayload(QuillStruct):
    """Payload for reading the SOC bootloader state."""
    bus = UINT8
    """CAN bus index to query."""


class SOCBootStateResponse(QuillStruct):
    """Response payload for ``CMD_SOC_GET_BOOT_STATE``. ``SocBootState`` as a uint32."""
    boot_state = UINT32
    """``SOC_BOOT_STATE_BootActive``, ``BootBackup``, or ``AwaitFlash``."""


class SOCRebootIntoPayload(QuillStruct):
    """Payload for rebooting the SOC board into a boot state."""
    bus = UINT8
    """CAN bus index the SOC board is on."""
    boot_state = UINT32
    """``SocBootState`` to store before the reboot."""


class SOCFlashInfoPayload(QuillStruct):
    """Payload for opening a SOC flash session."""
    bus = UINT8
    """CAN bus index the SOC board is on."""
    boot_state = UINT32
    """Slot to commit. ``BootActive`` or ``BootBackup``."""
    image_size = UINT32
    """Image length in bytes."""
    image_crc = UINT32
    """CRC-32 of the image. Same value as Python ``binascii.crc32``."""


class SOCFlashDataPayload(QuillStruct):
    """Payload for one piece of a SOC image.

    ``length`` bytes at ``data`` continue at ``offset``. The Teensy sends them
    as 3-byte CAN frames and stops at each 256-byte page boundary.
    """
    bus = UINT8
    """CAN bus index the SOC board is on."""
    offset = UINT32
    """Byte offset of ``data`` in the image."""
    length = UINT8
    """How many bytes of ``data`` are valid. 1 to ``SOC_FLASH_CHUNK_BYTES``."""
    data = QuillArray("data", UINT8, _SOC_FLASH_CHUNK_BYTES)
    """Image bytes. Only the first ``length`` bytes are sent."""


class SOCFlashEndPayload(QuillStruct):
    """Payload for finishing a SOC flash session."""
    bus = UINT8
    """CAN bus index the SOC board is on."""
