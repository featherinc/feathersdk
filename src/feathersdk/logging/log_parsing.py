import re
import json
import gzip
import struct
import pickle
import ctypes
import numpy as np
from dataclasses import dataclass
from feathersdk.logging import LoggingLevel, warning
from feathersdk.logging.log import JSON_PREFIX, EVENT_KEY
from feathersdk.logging.init import _MONITORING_DIRNAME, _LOGGING_LOGS_DIRNAME
from feathersdk.logging.levels import _LONGEST_LVL_LEN
from feathersdk.robot.services.data_monitor_service import _PERFMON_DIRNAME, _CANDUMP_DIRNAME, _TELEMETRY_DIRNAME, \
    _TelemDataWriterStruct, _TEENSY_MESSAGE_DIRNAME, _TeensyMessageDataWriterStruct, _PerfmonHeaderStruct, _PerfmonChunkHeaderStruct
from feathersdk.utils import Path, UniqueIntEnum
from feathersdk.utils.feathertypes import (
    Union, List, Dict, Any, Set, Optional, Tuple, Type, TypeVar, Sequence, Protocol, Callable,
)
from feathersdk.robot.comms import NUM_CAN_ENDPOINTS_MAX
from feathersdk.utils.constants import get_logs_dir
from feathersdk.quill_defs.python_qdefs.telemetry_param_qdef import TIMESTAMP_SUFFIX as _TIMESTAMP_SUFFIX
from feathersdk.quill_defs.python_qdefs.telemetry_qdef import CandumpTelemetry, GetTelemetrySingleTelemetryHeader
from feathersdk.quill_defs.python_qdefs.teensy_commands_qdef import (
    TeensyCommandOpcode,
    GetBoardTimeResponsePayload,
    GetNumCanLinesResponsePayload,
    InitializeConfig,
    SendCanPayload,
    SetLoggingPayload,
    SetTimestampOffsetPayload,
)
from feathersdk.quill_defs.python_qdefs.robstride_qdef import (
    RobVersion,
    RobParamCode,
    RobMotorInitPayload,
    RobGetDeviceIdPayload,
    RobGetFirmwareVersionPayload,
    RobEnablePayload,
    RobZeroPositionPayload,
    RobSaveMotorDataPayload,
    RobOperationControlPayload,
    RobDisablePayload,
    RobSetIdPayload,
    RobBeginFlashPayload,
    RobFlashFileInfoPayload,
    RobFlashDataPayload,
    RobEndFlashPayload,
    RobReadParamPayload,
    RobWriteParamPayload,
    RobSetActiveReportingPayload,
    RobSetSkipWriteParamChecksPayload,
)
from feathersdk.quill_defs.python_qdefs.ezmotion_qdef import (
    EZMotionParamCode,
    EZMotionMotorInitPayload,
    EZMotionReadParamPayload,
    EZMotionWriteParamPayload,
    EZMotionSetControlWordPayload,
    EZMotionSetAdminParamsPayload,
)
from feathersdk.quill_defs.python_qdefs.soc_qdef import (
    SOCParamCode,
    SOCInitPayload,
    SOCReadParamPayload,
    SOCWriteParamPayload,
    SOCGetBootStatePayload,
    SOCRebootIntoPayload,
    SOCFlashInfoPayload,
    SOCFlashDataPayload,
    SOCFlashEndPayload,
)
from feathersdk.quill_defs.python_qdefs.tchl_qdef import (
    TCHLParamCode,
    TCHLVersion,
    TCHLMotorInitPayload,
    TCHLReadParamPayload,
    TCHLWriteParamPayload,
    TCHLSetControlWordPayload,
    TCHLPositionControlPayload,
    TCHLVelocityControlPayload,
    TCHLTorqueControlPayload,
    TCHLRequestFeedbackPayload,
)

TIMESTAMP_SUFFIX = _TIMESTAMP_SUFFIX.decode()

_TStruct = TypeVar("_TStruct", bound=ctypes.Structure)


def _is_valid_log_dir(log_dir: Path) -> bool:
    """Checks if a log directory can be parsed."""
    subdirs = set([f.name for f in log_dir.iterdir() if f.is_dir()])
    return log_dir.is_dir() and "logs" in subdirs

_log_dirname_dt_re = re.compile(r"^\d{8}_\d{2}-\d{2}-\d{2}_\d{6}$")
def _fmt_log_dirname(log_dirname: str) -> str:
    """Formats a log directory name."""
    if not _log_dirname_dt_re.match(log_dirname):
        return f"\"{log_dirname}\""
    
    date, t, ms = log_dirname.split("_")
    datestr = f"{date[4:6]}/{date[6:8]}/{date[:4]}"
    return f"\"{log_dirname}\"    {datestr} @ {t.replace('-', ':')}.{ms[:2]}"

def get_available_logs(logs_dir: Union[str, Path]) -> list[Path]:
    """Gets all main log directories in the given logs directory. Returns the absolute paths."""
    logs_dir = Path(logs_dir) if not isinstance(logs_dir, Path) else logs_dir
    subdirs = sorted([f for f in logs_dir.iterdir() if f.is_dir()])
    return [Path(f) for f in subdirs if _is_valid_log_dir(f)]

def show_available_logs(main_logs_dir: Union[str, Path]) -> None:
    """Shows all available logs in the given logs directory in a nice format for future selecting."""
    available_logs = get_available_logs(main_logs_dir)
    dirlist_str = "\n\t".join([f"[{i: 3d}] {_fmt_log_dirname(f.name)}" for i, f in enumerate(available_logs)])
    print(f"Found {len(available_logs)} available logs:\n\t", dirlist_str, sep="")

def select_log_dir_path(main_logs_dir: Union[str, Path], selection: Union[int, str, Path]) -> Path:
    """Returns the full log directory path for the given selection.
    
    Selection can be an integer index in the sorted list of available logs (including negative indices),
    a string that exactly matches a log directory name, or a full path to a log directory.
    """
    if isinstance(selection, Path) or (isinstance(selection, str) and len(Path(selection).expanduser().parts) > 1):
        log_dir = Path(selection).expanduser()
        if not log_dir.is_dir() or not _is_valid_log_dir(log_dir):
            raise ValueError(f"Not a log directory: `{selection}`")
        return log_dir

    available_logs = get_available_logs(main_logs_dir)
    log_dirnames = [f.name for f in available_logs]

    if isinstance(selection, int):
        return available_logs[selection]
    elif isinstance(selection, str):
        if selection not in log_dirnames:
            raise ValueError(f"Unknown selection: `{selection}`")
        return available_logs[log_dirnames.index(selection)]
    else:
        raise ValueError(f"Invalid selection: `{selection}`")


@dataclass(order=True)
class Timestamp:
    """A log timestamp."""
    days: int
    """The number of days since the start of the run."""
    hours: int
    """The number of hours since the start of the day."""
    minutes: int
    """The number of minutes since the start of the hour."""
    seconds: int
    """The number of seconds since the start of the minute."""
    microseconds: int
    """The number of microseconds since the start of the second."""

    def __str__(self) -> str:
        """Returns a string representation of the log timestamp."""
        return f"{self.days:02d}_{self.hours:02d}:{self.minutes:02d}:{self.seconds:02d}.{self.microseconds:06d}"
    
    def __repr__(self) -> str:
        """Returns a string representation of the log timestamp."""
        return self.__str__()
    
    @classmethod
    def parse(cls, timestamp_str: str) -> "Timestamp":
        """Parses a log timestamp from a string."""
        day_str, rest = timestamp_str.split("_")
        hours_str, minutes_str, rest = rest.split(":")
        seconds_str, microseconds_str = rest.split(".")
        return cls(
            days=int(day_str),
            hours=int(hours_str),
            minutes=int(minutes_str),
            seconds=int(seconds_str),
            microseconds=int(microseconds_str),
        )
    
    @classmethod
    def from_seconds(cls, seconds: float) -> "Timestamp":
        """Creates a timestamp from a number of seconds since the start of the run."""
        if seconds < 0:
            raise ValueError(f"seconds must be non-negative, got {seconds}")

        total_us = int(round(seconds * 1_000_000))
        days, total_us = divmod(total_us, 86_400_000_000)
        hours, total_us = divmod(total_us, 3_600_000_000)
        minutes, total_us = divmod(total_us, 60_000_000)
        secs, microseconds = divmod(total_us, 1_000_000)
        return cls(
            days=days,
            hours=hours,
            minutes=minutes,
            seconds=secs,
            microseconds=microseconds,
        )
    
    def to_seconds(self) -> float:
        """Converts the timestamp to a number of seconds since the start of the run."""
        return self.days * 86_400 + self.hours * 3_600 + self.minutes * 60 + self.seconds + self.microseconds / 1_000_000


@dataclass
class LogEvent:
    """A log event."""
    timestamp: Timestamp
    """The timestamp of the log event."""
    level: LoggingLevel
    """The level of the log event."""
    pid: int
    """The PID of the process that logged the event."""
    thread_name: str
    """The name of the thread that logged the event."""
    log_location: str
    """The location of the log event in the source code."""
    message: str
    """The message of the log event."""

    def __str__(self) -> str:
        """Returns a string representation of the log event."""
        level = self.level.name.rjust(_LONGEST_LVL_LEN)
        return f"({self.timestamp})-{self.__class__.__name__}{level} ({self.pid}:{self.thread_name}:{self.log_location}):\n\t{self.message}"
    
    def __repr__(self) -> str:
        """Returns a string representation of the log event."""
        return self.__str__()
    
    @classmethod
    def parse(cls, line: str) -> "LogEvent":
        """Parses a log event from a line of text. Line should include both timestamp line and message line(s)."""
        timestamp_str, rest = line.split("]", 1)
        timestamp = Timestamp.parse(timestamp_str[1:])
        
        level_str, rest = rest.split("(", 1)
        level = LoggingLevel[level_str.strip()]

        pid_str, thread_name, log_location, message = rest.split(":", 3)
        # Multiline logs start the body with "\n\t"; single-line logs start it with " ".
        if message.startswith("\n"):
            message = message[1:]
        elif message.startswith(" "):
            message = message[1:]
        if message.endswith("\n"):
            message = message[:-1]
        if message.startswith("\t"):
            message = message[1:]
        return cls(
            timestamp=timestamp,
            level=level,
            pid=int(pid_str),
            thread_name=thread_name,
            log_location=log_location[:-1],  # Contains the final ')'
            message=message,
        )


class MessageDirection(UniqueIntEnum):
    """Direction for candump frames and teensy host↔board messages (matches on-disk encoding)."""
    RECV = 0
    """Receive / Teensy→host."""
    SEND = 1
    """Send / host→Teensy."""


@dataclass
class CandumpLine:
    """A line from a candump file."""
    timestamp: Timestamp
    """The timestamp of the CAN event."""
    bus: int
    """The bus of the CAN event."""
    direction: MessageDirection
    """The direction of the CAN event (send vs recv)."""
    extended: bool
    """Whether the CAN event is extended."""
    dlc: int
    """The data length of the CAN event. Number of bytes in the data field."""
    can_id: int
    """The CAN arbitration ID of the event."""
    data: bytes
    """The data of the CAN event."""

    def __str__(self) -> str:
        """Returns a string representation of the CAN event."""
        data_str = " ".join([f"{b:02X}" for b in self.data])
        return f"({self.timestamp})-{self.__class__.__name__} can{self.bus} {self.direction.name} {self.can_id:08X}   {data_str}"
    
    def __repr__(self) -> str:
        """Returns a string representation of the CAN event."""
        return self.__str__()
    
    @classmethod
    def parse(cls, event: bytes, timestamp_offset: float) -> "CandumpLine":
        """Parses a CAN event from chunk of bytes."""
        # info: [bus (3 bits), sent/recv (1 bit, 1 if sent), dlc (4 bits)]. Extended is not stored.
        frame = _load_struct(CandumpTelemetry, event)
        data = bytes(frame.data)
        if len(data) != 8:
            raise ValueError(f"Expected 8 data bytes, got {len(data)}")

        bus = frame.info >> 5
        if bus >= NUM_CAN_ENDPOINTS_MAX:
            raise ValueError(f"Invalid bus: {bus}")

        return cls(
            timestamp=Timestamp.from_seconds(frame.timestamp_ns / float(1e9) - timestamp_offset),
            bus=bus,
            direction=MessageDirection((frame.info >> 4) & 0b1),
            extended=frame.can_id > 0x7FF,
            dlc=frame.info & 0b1111,
            can_id=frame.can_id,
            data=data,
        )


@dataclass
class TelemetryUpdate:
    """A single telemetry update."""
    _maxlen_act: int  # Only used for pretty printing
    _maxlen_param: int  # Only used for pretty printing

    tid: int
    """The telemetry ID."""
    name: str
    """The name of the telemetry."""
    actuator_name: str
    """The name of the actuator this telemetry belongs to."""
    param_name: str
    """The name of the parameter that was updated."""
    value: Union[float, int, Timestamp]
    """The updated value of the telemetry."""
    timestamp: Timestamp
    """The timestamp of the telemetry update (when it was processed by the host)."""

    def __str__(self) -> str:
        """Returns a string representation of the telemetry update."""
        return f"({self.timestamp})-{self.__class__.__name__} {self.actuator_name:>{self._maxlen_act}}.{self.param_name:<{self._maxlen_param}} = {self.value}"
    
    def __repr__(self) -> str:
        """Returns a string representation of the telemetry update."""
        return self.__str__()
    
    @property
    def is_timestamp(self) -> bool:
        """Whether the telemetry update is a timestamp."""
        return self.param_name.endswith(TIMESTAMP_SUFFIX)
    
    @classmethod
    def parse(
        cls, tid: int, name: str, value: Union[float, int, Timestamp], timestamp: Timestamp, maxlen_act: int, maxlen_param: int
    ) -> "TelemetryUpdate":
        """Parses a telemetry update from a line of text."""
        parts = name.split(".", 1)
        actuator_name, param_name = (parts[0], parts[1]) if len(parts) == 2 else ("", parts[0])
        return cls(
            tid=tid,
            name=name,
            actuator_name=actuator_name,
            param_name=param_name,
            value=value,
            timestamp=timestamp,
            _maxlen_act=maxlen_act,
            _maxlen_param=maxlen_param,
        )


@dataclass
class Event:
    """One `log_event()` line: what a system was asked to do, or did for safety."""
    timestamp: Timestamp
    """When it was logged (the log's clock)."""
    t: float
    """`currtime()` when it happened: the clock the telemetry and Teensy recordings use."""
    kind: str
    """What happened (`targets`, `trajectory`, `hold`, `control_mode`, `move`, ...)."""
    system: str
    """The system's `module_name`."""
    fields: Dict[str, Any]
    """The event's other fields."""

    def __str__(self) -> str:
        return f"({self.timestamp})-{self.__class__.__name__} {self.system} {self.kind} {self.fields}"

    def __repr__(self) -> str:
        return self.__str__()


@dataclass
class PerfmonEvent:
    """A perfmon event."""
    timestamp: Timestamp
    """The timestamp of the perfmon event (when it was processed by the host)."""
    name: str
    """The name of the function/code block that was profiled."""
    duration: float
    """The duration of the function/code block in seconds."""

    def __str__(self) -> str:
        """Returns a string representation of the perfmon event."""
        return f"({self.timestamp})-{self.__class__.__name__} {self.name} {self.duration:.6f}s"
    
    def __repr__(self) -> str:
        """Returns a string representation of the perfmon event."""
        return self.__str__()


def _load_struct(struct_cls: Type[_TStruct], payload: bytes) -> _TStruct:
    """Decode ``payload`` as a quill-generated ctypes struct."""
    need = ctypes.sizeof(struct_cls)
    if len(payload) < need:
        raise ValueError(f"{struct_cls.__name__} needs {need} bytes, got {len(payload)}")
    return struct_cls.from_buffer_copy(payload)


def _struct_to_dict(obj: ctypes.Structure) -> Dict[str, Any]:
    """Field names and values from a quill struct, with arrays and nested structs expanded."""
    out: Dict[str, Any] = {}
    for field in type(obj)._fields_:
        name = field[0]
        value = getattr(obj, name)
        if isinstance(value, ctypes.Array):
            value = bytes(value) if value._type_ is ctypes.c_uint8 else list(value)
        elif isinstance(value, ctypes.Structure):
            value = _struct_to_dict(value)
        out[name] = bool(value) if isinstance(value, ctypes.c_bool) else value
    return out


def _flatten_payload(obj: ctypes.Structure) -> Dict[str, Any]:
    """Struct fields, with a nested ``config`` merged into the top-level dict."""
    raw = _struct_to_dict(obj)
    flat: Dict[str, Any] = {}
    for key, value in raw.items():
        if key == "config" and isinstance(value, dict):
            flat.update(value)
        else:
            flat[key] = value
    return flat


_TeensyEmptyPayloads = {
    TeensyCommandOpcode.RESP_SUCCESS,
    TeensyCommandOpcode.CMD_GET_GLOBAL_ERROR_MSG,
    TeensyCommandOpcode.CMD_GET_ACTUATOR_TELEMETRY,
    TeensyCommandOpcode.CMD_GET_CANDUMP,
    TeensyCommandOpcode.CMD_GET_BOARD_TIME,
    TeensyCommandOpcode.CMD_FLASH_TEENSY,
    TeensyCommandOpcode.CMD_REBOOT,
    TeensyCommandOpcode.CMD_GET_SRC_HASH,
    TeensyCommandOpcode.CMD_GET_NUM_CAN_LINES,
}
"""Opcodes whose payload is empty."""

_TeensyStringPayloads = {
    TeensyCommandOpcode.RESP_ERROR,
    TeensyCommandOpcode.RESP_ECHO,
    TeensyCommandOpcode.RESP_SRC_HASH,
    TeensyCommandOpcode.CMD_ECHO,
}
"""Opcodes whose payload is a UTF-8 string."""

_TeensyRawBytesPayloads = {
    TeensyCommandOpcode.RESP_ACTUATOR_TELEMETRY,
    TeensyCommandOpcode.RESP_CANDUMP,
}
"""Opcodes whose payload is left as raw bytes."""

_TeensyPayloadStructs = {
    TeensyCommandOpcode.RESP_BOARD_TIME: GetBoardTimeResponsePayload,
    TeensyCommandOpcode.RESP_NUM_CAN_LINES: GetNumCanLinesResponsePayload,
    TeensyCommandOpcode.CMD_INITIALIZE: InitializeConfig,
    TeensyCommandOpcode.CMD_SET_LOGGING: SetLoggingPayload,
    TeensyCommandOpcode.CMD_SET_TIMESTAMP_OFFSET: SetTimestampOffsetPayload,
    TeensyCommandOpcode.CMD_SEND_CAN: SendCanPayload,
    TeensyCommandOpcode.CMD_ROB_INITIALIZE_MOTOR: RobMotorInitPayload,
    TeensyCommandOpcode.CMD_ROB_GET_DEVICE_ID: RobGetDeviceIdPayload,
    TeensyCommandOpcode.CMD_ROB_GET_FIRMWARE_VERSION: RobGetFirmwareVersionPayload,
    TeensyCommandOpcode.CMD_ROB_OPERATION_CONTROL: RobOperationControlPayload,
    TeensyCommandOpcode.CMD_ROB_ENABLE: RobEnablePayload,
    TeensyCommandOpcode.CMD_ROB_DISABLE: RobDisablePayload,
    TeensyCommandOpcode.CMD_ROB_ZERO_POSITION: RobZeroPositionPayload,
    TeensyCommandOpcode.CMD_ROB_SET_ID: RobSetIdPayload,
    TeensyCommandOpcode.CMD_ROB_BEGIN_FLASH: RobBeginFlashPayload,
    TeensyCommandOpcode.CMD_ROB_FLASH_FILE_INFO: RobFlashFileInfoPayload,
    TeensyCommandOpcode.CMD_ROB_FLASH_DATA: RobFlashDataPayload,
    TeensyCommandOpcode.CMD_ROB_END_FLASH: RobEndFlashPayload,
    TeensyCommandOpcode.CMD_ROB_READ_PARAM: RobReadParamPayload,
    TeensyCommandOpcode.CMD_ROB_WRITE_PARAM: RobWriteParamPayload,
    TeensyCommandOpcode.CMD_ROB_SAVE_MOTOR_DATA: RobSaveMotorDataPayload,
    TeensyCommandOpcode.CMD_ROB_SET_ACTIVE_REPORTING: RobSetActiveReportingPayload,
    TeensyCommandOpcode.CMD_ROB_SET_SKIP_WRITE_PARAM_CHECKS: RobSetSkipWriteParamChecksPayload,
    TeensyCommandOpcode.CMD_EZ_MOTION_INITIALIZE_MOTOR: EZMotionMotorInitPayload,
    TeensyCommandOpcode.CMD_EZ_MOTION_READ_PARAM: EZMotionReadParamPayload,
    TeensyCommandOpcode.CMD_EZ_MOTION_WRITE_PARAM: EZMotionWriteParamPayload,
    TeensyCommandOpcode.CMD_EZ_MOTION_SET_CONTROL_WORD: EZMotionSetControlWordPayload,
    TeensyCommandOpcode.CMD_EZ_MOTION_SET_ADMIN_PARAMS: EZMotionSetAdminParamsPayload,
    TeensyCommandOpcode.CMD_SOC_INITIALIZE_SOC: SOCInitPayload,
    TeensyCommandOpcode.CMD_SOC_READ_PARAM: SOCReadParamPayload,
    TeensyCommandOpcode.CMD_SOC_WRITE_PARAM: SOCWriteParamPayload,
    TeensyCommandOpcode.CMD_SOC_GET_BOOT_STATE: SOCGetBootStatePayload,
    TeensyCommandOpcode.CMD_SOC_REBOOT_INTO: SOCRebootIntoPayload,
    TeensyCommandOpcode.CMD_SOC_FLASH_INFO: SOCFlashInfoPayload,
    TeensyCommandOpcode.CMD_SOC_FLASH_DATA: SOCFlashDataPayload,
    TeensyCommandOpcode.CMD_SOC_FLASH_END: SOCFlashEndPayload,
    TeensyCommandOpcode.CMD_TCHL_INITIALIZE_MOTOR: TCHLMotorInitPayload,
    TeensyCommandOpcode.CMD_TCHL_READ_PARAM: TCHLReadParamPayload,
    TeensyCommandOpcode.CMD_TCHL_WRITE_PARAM: TCHLWriteParamPayload,
    TeensyCommandOpcode.CMD_TCHL_SET_CONTROL_WORD: TCHLSetControlWordPayload,
    TeensyCommandOpcode.CMD_TCHL_POSITION_CONTROL: TCHLPositionControlPayload,
    TeensyCommandOpcode.CMD_TCHL_VELOCITY_CONTROL: TCHLVelocityControlPayload,
    TeensyCommandOpcode.CMD_TCHL_TORQUE_CONTROL: TCHLTorqueControlPayload,
    TeensyCommandOpcode.CMD_TCHL_REQUEST_FEEDBACK: TCHLRequestFeedbackPayload,
}
"""Opcode to the quill payload struct that decodes it."""

_TeensyParamEnums = {
    TeensyCommandOpcode.CMD_ROB_READ_PARAM: RobParamCode,
    TeensyCommandOpcode.CMD_ROB_WRITE_PARAM: RobParamCode,
    TeensyCommandOpcode.CMD_EZ_MOTION_READ_PARAM: EZMotionParamCode,
    TeensyCommandOpcode.CMD_EZ_MOTION_WRITE_PARAM: EZMotionParamCode,
    TeensyCommandOpcode.CMD_SOC_READ_PARAM: SOCParamCode,
    TeensyCommandOpcode.CMD_SOC_WRITE_PARAM: SOCParamCode,
    TeensyCommandOpcode.CMD_TCHL_READ_PARAM: TCHLParamCode,
    TeensyCommandOpcode.CMD_TCHL_WRITE_PARAM: TCHLParamCode,
}
"""Opcodes whose ``pcode`` field is a parameter enum."""


_TeensyVersionEnums = {
    TeensyCommandOpcode.CMD_ROB_INITIALIZE_MOTOR: RobVersion,
    TeensyCommandOpcode.CMD_TCHL_INITIALIZE_MOTOR: TCHLVersion,
}
"""Opcodes whose ``version`` field is a motor-version enum."""


@dataclass
class TeensyMessage:
    """A teensy message."""
    timestamp: Timestamp
    """The timestamp of the teensy message."""
    direction: MessageDirection
    """The direction of the teensy message."""
    message_id: int
    """The message ID of the teensy message."""
    opcode: TeensyCommandOpcode
    """The opcode of the teensy message (command on TX, response on RX)."""
    payload: bytes
    """The payload of the teensy message."""
    parameters: Dict[str, Any]
    """The parsed parameters of the teensy message."""

    def __str__(self) -> str:
        """Returns a string representation of the teensy message."""
        return f"({self.timestamp})-{self.__class__.__name__} {self.direction.name} {self.message_id:08X} {self.opcode.name}: {self.parameters}"
    
    def __repr__(self) -> str:
        """Returns a string representation of the teensy message."""
        return self.__str__()
    
    @staticmethod
    def _parse_payload(
        opcode: TeensyCommandOpcode, payload: bytes, actuator_names: Dict[int, str]
    ) -> Dict[str, Any]:
        """Parses the payload of a teensy message using the quill payload structs."""
        if opcode in _TeensyEmptyPayloads:
            return {}
        if opcode in _TeensyStringPayloads:
            return {"message": payload.decode("utf-8")}
        if opcode in _TeensyRawBytesPayloads:
            return {"payload": payload}

        struct_cls = _TeensyPayloadStructs.get(opcode)
        if struct_cls is None:
            raise ValueError(f"Unknown opcode: {opcode}")

        ret = _flatten_payload(_load_struct(struct_cls, payload))
        if opcode == TeensyCommandOpcode.CMD_INITIALIZE:
            return {"config": ret}

        param_enum = _TeensyParamEnums.get(opcode)
        if param_enum is not None:
            ret["param"] = param_enum(ret["pcode"])
        version_enum = _TeensyVersionEnums.get(opcode)
        if version_enum is not None:
            ret["version"] = version_enum(ret["version"])

        actuator_id = ret["motor_id"] if "motor_id" in ret else ret.get("actuator_id")
        if actuator_id is None:
            return ret

        ret["actuator_id"] = actuator_id
        ret["actuator_hex"] = f"0x{actuator_id:02X}"
        actuator_name = actuator_names.get(actuator_id)
        if actuator_name is not None:
            ret["actuator_name"] = actuator_name
        reorder = ["actuator_name", "actuator_hex", "actuator_id", "motor_id", "can_bus"]
        return {**{k: ret[k] for k in reorder if k in ret}, **{k: ret[k] for k in ret if k not in reorder}}

    @classmethod
    def parse(
        cls, timestamp: float, direction: int, message_id: int, opcode: int, payload: bytes, actuator_names: Dict[int, str]
    ) -> "TeensyMessage":
        """Parses a teensy message from a chunk of bytes."""
        opcode_enum = TeensyCommandOpcode(opcode)
        return cls(
            timestamp=Timestamp.from_seconds(timestamp),
            direction=MessageDirection(direction),
            message_id=message_id,
            opcode=opcode_enum,
            payload=payload,
            parameters=cls._parse_payload(opcode_enum, payload, actuator_names),
        )



class _HasTimestamp(Protocol):
    timestamp: Timestamp


class ParsedLogs:
    """Parsed logs from a logs directory."""
    def __init__(self, log_dir: Path):
        self.log_dir = log_dir
        """The path to the main logs directory containing all logging/monitoring information for this run"""
        self.json_state: Dict[str, Any] = {}
        """A dictionary of JSON state data for this run."""

        self.log_lines: List[LogEvent] = []
        """A list of all log event lines parsed from the log files."""
        self.candump: List[CandumpLine] = []
        """A list of all CAN dump lines parsed from the log files."""
        self.telemetry_updates: List[TelemetryUpdate] = []
        """A list of all telemetry updates parsed from the log files."""
        self.teensy_messages: List[TeensyMessage] = []
        """A list of all teensy messages parsed from the log files."""
        self.perfmon_events: List[PerfmonEvent] = []
        """A list of all perfmon events parsed from the log files."""
        self.perfmon_names: Set[str] = set()
        """A set of all perfmon names parsed from the log files."""
        self.events: List[Event] = []
        """Every `log_event()` line of the run, in order: goals, trajectories, stops, faults per system."""

        self._finalized = False
        self._progress: Optional["_ParseProgress"] = None
    
    def finalize(self) -> None:
        """Finalizes the parsed logs."""
        self.log_lines.sort(key=lambda x: x.timestamp)
        self.candump.sort(key=lambda x: x.timestamp)
        self.telemetry_updates.sort(key=lambda x: x.timestamp)
        self.teensy_messages.sort(key=lambda x: x.timestamp)
        self.perfmon_events.sort(key=lambda x: x.timestamp)
        self.events.sort(key=lambda x: x.t)
        self._finalized = True
    
    def dump_all_events(self, output_file: Union[str, Path]) -> None:
        """Dumps all events to a file, merged in timestamp order (lists must be sorted)."""
        if not self._finalized:
            raise ValueError("Parsed logs not finalized")

        iterating_lists: List[Sequence[_HasTimestamp]] = [
            self.log_lines, self.candump, self.telemetry_updates, self.teensy_messages, self.perfmon_events
        ]
        curr_inds = [0] * len(iterating_lists)

        with open(output_file, "w") as f:
            while True:
                best_i = None
                best_ts = None
                for i, (lst, idx) in enumerate(zip(iterating_lists, curr_inds)):
                    if idx >= len(lst):
                        continue
                    ts = lst[idx].timestamp
                    if best_ts is None or ts < best_ts:
                        best_i = i
                        best_ts = ts
                if best_i is None:
                    break
                event = iterating_lists[best_i][curr_inds[best_i]]
                curr_inds[best_i] += 1
                f.write(f"{event}\n")


_DTYPE_NAME_TO_STRUCT_FMT: Dict[str, str] = {
    np.uint8.__name__: "B",
    np.uint16.__name__: "H",
    np.uint32.__name__: "I",
    np.uint64.__name__: "Q",
    np.int8.__name__: "b",
    np.int16.__name__: "h",
    np.int32.__name__: "i",
    np.int64.__name__: "q",
    np.float32.__name__: "f",
    np.float64.__name__: "d",
    np.bool_.__name__: "?",
    "bool_": "?",
}
_DTYPE_NAME_TO_STRUCT_INFO: Dict[str, Tuple[str, int]] = {
    name: (fmt, struct.calcsize(fmt)) for name, fmt in _DTYPE_NAME_TO_STRUCT_FMT.items()
}


def _handle_json_line(line: str, parse_state: ParsedLogs, header: Optional[str] = None) -> None:
    """Handles a line of text that contains JSON data. `header` is the entry's first line (the one with the
    timestamp), when the JSON is on a continuation line."""
    _unused, json_str = line.split(JSON_PREFIX, 1)
    json_data = json.loads(json_str)
    if len(json_data) != 1:
        raise ValueError("Expected exactly one key in JSON data: ", json_data)
    
    key, value = list(json_data.items())[0]
    if key == EVENT_KEY:  # the one key that repeats: an event per line, collected in order
        fields = dict(value)
        stamped = header if header is not None and header.startswith("[") else line
        timestamp = Timestamp.parse(stamped.split("]", 1)[0][1:]) if stamped.startswith("[") else \
            Timestamp.from_seconds(float(fields["t"]))
        parse_state.events.append(Event(timestamp, float(fields.pop("t")), str(fields.pop("kind")),
                                        str(fields.pop("system")), fields))
        return
    if key in parse_state.json_state:
        raise ValueError("Duplicate JSON key: ", key)
    parse_state.json_state[key] = value

def _parse_single_log_file(log: List[str], parse_state: ParsedLogs) -> None:
    """Parses a single log file."""
    curr_lines: List[str] = []
    progress = parse_state._progress
    if progress is not None:
        total_chars = sum(len(line) for line in log) or 1
        file_size = progress.file_size
        consumed = 0
        next_report = _PROGRESS_STRIDE
    for line in log:
        if JSON_PREFIX in line:
            _handle_json_line(line, parse_state, header=curr_lines[0] if curr_lines else None)
        
        if line.startswith("[") and len(curr_lines) > 0:
            parse_state.log_lines.append(LogEvent.parse(''.join(curr_lines)))
            curr_lines = []
        
        curr_lines.append(line)
        if progress is not None:
            consumed += len(line)
            if consumed >= next_report:
                progress.file_pos(consumed * file_size // total_chars)
                next_report = consumed + _PROGRESS_STRIDE
    
    if len(curr_lines) > 0:
        parse_state.log_lines.append(LogEvent.parse(''.join(curr_lines)))

def _log_files(logs_dir: Path) -> List[Path]:
    """Rotated ``featherlog.NNN.gz`` files first, then the live log."""
    def sort_key(path: Path) -> Tuple[int, Union[int, str]]:
        parts = path.name.split(".")
        if path.suffix == ".gz" and len(parts) >= 3 and parts[-2].isdigit():
            return (0, int(parts[-2]))
        return (1, path.name)

    return sorted((f for f in logs_dir.iterdir() if f.is_file()), key=sort_key)


def _parse_logs_dir(logs_dir: Path, parse_state: ParsedLogs) -> None:
    """Parses a logs directory."""
    if not logs_dir.exists():
        raise FileNotFoundError(f"Logs directory not found: {logs_dir}")
    
    files = _log_files(logs_dir)
    if len(files) == 0:
        raise FileNotFoundError(f"No files found in logs directory: {logs_dir}")

    lines: List[str] = []
    total_size = 0
    for file in files:
        total_size += file.stat().st_size
        opener = gzip.open if file.suffix == ".gz" else open
        with opener(file, "rt") as f:
            lines.extend(f)
    progress = parse_state._progress
    if progress is not None and total_size:
        progress.begin_file(total_size, "text log")
    try:
        _parse_single_log_file(lines, parse_state)
    finally:
        if progress is not None and total_size:
            progress.end_file()


class _TruncatedRecord(ValueError):
    """A file ends inside a record: a run killed mid-write (an e-stop, a Ctrl-C). The records before it are parsed."""


def _parse_bin_dir(directory: Path, what: str, parse_file: Callable[[bytes, ParsedLogs], None],
                   parse_state: ParsedLogs) -> None:
    """Parses every ``.bin`` file of a recording directory in name order. A file cut off inside its last record is
    kept up to there, with a warning: every run that is killed leaves one (RC-125)."""
    if not directory.exists():
        raise FileNotFoundError(f"{what} directory not found: {directory}")
    files = sorted(f for f in directory.iterdir() if f.is_file() and f.suffix == ".bin")
    if len(files) == 0:
        raise FileNotFoundError(f"No {what} files found in: {directory}")
    progress = parse_state._progress
    for file in files:
        if progress is not None:
            progress.begin_file(file.stat().st_size, what)
        try:
            parse_file(file.read_bytes(), parse_state)
        except _TruncatedRecord as err:
            warning(f"{what} file {file.name} is cut off ({err}): the run was killed mid-write; its records up to "
                    "there are kept")
        finally:
            if progress is not None:
                progress.end_file()


def _parse_candump_file(data: bytes, parse_state: ParsedLogs) -> None:
    """Parses a candump file."""
    timestamp_offset = parse_state.json_state['logging_init']["monotonic_time"]
    entry_size = CandumpTelemetry._STRUCT.size

    whole = len(data) - len(data) % entry_size
    progress = parse_state._progress
    next_report = _PROGRESS_STRIDE
    for i in range(0, whole, entry_size):
        if progress is not None and i >= next_report:
            progress.file_pos(i)
            next_report = i + _PROGRESS_STRIDE
        # Skip stale ring-buffer frames from a prior run (pre-clear-on-init firmware).
        timestamp_ns = CandumpTelemetry._STRUCT.unpack_from(data, i)[-1]
        if timestamp_ns / 1e9 < timestamp_offset:
            continue
        parse_state.candump.append(CandumpLine.parse(data[i:i + entry_size], timestamp_offset))
    if whole != len(data):
        raise _TruncatedRecord(f"{len(data) - whole} bytes of a {entry_size}-byte entry at offset {whole}")


def _parse_candump_dir(candump_dir: Path, parse_state: ParsedLogs) -> None:
    """Parses a candump directory."""
    _parse_bin_dir(candump_dir, "candump", _parse_candump_file, parse_state)


def _telemetry_channels(telem_meta: Dict[str, Any]) -> Tuple[Dict[int, str], Dict[int, Tuple[str, int]]]:
    """Index to name, and index to ``(struct format, size)``.

    Oldest logs store ``telemetries`` as ``{name: {dtype, capacity}}`` plus ``name_to_idx``. Later ones store a list
    of ``{dtype, capacity}`` in index order, with no names (the channels are ``channel_N``); current logs add
    ``names``, one ``owner.PARAMETER`` per index.
    """
    telemetries = telem_meta["telemetries"]
    idx_to_name: Dict[int, str]
    dtype_by_idx: Dict[int, str]
    if isinstance(telemetries, dict):
        name_to_idx: Dict[str, int] = telem_meta["name_to_idx"]
        idx_to_name = {idx: name for name, idx in name_to_idx.items()}
        dtype_by_idx = {name_to_idx[name]: info["dtype"] for name, info in telemetries.items()}
    else:
        names = telem_meta.get("names", [f"channel_{i}" for i in range(len(telemetries))])
        idx_to_name = dict(enumerate(names))
        dtype_by_idx = {i: info["dtype"] for i, info in enumerate(telemetries)}

    idx_to_struct: Dict[int, Tuple[str, int]] = {}
    for idx, dtype_name in dtype_by_idx.items():
        try:
            idx_to_struct[idx] = _DTYPE_NAME_TO_STRUCT_INFO[dtype_name]
        except KeyError:
            raise ValueError(f"Unknown telemetry dtype {dtype_name!r}") from None
    return idx_to_name, idx_to_struct


def _parse_telemetry_file(data: bytes, parse_state: ParsedLogs) -> None:
    """Parses a telemetry monitoring file (see TelemetryDataWriter)."""
    telem_meta = parse_state.json_state['telemetry']
    idx_to_name, idx_to_struct = _telemetry_channels(telem_meta)
    timestamp_offset = parse_state.json_state['logging_init']["monotonic_time"]

    def _name_parts(name: str) -> Tuple[str, str]:
        parts = name.split(".", 1)
        return (parts[0], parts[1]) if len(parts) == 2 else ("", parts[0])

    split_names = [_name_parts(name) for name in idx_to_name.values()]
    maxlen_act = max(len(act) for act, _ in split_names)
    maxlen_param = max(len(param) for _, param in split_names)

    pos = 0
    header_size = _TelemDataWriterStruct.size
    progress = parse_state._progress
    next_report = _PROGRESS_STRIDE

    while pos < len(data):
        if pos + header_size > len(data):
            raise _TruncatedRecord(f"batch header at offset {pos}: need {header_size} bytes, have {len(data) - pos}")

        # Get the next timestamp and number of updates
        curr_timestamp, num_updates = _TelemDataWriterStruct.unpack_from(data, pos)
        pos += header_size
        if num_updates <= 0:
            # A killed run's file is often padded with zeros out to a block boundary. That is the end of the
            # recording, not a batch. A zero count with anything after it is a corrupt file.
            if curr_timestamp == 0.0 and not any(data[pos - header_size:]):
                break
            raise ValueError(f"Invalid num_updates={num_updates} at batch offset {pos - header_size}")

        batch_ts = Timestamp.from_seconds(curr_timestamp - timestamp_offset)

        # Iterate through each update in the batch
        for _ in range(num_updates):
            if pos + GetTelemetrySingleTelemetryHeader._STRUCT.size > len(data):
                raise _TruncatedRecord(f"update header at offset {pos}")

            # Get the next telemetry index and number of elements, and make sure they're valid
            tid, n_elems = GetTelemetrySingleTelemetryHeader._STRUCT.unpack_from(data, pos)
            pos += GetTelemetrySingleTelemetryHeader._STRUCT.size
            if tid not in idx_to_name:
                raise ValueError(f"Unknown telemetry index: {tid}")
            if n_elems <= 0:
                raise ValueError(f"Invalid n_elems={n_elems} for telemetry index {tid}")

            # Get all the metadata info (name, struct fmt, struct size), and end position
            name = idx_to_name[tid]
            struct_fmt, struct_size = idx_to_struct[tid]
            end_pos = pos + n_elems * struct_size
            if end_pos > len(data):
                raise _TruncatedRecord(f"values of {name!r} at offset {pos}: need {n_elems * struct_size} bytes")

            # Unpack each value individually and add it as an update
            # If it is a timestamp, convert it to a Timestamp object
            for v in struct.unpack(f"<{n_elems}{struct_fmt}", data[pos:end_pos]):
                v = Timestamp.from_seconds(v - timestamp_offset) if name.endswith(TIMESTAMP_SUFFIX) else v
                parse_state.telemetry_updates.append(TelemetryUpdate.parse(
                    tid=tid,
                    name=name,
                    value=v,
                    timestamp=batch_ts,
                    maxlen_act=maxlen_act,
                    maxlen_param=maxlen_param,
                ))
            pos = end_pos
            if progress is not None and pos >= next_report:
                progress.file_pos(pos)
                next_report = pos + _PROGRESS_STRIDE

def _parse_telemetry_dir(telemetry_dir: Path, parse_state: ParsedLogs) -> None:
    """Parses a telemetry directory."""
    # Make sure we know the mapping of telemetry index -> name
    if 'telemetry' not in parse_state.json_state or 'telemetries' not in parse_state.json_state['telemetry']:
        raise ValueError("Telemetry metadata not found in logging output")
    _parse_bin_dir(telemetry_dir, "telemetry", _parse_telemetry_file, parse_state)


def _parse_teensy_message_file(data: bytes, parse_state: ParsedLogs) -> None:
    """Parses a teensy message file."""
    timestamp_offset = parse_state.json_state['logging_init']["monotonic_time"]
    actuator_id_to_name = parse_state.json_state['actuator_id_to_name']

    pos = 0
    header_size = _TeensyMessageDataWriterStruct.size
    skipped_opcodes: Set[int] = set()
    progress = parse_state._progress
    next_report = _PROGRESS_STRIDE
    while pos < len(data):
        if pos + header_size > len(data):
            raise _TruncatedRecord(f"message header at offset {pos}: need {header_size} bytes, have {len(data) - pos}")
        
        timestamp, direction, message_id, opcode, payload_len = _TeensyMessageDataWriterStruct.unpack_from(data, pos)
        # Block-alignment padding: a zero header and zeros through the end of the file.
        if timestamp == 0.0 and direction == 0 and message_id == 0 and opcode == 0 and payload_len == 0 \
                and not any(data[pos:]):
            break
        pos += header_size

        if pos + payload_len > len(data):
            raise _TruncatedRecord(f"payload at offset {pos}: need {payload_len} bytes, have {len(data) - pos}")
        
        payload = data[pos:pos + payload_len]
        pos += payload_len
        if progress is not None and pos >= next_report:
            progress.file_pos(pos)
            next_report = pos + _PROGRESS_STRIDE
        try:
            message = TeensyMessage.parse(
                timestamp - timestamp_offset, direction, message_id, opcode, payload, actuator_id_to_name
            )
        except ValueError as err:
            # A board built from newer firmware can log opcodes this SDK's enum does not have yet.
            if opcode not in skipped_opcodes:
                warning(f"skipping teensy opcode {opcode} ({err})")
                skipped_opcodes.add(opcode)
            continue
        parse_state.teensy_messages.append(message)

def _parse_teensy_message_dir(teensy_message_dir: Path, parse_state: ParsedLogs) -> None:
    """Parses a teensy message directory."""
    _parse_bin_dir(teensy_message_dir, "teensy message", _parse_teensy_message_file, parse_state)


def _parse_perfmon_file(data: bytes, parse_state: ParsedLogs) -> None:
    """Parses a perfmon file."""
    timestamp_offset = parse_state.json_state['logging_init']["monotonic_time"]

    header_reserved, header_size = _PerfmonHeaderStruct.unpack_from(data)
    header = data[_PerfmonHeaderStruct.size:header_size + _PerfmonHeaderStruct.size]
    perf_names = pickle.loads(header)
    idx_to_name = {idx: name for name, idx in perf_names.items()}

    parse_state.perfmon_names.update(idx_to_name.values())

    pos = header_reserved + _PerfmonHeaderStruct.size
    progress = parse_state._progress
    next_report = _PROGRESS_STRIDE
    while pos < len(data):
        if pos + _PerfmonChunkHeaderStruct.size > len(data):
            raise _TruncatedRecord(f"chunk header at offset {pos}: need {_PerfmonChunkHeaderStruct.size} bytes, "
                                   f"have {len(data) - pos}")

        n_elems, = _PerfmonChunkHeaderStruct.unpack_from(data, pos)
        pos += _PerfmonChunkHeaderStruct.size
        if n_elems <= 0:
            raise ValueError(f"Invalid n_elems={n_elems} at perfmon chunk offset {pos - _PerfmonChunkHeaderStruct.size}")

        # [inds: uint16 * n][times: float32 * n][timestamps: float64 * n]
        inds_nbytes = n_elems * 2
        times_nbytes = n_elems * 4
        timestamps_nbytes = n_elems * 8
        chunk_nbytes = inds_nbytes + times_nbytes + timestamps_nbytes
        if pos + chunk_nbytes > len(data):
            raise _TruncatedRecord(f"chunk at offset {pos}: need {chunk_nbytes} bytes for {n_elems} elems, "
                                   f"have {len(data) - pos}")

        inds = np.frombuffer(data, dtype="<u2", count=n_elems, offset=pos)
        pos += inds_nbytes
        times = np.frombuffer(data, dtype="<f4", count=n_elems, offset=pos)
        pos += times_nbytes
        timestamps = np.frombuffer(data, dtype="<f8", count=n_elems, offset=pos)
        pos += timestamps_nbytes
        if progress is not None and pos >= next_report:
            progress.file_pos(pos)
            next_report = pos + _PROGRESS_STRIDE

        for ind, duration, ts in zip(inds, times, timestamps):
            ind = int(ind)
            if ind not in idx_to_name:
                raise ValueError(f"Unknown perfmon event index: {ind}")
            parse_state.perfmon_events.append(PerfmonEvent(
                timestamp=Timestamp.from_seconds(float(ts) - timestamp_offset),
                name=idx_to_name[ind],
                duration=float(duration),
            ))

def _parse_perfmon_dir(perfmon_dir: Path, parse_state: ParsedLogs) -> None:
    """Parses a perfmon directory."""
    _parse_bin_dir(perfmon_dir, "perfmon", _parse_perfmon_file, parse_state)


def parse_events(log_dir: Union[str, Path]) -> List[Event]:
    """The events of a run (`log_event()` lines), in order, from its text logs only: fast enough for a notebook or a
    diagnostics publisher while the robot runs; `parse_log_dir()` also decodes the binary recordings."""
    parse_state = ParsedLogs(Path(log_dir))
    _parse_logs_dir(Path(log_dir) / _LOGGING_LOGS_DIRNAME, parse_state)
    parse_state.events.sort(key=lambda x: x.t)
    return parse_state.events


# How often a parser reports its byte position. Fine enough for a moving ETA, coarse enough that the
# report itself is not the cost of the scan.
_PROGRESS_STRIDE = 64 * 1024


class _ParseProgress:
    """Byte progress for one `parse_log_dir` call. `tqdm` draws the bar and the remaining time."""

    def __init__(self, total: int, bar: Any = None) -> None:
        if bar is None:
            bar = _notebook_or_terminal_bar(total)
        self._bar = bar
        self._total = total
        self._accounted = 0
        self._shown = 0
        self._file_base = 0
        self._file_size = 0
        self._stage = ""

    @property
    def file_size(self) -> int:
        return self._file_size

    def set_stage(self, stage: str) -> None:
        if stage != self._stage:
            self._stage = stage
            self._bar.set_description(stage)

    def begin_file(self, size: int, stage: str) -> None:
        self._file_base = self._accounted
        self._file_size = size
        self.set_stage(stage)

    def file_pos(self, pos: int) -> None:
        absolute = self._file_base + min(max(pos, 0), self._file_size)
        self._show(absolute)

    def end_file(self) -> None:
        self._accounted = self._file_base + self._file_size
        self._show(self._accounted)

    def finish(self) -> None:
        self._show(self._total)

    def close(self) -> None:
        self._bar.close()

    def _show(self, absolute: int) -> None:
        if absolute <= self._shown:
            return
        self._bar.update(absolute - self._shown)
        self._shown = absolute


def _notebook_or_terminal_bar(total: int) -> Any:
    """A tqdm bar: the notebook widget when this is a kernel, otherwise a terminal bar."""
    import sys
    try:
        ipython = sys.modules["IPython"].get_ipython()
        if ipython is not None and "IPKernelApp" in ipython.config:
            from tqdm.notebook import tqdm
            return tqdm(total=total, desc="logs", unit="B", unit_scale=True, unit_divisor=1024, mininterval=0.2)
    except Exception:
        pass
    from tqdm import tqdm
    return tqdm(total=total, desc="logs", unit="B", unit_scale=True, unit_divisor=1024, mininterval=0.2)


def _recording_bytes(log_dir: Path) -> int:
    """Bytes `parse_log_dir` will walk: the text log plus every monitoring `.bin`."""
    total = 0
    logs_dir = log_dir / _LOGGING_LOGS_DIRNAME
    if logs_dir.exists():
        total += sum(f.stat().st_size for f in _log_files(logs_dir))
    monitoring = log_dir / _MONITORING_DIRNAME
    for name in (_CANDUMP_DIRNAME, _TELEMETRY_DIRNAME, _TEENSY_MESSAGE_DIRNAME, _PERFMON_DIRNAME):
        directory = monitoring / name
        if not directory.exists():
            continue
        total += sum(f.stat().st_size for f in directory.iterdir() if f.is_file() and f.suffix == ".bin")
    return total


def parse_log_dir(log_dir: Union[str, Path], progress: bool = True) -> ParsedLogs:
    """Parses a log directory.

    With `progress` (the default), a bar advances by bytes read and shows how long is left. The stages are the
    text log, then candump, telemetry, teensy messages, and perfmon.
    """
    log_dir = Path(log_dir)
    parse_state = ParsedLogs(log_dir)

    logs_dir = log_dir / _LOGGING_LOGS_DIRNAME
    candump_dir = log_dir / _MONITORING_DIRNAME / _CANDUMP_DIRNAME
    telemetry_dir = log_dir / _MONITORING_DIRNAME / _TELEMETRY_DIRNAME
    teensy_message_dir = log_dir / _MONITORING_DIRNAME / _TEENSY_MESSAGE_DIRNAME
    perfmon_dir = log_dir / _MONITORING_DIRNAME / _PERFMON_DIRNAME

    bar: Optional[_ParseProgress] = None
    if progress:
        total = _recording_bytes(log_dir)
        if total > 0:
            try:
                bar = _ParseProgress(total)
            except ImportError:
                warning("tqdm is not installed, so this parse has no progress bar (`pip install tqdm`)")
    parse_state._progress = bar
    try:
        _parse_logs_dir(logs_dir, parse_state)

        # Convert IDs to ints after logs are parsed — JSON object keys are always strings.
        if "actuator_id_to_name" in parse_state.json_state:
            parse_state.json_state['actuator_id_to_name'] = {
                int(k): v for k, v in parse_state.json_state['actuator_id_to_name'].items()
            }

        if candump_dir.exists():
            _parse_candump_dir(candump_dir, parse_state)
        if telemetry_dir.exists():
            _parse_telemetry_dir(telemetry_dir, parse_state)
        if teensy_message_dir.exists():
            _parse_teensy_message_dir(teensy_message_dir, parse_state)
        if perfmon_dir.exists():
            _parse_perfmon_dir(perfmon_dir, parse_state)

        if bar is not None:
            bar.set_stage("sorting")
            bar.finish()
        parse_state.finalize()
    finally:
        parse_state._progress = None
        if bar is not None:
            bar.close()
    return parse_state


def select_and_parse_logs(
    selection: Union[int, str, Path], main_logs_dir: Optional[Union[str, Path]] = None, progress: bool = True
) -> ParsedLogs:
    """Selects a log directory and parses it.

    Args:
        selection: Can be an integer or string:
            - ``int``: The index of the set of logs in the list of available logs in the main logs directory. Can be
              negative to index from the end.
            - ``str``: The name of the log directory, relative to the main logs directory.
        main_logs_dir: The main logs directory. If not provided, the main logs directory will be the default main
            logs directory that feathersdk uses.
        progress: Show a bar with how long the parse has left. On by default.

    Returns:
        A ParsedLogs object containing the parsed logs.
    """
    main_logs_dir = Path(main_logs_dir) if main_logs_dir is not None else get_logs_dir()
    return parse_log_dir(select_log_dir_path(main_logs_dir, selection), progress=progress)
