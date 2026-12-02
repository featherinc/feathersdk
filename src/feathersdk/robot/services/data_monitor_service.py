import struct
import pickle
import random
import numpy as np
from feathersdk.configs import PyDField
from feathersdk.utils.feathertypes import List, Callable, P, R, Optional, Dict
from feathersdk.utils import FeatherThreadLock, FeatherThread, Abortable, KB, MB, GB, currtime
from feathersdk.utils.constants import _HOT_PATH_SAMPLE_RATE
from feathersdk.robot.robot_module import RobotModule, RobotModuleConfig
from feathersdk.logging.init import _GL_STATE
from feathersdk.utils.feathertypes import TYPE_CHECKING, Path, BinaryIO

if TYPE_CHECKING:
    from feathersdk.robot.robot import FeatherRobot


_PERF_HEADER_SIZE = 8 * KB
"""Size of the performance monitor header in bytes. Pickled size is pretty close to raw string bytes size"""

_PERFMON_DIRNAME = "perfmon"
_CANDUMP_DIRNAME = "candump"
_TELEMETRY_DIRNAME = "telemetry"
_TEENSY_MESSAGE_DIRNAME = "teensy_messages"


def _logging_monitor_dir() -> Path:
    """Directory data-monitor files are written under. Logging must already be initialized."""
    monitoring_dir = _GL_STATE().monitoring_dir
    if monitoring_dir is None:
        raise RuntimeError("Data monitoring requires logging initialized before files can be written.")
    return monitoring_dir


class DataMonitorServiceConfig(RobotModuleConfig):
    """Configuration for the data monitor service."""
    module_name: str = PyDField(default="data_monitor_service")
    """The name of the module."""

    perfmon_enabled: bool = PyDField(default=True)
    """Whether to enable the performance monitor."""
    perfmon_max_size: int = PyDField(default=50_000)
    """The maximum number of performance measurements to store in ring buffer."""
    perfmon_max_file_size: int = PyDField(default=100 * MB)
    """The maximum size of each performance monitor file in bytes."""
    perfmon_max_total_size: int = PyDField(default=1 * GB)
    """The maximum total size of all performance monitor files in bytes."""
    perfmon_op_freq: float = PyDField(default=1.0)
    """The frequency at which we write new performance monitor data and check for oversized files."""

    candump_enabled: bool = PyDField(default=True)
    """Whether to enable the candump writer."""
    candump_max_file_size: int = PyDField(default=100 * MB)
    """The maximum size of each candump file in bytes."""
    candump_max_total_size: int = PyDField(default=1 * GB)
    """The maximum total size of all candump files in bytes."""
    candump_op_freq: float = PyDField(default=1.0)
    """The frequency at which we will check for oversized files and delete old files, in Hz."""

    telemetry_enabled: bool = PyDField(default=True)
    """Whether to enable the telemetry writer."""
    telemetry_max_file_size: int = PyDField(default=100 * MB)
    """The maximum size of each telemetry file in bytes."""
    telemetry_max_total_size: int = PyDField(default=1 * GB)
    """The maximum total size of all telemetry files in bytes."""
    telemetry_op_freq: float = PyDField(default=1.0)
    """The frequency at which we will check for oversized files and delete old files, in Hz."""

    teensy_message_enabled: bool = PyDField(default=True)
    """Whether to enable the teensy message writer."""
    teensy_message_max_file_size: int = PyDField(default=100 * MB)
    """The maximum size of each teensy message file in bytes."""
    teensy_message_max_total_size: int = PyDField(default=1 * GB)
    """The maximum total size of all teensy message files in bytes."""
    teensy_message_op_freq: float = PyDField(default=1.0)
    """The frequency at which we will check for oversized files and delete old files, in Hz."""


class DataMonitorService(RobotModule[DataMonitorServiceConfig]):
    """A service that monitors robot data."""

    def __init__(self, config: DataMonitorServiceConfig, robot: 'FeatherRobot') -> None:
        super().__init__(config, robot)

        # Initialize the performance monitor if enabled.
        if self.config.perfmon_enabled:
            _PERFMON._monitor_init(
                monitor_dir=_logging_monitor_dir() / _PERFMON_DIRNAME,
                max_file_size=self.config.perfmon_max_file_size,
                max_total_size=self.config.perfmon_max_total_size,
                op_freq=self.config.perfmon_op_freq,
                perf_max_size=self.config.perfmon_max_size,
            )
        
        # Initialize the candump writer if enabled.
        self.candump_writer = CandumpDataWriter(
            monitor_dir=_logging_monitor_dir() / _CANDUMP_DIRNAME,
            max_file_size=self.config.candump_max_file_size,
            max_total_size=self.config.candump_max_total_size,
            op_freq=self.config.candump_op_freq,
        ) if self.config.candump_enabled else None

        # Initialize the telemetry writer if enabled.
        self.telemetry_writer = TelemetryDataWriter(
            monitor_dir=_logging_monitor_dir() / _TELEMETRY_DIRNAME,
            max_file_size=self.config.telemetry_max_file_size,
            max_total_size=self.config.telemetry_max_total_size,
            op_freq=self.config.telemetry_op_freq,
        ) if self.config.telemetry_enabled else None

        # Initialize the teensy message writer if enabled.
        self.teensy_message_writer = TeensyMessageDataWriter(
            monitor_dir=_logging_monitor_dir() / _TEENSY_MESSAGE_DIRNAME,
            max_file_size=self.config.teensy_message_max_file_size,
            max_total_size=self.config.teensy_message_max_total_size,
            op_freq=self.config.teensy_message_op_freq,
        ) if self.config.teensy_message_enabled else None
    
    def _abort_impl(self) -> None:
        """Abort the performance monitor, and other writers if enabled."""
        _PERFMON.abort()
        if self.candump_writer is not None:
            self.candump_writer.abort()
        if self.telemetry_writer is not None:
            self.telemetry_writer.abort()
        if self.teensy_message_writer is not None:
            self.teensy_message_writer.abort()


class MonitorBinaryFileWriter(Abortable):
    """A class that writes binary files for monitoring.
    
    Handles the writing of binary files for monitoring, switching to new files when the current file is full, and
    deleting old files when the total size of the files exceeds the maximum size.

    Parameters
    ----------
    monitor_dir : Path
        The directory to write the binary files to, and continually check size of (deleting oldest files if necessary).
    max_file_size : int
        The maximum size of each file in bytes. We will write until we have written >= this number of bytes, then
        switch to the next file. This will not be strictly enforced, as we only check for oversized files at a rate of
        `op_freq` Hz.
    max_total_size : int
        The maximum total size of all files (for this monitor) in bytes. We will delete the oldest file(s) if the total
        size of all files in the `monitor_dir` exceeds this value. This will not be strictly enforced, as we only check
        for oversized files at a rate of `op_freq` Hz. We will only delete files that we wrote ourselves in
        this class. We will never delete the currently active file.
    op_freq : float
        The frequency at which we will check for oversized files and delete old files, in Hz.
    """
    def __init__(self, monitor_dir: Path, max_file_size: int, max_total_size: int, op_freq: float) -> None:
        Abortable.__init__(self)
        self._monitor_dir = monitor_dir
        self._monitor_dir.mkdir(parents=True, exist_ok=True)
        self._max_file_size = max_file_size
        self._max_total_size = max_total_size

        self._lock = FeatherThreadLock(f"monitor_bfw_{self._monitor_dir.name}")

        self._curr_file_idx: int = 0
        self._curr_file_size: int = 0

        new_path = self._get_current_file_path()
        self._curr_open_file: BinaryIO = open(new_path, "wb")
        self._all_files: List[Path] = [new_path]

        self._thread = FeatherThread(
            self._thread_step, 
            name=f"monitor_bfw_{self._monitor_dir.name}",
            operating_frequency=op_freq,
        ).start()
    
    def _get_current_file_path(self) -> Path:
        """Get the path of the current file."""
        return self._monitor_dir / f"{self._curr_file_idx:06d}.bin"
    
    def _open_new_file(self) -> BinaryIO:
        """Open a new file for writing. Returns the last open file. Assumes we have the lock."""
        last_open_file = self._curr_open_file

        self._curr_file_idx += 1
        new_path = self._get_current_file_path()
        self._curr_open_file = open(new_path, "wb")
        self._curr_file_size = 0
        self._all_files.append(new_path)

        return last_open_file
    
    def _check_delete_old_files(self) -> None:
        """Check if the total size of the files exceeds the maximum total size, and delete the oldest file(s) if so."""
        all_files = [file for file in self._monitor_dir.iterdir() if file.is_file()]
        total_size = sum(file.stat().st_size for file in all_files)

        while total_size > self._max_total_size and len(self._all_files) > 1:  # Never delete the currently active file.
            oldest_file = self._all_files.pop(0)
            total_size -= oldest_file.stat().st_size
            oldest_file.unlink()
    
    def _thread_step(self) -> None:
        """Step the thread, checking if we need to switch to the next file or delete old files."""
        last_open_file = None
        with self._lock:
            if self._curr_file_size >= self._max_file_size:
                last_open_file = self._open_new_file()
        
        if last_open_file is not None:
            last_open_file.flush()
            last_open_file.close()

        self._check_delete_old_files()
    
    def write(self, data: bytes, _internal_write: bool = False) -> None:
        """Write the given data to the current file.
        
        Args:
            data: The data to write.
            _internal_write: If True, will allow writes during abort() (but not after abort_completed())
        """
        if _internal_write:
            self.assert_not_abort_completed()
        else:
            self.assert_not_aborted()
        
        with self._lock:
            self._curr_open_file.write(data)
            self._curr_file_size += len(data)
    
    def _abort_impl(self) -> None:
        """Abort the thread and close the current file."""
        try:
            self._thread.terminate(block=True)
        finally:
            with self._lock:
                self._curr_open_file.close()


##########################
# Performance Monitoring #
##########################


_PerfmonHeaderStruct = struct.Struct("<II")
"""Struct for reading the perfmon header."""

_PerfmonChunkHeaderStruct = struct.Struct("<I")
"""Struct for reading the perfmon chunk header."""


class PerfmonDataWriter(MonitorBinaryFileWriter):
    """Every _thread_step, checks the performance monitor data and writes it
    
    Each perfmon data file will look like:
        [header_reserved: uint32_le][header_size: uint32_le][header][chunk_1][chunk_2][...][chunk_n]

    Where `header` is a chunk of `header_reserved` bytes at the start of the file (after the `header_reserved` and 
    `header_size` values), the first `header_size` bytes of which contains a pickled dictionary mapping string event 
    names to their integer indices.
    
    Each `chunk` is a chunk of data written each _thread_step of this class containing:
        [n_elems: uint32_le][inds: uint16_le * n_elems][times: float32 * n_elems][timestamps: float64 * n_elems]
    
    That is, each chunk starts with the number of elements in the chunk (always > 0), followed by 3 arrays of the same 
    length containing the indices (within the header dictionary) of the event names, the times it took to execute the 
    event, and the timestamps of the event (at the end of the event execution).

    NOTE: this class will dynamically update the header when the number of events in the performance monitor changes. It
    assumes that we can never remove events from the performance monitor.

    NOTE: the function execution times are stored as float32. So, we can only exactly store 2**24 - 1 nanoseconds of 
    execution times (~16 milliseconds). However, since python is python, we already don't actually have nanosecond-level
    accuracy. In reality, we probably only have on the order of microsecond-level accuracy, in which case we can store
    ~16 seconds of execution times perfectly. After this, we start to lose precision little by little. I doubt we will
    ever actually need this level of accuracy, so I'd rather save the space to store more data.

    Parameters
    ----------
    monitor_dir : Path
        The directory to write the binary files to, and continually check size of (deleting oldest files if necessary).
    max_file_size : int
        The maximum size of each file in bytes. We will write until we have written >= this number of bytes, then
        switch to the next file. This will not be strictly enforced, as we only check for oversized files at a rate of
        `op_freq` hz.
    max_total_size : int
        The maximum total size of all files (for this monitor) in bytes. We will delete the oldest file(s) if the total
        size of all files in the `monitor_dir` exceeds this value. This will not be strictly enforced, as we only check
        for oversized files at a rate of `op_freq` hz. We will only delete files that we wrote ourselves in
        this class. We will never delete the currently active file.
    op_freq : float
        The frequency at which we will write new perfmon data and check for oversized files and delete old files.
    perf_max_size : int
        The maximum number of performance measurements to store in ring buffer.
    """
    def __init__(self) -> None:
        self._initialized = False
        self._perf_names: Dict[str, int] = {}  # Allow global functions to still register themselves in perf monitor
        # Delay initialization until the data monitor initializes

    def _monitor_init(
        self, monitor_dir: Path, max_file_size: int, max_total_size: int, op_freq: float, perf_max_size: int
    ) -> None:
        self._last_header_n_events: int = 0

        # Perfmon data storage
        self._perf_max_size = perf_max_size
        self._perf_inds = np.empty(self._perf_max_size, dtype=np.uint16)
        self._perf_times = np.empty(self._perf_max_size, dtype=np.float32)
        self._perf_timestamps = np.empty(self._perf_max_size, dtype=np.float64)
        self._perf_start_idx = 0
        self._perf_end_idx = 0

        super().__init__(monitor_dir, max_file_size, max_total_size, op_freq)
        self._initialized = True
    
    def insert_perfmon_data(self, func_idx: int, time: float, timestamp: float) -> None:
        """Insert a performance measurement into the performance monitor."""
        if not self._initialized:
            return
        
        self._perf_inds[self._perf_end_idx] = func_idx
        self._perf_times[self._perf_end_idx] = time
        self._perf_timestamps[self._perf_end_idx] = timestamp
        self._perf_end_idx = (self._perf_end_idx + 1) % self._perf_max_size

        if self._perf_end_idx == self._perf_start_idx:  # We've wrapped around the ring buffer and overflowed.
            self._perf_start_idx = (self._perf_start_idx + 1) % self._perf_max_size
    
    def get_perftime_event_idx(self, event_name: str, require_new: bool = False) -> int:
        """Get the index of an event in the performance monitor.
        
        Args:
            event_name: The name of the event.
            require_new: If True, will raise an error if the event is already registered in the performance monitor.
        """
        if event_name in self._perf_names:
            if require_new:
                raise ValueError(f"Event/Function `{event_name}` already registered in the performance monitor")
            return self._perf_names[event_name]
        else:
            new_idx = len(self._perf_names)
            if new_idx > 65535:  # Just in case, doubt we would ever get close to the limit
                raise ValueError(f"Too many events registered in the performance monitor: {new_idx} > 65535")
            
            self._perf_names[event_name] = new_idx
            return new_idx

    def _open_new_file(self) -> BinaryIO:
        """Open a new file and force the header to be rewritten into it."""
        self._last_header_n_events = 0
        return super()._open_new_file()
    
    def _write_header(self) -> None:
        """Write the header to the current file. Assumes we have the lock."""
        if len(self._perf_names) == self._last_header_n_events:  # Assume we can never remove events
            return
        self._last_header_n_events = len(self._perf_names)
        
        header_bytes = pickle.dumps(self._perf_names)
        if len(header_bytes) > _PERF_HEADER_SIZE:
            raise ValueError(f"Header size is too large: {len(header_bytes)} bytes > {_PERF_HEADER_SIZE} bytes")

        self._curr_open_file.seek(0)
        self._curr_open_file.write(_PerfmonHeaderStruct.pack(_PERF_HEADER_SIZE, len(header_bytes)))
        self._curr_open_file.write(header_bytes.ljust(_PERF_HEADER_SIZE, b"\0"))
        self._curr_open_file.seek(0, 2)  # Seek back to end of file for subsequent writes.

        # Make sure we know that we have written at least the header to the file.
        self._curr_file_size = max(self._curr_file_size, 8 + _PERF_HEADER_SIZE)  # Include header/reserved sizes

    def _write_perfmon_data(self) -> None:
        """Write the performance monitor data to the current file."""
        # Copy the start/end indices to local variables to avoid race conditions. If we don't have any data, return.
        start_idx, end_idx = self._perf_start_idx, self._perf_end_idx
        if start_idx == end_idx:
            return

        self._write_header()

        n_elems = (end_idx - start_idx) % self._perf_max_size
        self.write(_PerfmonChunkHeaderStruct.pack(n_elems), _internal_write=True)

        for arr in (self._perf_inds, self._perf_times, self._perf_timestamps):
            if start_idx < end_idx:  # Not wrapped around the ring buffer, easy update
                self.write(arr[start_idx:end_idx].tobytes(), _internal_write=True)
            else:  # Wrapped around the ring buffer, need to write two chunks
                self.write(arr[start_idx:].tobytes(), _internal_write=True)
                self.write(arr[:end_idx].tobytes(), _internal_write=True)

        # Advance the ring consumer past the snapshot we just wrote.
        self._perf_start_idx = end_idx

    def _thread_step(self) -> None:
        self._write_perfmon_data()
        super()._thread_step()
    
    def _abort_impl(self) -> None:
        if self._initialized:  # Only abort if we have initialized the performance monitor
            super()._abort_impl()


_PERFMON = PerfmonDataWriter()


def perftime(prefix: Optional[str] = None, sample_rate: float = 1.0) -> Callable[[Callable[P, R]], Callable[P, R]]:
    """Returns a function decorator that performs a function and monitors the monotonic time it takes to execute.
    
    Args:
        prefix: The prefix to add to the event name. Will be added like "<prefix>.<func_name>" if not empty.
        sample_rate: The chance in [0.0, 1.0] of timing and recording the function execution time.
    """
    def decorator(func: Callable[P, R]) -> Callable[P, R]:
        event_name = f"{prefix}.{func.__name__}" if prefix is not None else func.__name__
        func_idx = _PERFMON.get_perftime_event_idx(event_name, require_new=True)

        def wrapped_func(*args: P.args, **kwargs: P.kwargs) -> R:
            if random.random() > sample_rate:
                return func(*args, **kwargs)
            
            start_time = currtime()
            result = func(*args, **kwargs)
            end_time = currtime()
            _PERFMON.insert_perfmon_data(func_idx, end_time - start_time, end_time)

            return result
        return wrapped_func
    
    return decorator


def perftime_insert(event_name: str, time: float, timestamp: Optional[float] = None) -> None:
    """Insert a performance measurement into the performance monitor.
    
    Args:
        event_name: The name of the event.
        time: The time it took to execute the event.
        timestamp: The timestamp of the event. If None, will use the current time.
    """
    func_idx = _PERFMON.get_perftime_event_idx(event_name, require_new=False)
    _PERFMON.insert_perfmon_data(func_idx, time, timestamp if timestamp is not None else currtime())


#########################
# Other Data Monitoring #
#########################


class CandumpDataWriter(MonitorBinaryFileWriter):
    """Writes candump frames to a binary file as a flat stream of packed ``CandumpTelemetry`` entries.

    File layout (no headers between batches):
        [entry_0][entry_1]...[entry_n]

    Each entry is 21 bytes (little-endian, packed), matching Teensy ``CandumpTelemetry``:
        [info: uint8][can_id: uint32][data: uint8[8]][timestamp_ns: uint64]

    Where ``info`` packs: bus (2 bits), sent (1 bit), extended (1 bit), dlc (4 bits),
    and ``timestamp_ns`` is the board-synced monotonic time when the frame was sent or received.
    """

    @perftime(prefix="CandumpDataWriter", sample_rate=_HOT_PATH_SAMPLE_RATE)
    def write(self, data: bytes, _internal_write: bool = False) -> None:
        """Append packed ``CandumpTelemetry`` entry bytes to the current file."""
        super().write(data, _internal_write=_internal_write)


_TelemDataWriterStruct = struct.Struct("<dH")
"""Struct for writing the per-batch telemetry file header.

fields:
- [0] = `float64` timestamp (host monotonic seconds, ``currtime()``)
- [1] = `uint16` num_updates
"""

class TelemetryDataWriter(MonitorBinaryFileWriter):
    """Writes telemetry batches to a binary file.

    File layout (no file-level header; batches concatenated):
        [batch_0][batch_1]...[batch_n]

    Each batch is:
        [f64le timestamp][u16le num_updates][update_0][update_1]...[update_{num_updates-1}]

    Where ``update_i`` matches Teensy ``GetTelemetrySingleTelemetryHeader`` + values:
        [u16le telem_idx][u16le n_elems][n_elems * itemsize bytes]

    ``timestamp`` is host monotonic time when the batch was applied (same epoch as log
    ``currtime()`` / candump after Teensy clock sync). ``payload`` is the Teensy body
    *after* ``GetTelemetryPayloadHeader`` (the ``num_updates`` count is stored separately
    in this batch header, not duplicated inside ``payload``).
    """

    @perftime(prefix="TelemetryDataWriter", sample_rate=_HOT_PATH_SAMPLE_RATE)
    def write_batch(self, timestamp: float, num_updates: int, payload: bytes) -> None:
        """Append one telemetry batch (header + packed updates) to the current file."""
        if num_updates <= 0:
            return
        super().write(_TelemDataWriterStruct.pack(timestamp, num_updates) + payload)


_TeensyMessageDataWriterStruct = struct.Struct("<dBIHH")
"""Struct for writing the per-message teensy message file header.

fields:
- [0] = `float64` timestamp (host monotonic seconds, ``currtime()``)
- [1] = `uint8` direction (0 = received, 1 = sent)
- [2] = `uint32` message_id
- [3] = `uint16` opcode
- [4] = `uint16` payload_len
"""

class TeensyMessageDataWriter(MonitorBinaryFileWriter):
    """Writes teensy host↔board messages to a binary file.

    File layout (no file-level header; messages concatenated):
        [message_0][message_1]...[message_n]

    Each message is:
        [f64le timestamp][u8 direction][u32le message_id][u16le opcode][u16le payload_len][payload]

    ``direction`` is 1 for host→Teensy (sent) and 0 for Teensy→host (received).
    ``opcode`` is the command opcode on TX and the response opcode on RX.
    ``payload`` is the message body only (no ``ClientCommandHeader``).
    """

    @perftime(prefix="TeensyMessageDataWriter", sample_rate=_HOT_PATH_SAMPLE_RATE)
    def write_message(self, timestamp: float, sent: bool, message_id: int, opcode: int, payload: bytes) -> None:
        """Append one teensy message to the current file."""
        if len(payload) > 0xFFFF:
            raise ValueError(f"Teensy message payload too large to log: {len(payload)} > 65535")
        data = _TeensyMessageDataWriterStruct.pack(timestamp, 1 if sent else 0, message_id, opcode, len(payload))
        super().write(data + payload)
