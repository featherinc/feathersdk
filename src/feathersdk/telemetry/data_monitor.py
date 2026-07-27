import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
from feathersdk.utils.feathertypes import *
from feathersdk.utils import FeatherThreadLock, Abortable, FeatherThread, try_log_exc, exponential_timeout, timediff, \
    currtime
from feathersdk.configs import PyDFrozenBaseModel, Configurable, PyDConfigDict, PyDField



def _np_dtype_to_arrow(dtype: NpDtype) -> pa.DataType:
    """Convert a numpy dtype to an Arrow type. Don't allow object type"""
    if dtype is object or dtype == np.dtype("O"):
        raise TypeError(f"Object type is not currently allowed for DataMonitor: {dtype!r}")
    return pa.from_numpy_dtype(np.dtype(dtype))


class DataBlockDtype:
    """A block of data of the same dtype.
    
    Parameters
    ----------
    dtype: ``NpDtype``
        The dtype of the data block
    n_cols: ``int``
        The number of columns of data in the block
    """
    def __init__(self, dtype: NpDtype, n_cols: int) -> None:
        self.dtype = dtype
        self.n_cols = n_cols
    
    def __str__(self) -> str:
        return f"DataBlockDtype[{self.dtype!r}, {self.n_cols}]"
    
    @property
    def itemsize(self) -> int:
        """Get the size of an item in bytes."""
        return int(np.dtype(self.dtype).itemsize) * self.n_cols


DataMonitorDataType = Union[NpDtype, DataBlockDtype]


# Developer note: see playground/justin/timing_tests/tt_data_monitor.py for timing tests. We could in theory use a
# built-in circular buffer instead which would be ~37% faster. However, this could possibly fall victim to race
# conditions, and would be more complex and require (most likely) more memory. I'd rather just rewrite much of this
# code in rust instead of wasting time on it in python.
class DataMonitor(Abortable, ABC):
    """A base class for data monitors. Gathers data and periodically flushes it.

    Has two buffers: active and inactive. The active buffer is the one that is being written to, and the inactive buffer
    is the one that is being flushed to disk. The active buffer is swapped with the inactive buffer when the active
    buffer is full. The swapping is done by the thread calling `append()`, and the flushing is done either periodically
    by a newly spawned flushing thread (only when the inactive buffer has just been swapped and is no longer empty), or
    when the user calls `flush()` (in which case both the active and inactive buffers are flushed).

    This allows us to write to active buffer very quickly, and take longer with io operations in the background.
    
    Parameters
    ----------
    name: ``str``
        The name of the data monitor.
    active_buf: ``Any``
        The active buffer to write to.
    inactive_buf: ``Any``
        The inactive buffer to write to.
    buffer_size: ``int``
        The size of the active and inactive buffers.
    flush_interval: ``float``
        The interval in seconds between flushes.
    """
    def __init__(
        self, 
        name: str, 
        active_buf: Any, 
        inactive_buf: Any, 
        buffer_size: int, 
        flush_interval: float = 0.3
    ) -> None:
        super().__init__()

        from feathersdk.logging.init import _GL_STATE  # Circular import

        if not _GL_STATE().initialized:
            raise RuntimeError("DataMonitor cannot be initialized before logging has been initialized")
        
        self.name = name
        self._active_buf = active_buf
        self._inactive_buf = inactive_buf
        self._buffer_size = buffer_size
        self._active_buf_cnt = 0
        self._inactive_buf_cnt = 0

        self._file_idx = 0
        self.file_path = _GL_STATE().monitoring_dir / f"{self.name}" / f"{self.name}.parquet"
        self.file_path.parent.mkdir(parents=True, exist_ok=True)

        self._swap_lock = FeatherThreadLock(f"DataMonitor-{self.name}")
        self._flush_lock = FeatherThreadLock(f"DataMonitorFlush-{self.name}")
        self._last_flush_time = currtime()
        self._flush_interval = flush_interval
        self._flush_thread = FeatherThread(
            step_target=self._thread_step_func,
            daemon=True,
            name=f"DataMonitorFlusher-{self.name}",
            operating_frequency=1.0 / flush_interval,
            sleep_between_steps=True,
        ).start()
    
    def _abort_impl(self) -> None:
        self._flush_thread.terminate(block=True, timeout=1.0)
        self.flush()
        self._close_impl()
    
    @abstractmethod
    def _close_impl(self) -> None:
        """Abstract method to implement the close logic for the data monitor."""
        ...
    
    def append(self, datapoint: Any) -> None:
        """Append a single datapoint to the data monitor."""
        self.assert_not_aborted()

        with self._swap_lock:
            self._append_impl(datapoint)

            self._active_buf_cnt += 1
            if self._active_buf_cnt == self._buffer_size:
                self._swap_buffers()
    
    def _swap_buffers(self) -> None:
        """Swap the active and inactive buffers."""
        with self._swap_lock:
            # Wait for a short time if we are currently flushing
            try:
                exponential_timeout(timeout=1.0, await_true=lambda: self._inactive_buf_cnt == 0)
            except TimeoutError:
                raise RuntimeError(f"{self} buffer is full while flushing previous buffer")
            
            self._active_buf, self._inactive_buf = self._inactive_buf, self._active_buf
            self._active_buf_cnt, self._inactive_buf_cnt = self._inactive_buf_cnt, self._active_buf_cnt
    
    @abstractmethod
    def _append_impl(self, datapoint: Any) -> None:
        """Abstract method to implement the append logic for the data monitor. No need to modify counts or flush."""
        ...
    
    def _thread_step_func(self) -> None:
        """Thread function to flush the data monitor."""
        with try_log_exc(f"Error in data monitor flush thread for {self}.", log_level="error"):
            flush_active = timediff(self._last_flush_time) >= self._flush_interval
            self._flush_impl_helper(flush_active=flush_active)
    
    def flush(self) -> bool:
        """Flush all data in the data monitor to disk. Returns True if a flush was performed, False otherwise."""
        self._flush_impl_helper(flush_active=True)
    
    def _flush_impl_helper(self, flush_active: bool = False) -> bool:
        """Helper method to flush the data monitor. Returns True if a flush was performed, False otherwise."""
        self.assert_not_abort_completed()  # We may be aborting right now and need to flush
        flushed = False

        with self._flush_lock:
            if self._inactive_buf_cnt > 0:
                self._flush_impl()
                self._inactive_buf_cnt = 0
                flushed = True
            if flush_active and self._active_buf_cnt > 0:
                self._swap_buffers()
                assert (flushed := self._flush_impl_helper(flush_active=False))
        
        if flushed:
            self._last_flush_time = currtime()
        
        return flushed
    
    @abstractmethod
    def _flush_impl(self) -> None:
        """Abstract method to implement the self._inactive_buf flush writing logic for the data monitor. It is
           guaranteed that the inactive buffer is not empty when this method is called."""
        ...
    
    def __str__(self) -> str:
        return f"{self.__class__.__name__}[{self.name}]"


TDataMonitor = TypeVar("TDataMonitor", bound=DataMonitor)
"""Type generic bound to data monitor classes."""


class ParquetDataMonitorConfig(PyDFrozenBaseModel):
    """Configuration for a parquet data monitor."""
    model_config = PyDConfigDict(frozen=True, arbitrary_types_allowed=True)  # Due to numpy dtypes

    name: str
    """The name of the data monitor."""
    column_schema: Sequence[Tuple[str, DataMonitorDataType]]
    """Column names and dtypes. Not named ``schema`` to avoid shadowing Pydantic's ``schema`` API."""
    buffer_size: int = PyDField(default=10000)
    """The number of rows to buffer before forcing a flush to disk."""
    flush_interval: float = PyDField(default=3.0)
    """The interval in seconds between flushes."""


class ParquetDataMonitor(Configurable[ParquetDataMonitorConfig], DataMonitor):
    """A data monitor that writes data to a parquet file."""

    def __init__(self, config: ParquetDataMonitorConfig) -> None:
        if self.config.buffer_size < 1:
            raise ValueError("Buffer size must be at least 1.")
        if len(self.config.column_schema) == 0:
            raise ValueError("Schema must have at least one column.")
        
        self._arrow_schema, act_buf, inact_buf = _build_schema_and_buffers(
            self.config.column_schema, self.config.buffer_size
        )

        DataMonitor.__init__(
            self, 
            name=self.config.name, 
            active_buf=act_buf, 
            inactive_buf=inact_buf, 
            buffer_size=self.config.buffer_size, 
            flush_interval=self.config.flush_interval,
        )

        self._writer = pq.ParquetWriter(str(self.file_path), self._arrow_schema, compression="snappy")
    
    def _close_impl(self) -> None:
        """Close the parquet writer."""
        self._writer.close()

    def _append_impl(self, datapoint: Iterable[Any]) -> None:
        """Datapoint should be an iterable of values in the order of the schema."""
        if len(datapoint) != len(self.config.column_schema):
            raise ValueError(f"{self} expected {len(self.config.column_schema)} values, got {len(datapoint)}")
        
        for i, arg in enumerate(datapoint):
            self._active_buf[i][self._active_buf_cnt] = arg
    
    def _flush_impl(self) -> None:
        """Flush the current inactive buffer to disk."""
        columns = []
        field_idx = 0
        for i in range(len(self.config.column_schema)):
            np_dtype = self.config.column_schema[i][1]

            if isinstance(np_dtype, DataBlockDtype):
                for j in range(np_dtype.n_cols):
                    arrow_dtype = self._arrow_schema[field_idx].type
                    columns.append(pa.array(self._inactive_buf[i][: self._inactive_buf_cnt, j], type=arrow_dtype))
                    field_idx += 1
            else:
                arrow_dtype = self._arrow_schema[field_idx].type
                columns.append(pa.array(self._inactive_buf[i][: self._inactive_buf_cnt], type=arrow_dtype))
                field_idx += 1

        table = pa.table(columns, schema=self._arrow_schema)
        self._writer.write_table(table)


def _build_schema_and_buffers(
    schema: Iterable[Tuple[str, DataMonitorDataType]], buffer_size: int
) -> Tuple[pa.Schema, 'Iterable[np.ndarray]', 'Iterable[np.ndarray]']:
    """Build the schema and buffers for the data monitor."""
    fields = []
    active_buf, inactive_buf = [], []

    for name, dtype in schema:
        if isinstance(dtype, DataBlockDtype):
            fields.extend([pa.field(f"{name}_{i}", _np_dtype_to_arrow(dtype.dtype)) for i in range(dtype.n_cols)])
            active_buf.append(np.empty([buffer_size, dtype.n_cols], dtype=dtype.dtype))
            inactive_buf.append(np.empty([buffer_size, dtype.n_cols], dtype=dtype.dtype))
        else:
            fields.append(pa.field(name, _np_dtype_to_arrow(dtype)))
            active_buf.append(np.empty([buffer_size], dtype=dtype))
            inactive_buf.append(np.empty([buffer_size], dtype=dtype))
    
    return pa.schema(fields), active_buf, inactive_buf

