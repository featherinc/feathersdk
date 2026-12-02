import os
import sys
from datetime import datetime
from feathersdk.utils.feathertypes import (
    Final, PathLike, Union, FlushableStream, Literal, Dict, Optional, Any, Self, Path, Iterable, Set, Type, 
    TracebackType, Callable, P, R,
)
from feathersdk.configs import PyDField, PyDBaseModel, PyDConfigDict, pyd_model_validator
from feathersdk.utils.time import get_matching_wall_currtime_times
from feathersdk.utils.featherthreads import FeatherThreadLock, FeatherThread
from feathersdk.utils.math import KB, MB, GB
from feathersdk.utils.system import register_reset_system_function
from feathersdk.utils.constants import get_logs_dir

from .levels import NOTICE, LoggingLevel
from .loggers import FileLogger, StreamLogger, FeatherLogger, LOG_FILE_NAME, ROSLogger
from .frame_node import FrameLoggingConfig as FrameLoggingConfig, LoggingFrameNode, DisableTagsType


ROOT_FRAME_NAME: Final[str] = ""
"""The name of the root logging frame."""


class LoggingConfig(FrameLoggingConfig):
    """Configuration for logging. Uses `INFO` as the base default level if not set."""
    model_config = PyDConfigDict(arbitrary_types_allowed=True)  # For the `console_out` field, FlushableStream

    disable_file_logging: bool = PyDField(default=False)
    """Whether to disable file logging entirely."""
    disable_console_logging: bool = PyDField(default=False)
    """Whether to disable console logging entirely."""
    log_parent_dir: Optional[PathLike] = PyDField(default=None)
    """The parent directory to store our main log directory in. None uses the logs directory under the Feather root
       (``get_logs_dir()``). We will create a subdirectory within this directory for each logging session, with its name
       being the logging initialization time. Child directories will be created within that to store different types of
       logging data (IE: program logs, data monitoring, performance, etc.)."""
    console_out: Union[FlushableStream[str], Literal["stdout", "stderr"]] = PyDField(default="stdout")
    """The stream to log to the console to. Defaults to stdout. EG: sys.stdout, "stderr", etc."""
    custom_levels: Dict[str, FrameLoggingConfig] = PyDField(default_factory=dict)
    """A dictionary of qualified names of logging frame locations mapped to their logging configurations. All locations
       will use default logging levels of those immediately above them unless overridden by these more specific 
       configurations. You may add locations at different levels, and lower-level (deeper in the qualified name) 
       locations will override higher-level location configurations when present.
       
       Updates will be applied in the order of the dictionary (which is guaranteed to be in order of insertion in
       python), and will be propagated downwards to child nodes."""
    overload_log_cooldown: float = PyDField(default=4.0, ge=0.5, le=30.0)
    """The cooldown period for logging overload warnings to be printed when throttling occurs, in seconds."""
    logging_file_size_check_every: float = PyDField(default=30.0, ge=0.5, le=600.0)
    """How often in seconds to check the size of the log file and compress it if it is too large."""
    max_log_file_size: int = PyDField(default=1 * GB, ge=1 * KB, le=50 * GB)
    """The maximum size of the log file in bytes before it is compressed."""
    log_message_multiline: bool = PyDField(default=True)
    """Whether to put newlines between the long log message prelude and actual message."""
    logging_buffer_size: int = PyDField(default=10000, ge=1000, le=1000000)
    """The maximum number of messages to buffer in memory."""
    logging_buffer_flush_interval: float = PyDField(default=1.0, ge=0.1, le=30.0)
    """The interval in seconds to flush the message buffers to the log files."""
    max_log_directory_size: int = PyDField(default=100 * GB, ge=1 * MB, le=1000 * GB)
    """The maximum size of the log directory in bytes before earliest logs are deleted."""
    log_init_info: bool = PyDField(default=True)
    """Whether to log initialization information. You should probably keep this True unless you are running tests."""
    ros_logger: Optional[Any] = PyDField(default=None, init=False, exclude=True)
    """This should not be set manually, and can instead be set using `set_using_ros_logger()`. Only used internally.
       Used to store the ROS logger so we can log to it directly without formatting. It will be set automatically
       when you call `initialize_feather_system()`."""
    
    def shallow_copy_update_root_defaults(self) -> Self:
        """Set all None fields to their root defaults. Should only be called on the root config object at init time."""
        json_defaults = {
            key: value.json_schema_extra["root_default"] for key, value in self.__class__.model_fields.items() 
            if isinstance(value.json_schema_extra, dict) and "root_default" in value.json_schema_extra
        }
        return self.shallow_copy_update_config(self.model_validate(json_defaults))
    
    @pyd_model_validator(mode="after")
    def validate_log_sizes(self) -> Self:
        if self.max_log_directory_size <= self.max_log_file_size:
            raise ValueError(
                f"`max_log_directory_size={self.max_log_directory_size}` must be greater than "
                f"`max_log_file_size={self.max_log_file_size}`"
            )
        return self
    
    def set_using_ros_logger(self, logger: Any) -> None:
        """Set the logging configuration to use the given ROS logger instead of printing to the console."""
        object.__setattr__(self, "disable_console_logging", True)
        object.__setattr__(self, "ros_logger", logger)


class _GlobalLoggingState(PyDBaseModel):
    """Global state for logging."""
    model_config = PyDConfigDict(arbitrary_types_allowed=True)

    initialized: bool = False
    """Whether logging has been initialized."""
    config: LoggingConfig = PyDField(default=LoggingConfig())
    """The configuration for logging."""
    main_log_dir: Optional[Path] = None
    """The path to the main log directory, containing subdirectories for logs, monitoring, etc."""
    logs_dir: Optional[Path] = None
    """Path to directory containing log files, child of `main_log_dir`."""
    monitoring_dir: Optional[Path] = None
    """Path to directory containing monitoring data, child of `main_log_dir`. None until `init_logging()`."""
    loggers: Dict[str, FeatherLogger] = PyDField(default_factory=dict)
    """A dictionary of all base python logging loggers, keyed by their name."""
    logging_init_time: float = 0.0
    """The monotonic time logging was initialized at, gotten from `get_matching_wall_currtime_times()`."""
    init_wall_time: float = 0.0
    """The wall time logging was initialized at, gotten from `get_matching_wall_currtime_times()`."""
    frame_nodes: Dict[str, LoggingFrameNode] = PyDField(default_factory=dict)
    """A dictionary of all logging frame nodes, keyed by their qualified name."""
    last_overload_log_time: float = 0.0
    """The time the last overload warning was logged at."""
    logging_file_size_check_time: float = 0.0
    """The time the last log file size check was performed at."""
    log_file_path: Optional[Path] = None
    """The path to the current log file. None if file logging is disabled."""
    flushing_thread: Optional[FeatherThread[None]] = None
    """The thread flushing logs to the file and console occasionally."""

    @property
    def root(self) -> LoggingFrameNode:
        """The root node of the logging frame hierarchy."""
        if ROOT_FRAME_NAME not in self.frame_nodes:  # The empty string is the root node
            raise RuntimeError("Logging has not been initialized.")
        return self.frame_nodes[ROOT_FRAME_NAME]
    
    def find_or_create_node(self, name: str) -> LoggingFrameNode:
        """Find the node for the given name. Creates new nodes as needed."""
        if name in self.frame_nodes:
            return self.frame_nodes[name]
        return self.root.find_or_create_node(name)
    
    def _intralog(self, msg: str, *args: Any) -> None:
        """Log an important message generated within logging logic. Bypasses all filtering"""
        msg = "INTRALOG_MESSAGE: " + msg + " ".join(args) + "\n"
        for logger in self.loggers.values():
            logger.log(msg)


__GL_STATE: _GlobalLoggingState = _GlobalLoggingState()
"""The global logging state."""
_LOGGER_LOCK: FeatherThreadLock = FeatherThreadLock("logger")
"""The lock for updating/changing the global logging state."""
_FLUSHING_LOCK: FeatherThreadLock = FeatherThreadLock("flushing_logs")
"""The lock for flushing logs to the file and console."""

_LOGGING_LOGS_DIRNAME = "logs"
"""The name of the directory containing the logging logs."""
_MONITORING_DIRNAME = "monitoring"
"""The name of the directory containing the monitoring data."""


@_LOGGER_LOCK.with_lock
def update_logging_frame_config(name: str, config: FrameLoggingConfig, propagate: bool = True) -> None:
    """Updates the logging frame level, adding it if it doesn't exist.
    
    Args:
        name: The name of the frame to update.
        config: The configuration to update the frame with.
        propagate: Whether to propagate the update downwards to existing child frames. NOTE: This will not propagate
            the `max_rate` or `leniency` to child frames, those must be set manually.
    """
    __GL_STATE.find_or_create_node(name).update_config(config, propagate)


@_LOGGER_LOCK.with_lock
def init_logging(config: LoggingConfig) -> None:
    """Initialize logging with the given config. Can be called multiple times to reinitialize with a new config."""
    from feathersdk.logging.log import notice, log_json  # circular import

    # Reset logging if this is a re-initialization
    was_reinit = __GL_STATE.initialized
    if was_reinit:
        reset_logging()
    
    __GL_STATE.logging_init_time, __GL_STATE.init_wall_time, time_acc = get_matching_wall_currtime_times()
    __GL_STATE.config = config.shallow_copy_update_root_defaults().frozen_copy()

    # Build the logging directories
    filename_time_fmt = datetime.fromtimestamp(__GL_STATE.init_wall_time).strftime('%Y%m%d_%H-%M-%S_%f')
    log_pdir = __GL_STATE.config.log_parent_dir if __GL_STATE.config.log_parent_dir is not None else get_logs_dir()
    main_log_dir = Path(log_pdir) / f'{filename_time_fmt}'
    __GL_STATE.main_log_dir = main_log_dir
    __GL_STATE.logs_dir = main_log_dir / _LOGGING_LOGS_DIRNAME
    __GL_STATE.monitoring_dir = main_log_dir / _MONITORING_DIRNAME
    os.makedirs(__GL_STATE.logs_dir, exist_ok=True)
    os.makedirs(__GL_STATE.monitoring_dir, exist_ok=True)

    # Configure the frame logging levels
    __GL_STATE.frame_nodes[ROOT_FRAME_NAME] = LoggingFrameNode(ROOT_FRAME_NAME, None, __GL_STATE.config)
    for name, conf in __GL_STATE.config.custom_levels.items():
        __GL_STATE.find_or_create_node(name).update_config(conf)

    # Find the console output stream to use
    console_out = __GL_STATE.config.console_out
    if isinstance(console_out, str):
        if console_out == "stdout":
            console_out = sys.stdout
        elif console_out == "stderr":
            console_out = sys.stderr
        else:
            raise ValueError(f"Invalid console output: {console_out}")
    
    # Add the file handler if file logging is enabled
    if not __GL_STATE.config.disable_file_logging:
        __GL_STATE.log_file_path = __GL_STATE.logs_dir / LOG_FILE_NAME
        __GL_STATE.loggers['file'] = FileLogger("file", __GL_STATE.log_file_path, __GL_STATE.config)
    
    # Add the console handler if console logging is enabled
    if not __GL_STATE.config.disable_console_logging:
        __GL_STATE.loggers['console'] = StreamLogger("console", console_out, __GL_STATE.config)
    
    # Add the ROS logger if it is set
    if __GL_STATE.config.ros_logger is not None:
        __GL_STATE.loggers['ros'] = ROSLogger("ros", __GL_STATE.config.ros_logger, __GL_STATE.config)
    
    # Start the flushing thread
    __GL_STATE.flushing_thread = FeatherThread(
        step_target=flush_logs,
        on_abort=flush_logs,
        name="LogFlushingThread", 
        operating_frequency=1.0 / __GL_STATE.config.logging_buffer_flush_interval, 
        sleep_between_steps=True,
    ).start()
    
    __GL_STATE.initialized = True

    if __GL_STATE.config.log_init_info:
        from feathersdk import __version__
        init_str = "re-initialized" if was_reinit else "initialized"
        path_str = __GL_STATE.log_file_path if __GL_STATE.log_file_path is not None else "(file logging disabled)"
        t_str = datetime.fromtimestamp(__GL_STATE.init_wall_time).strftime("%Y-%m-%d %H:%M:%S.%f %Z")
        notice(f"Feathersdk version {__version__} logging {init_str} at {t_str} in file: {path_str}")

        log_json(NOTICE, "logging_init", {
            "reinitialized": was_reinit,
            "version": __version__,
            "wall_time": __GL_STATE.init_wall_time,
            "monotonic_time": __GL_STATE.logging_init_time,
            "accuracy": time_acc,
        })

    flush_logs()


@_LOGGER_LOCK.with_lock
def reset_logging() -> None:
    """Reset logging to the initial state. This will clear all loggers and frame nodes. NOTE: some residual messages may
       still be logged after calling this function if they were being processed by other threads at this time."""
    global __GL_STATE
    if __GL_STATE.flushing_thread is not None:
        __GL_STATE.flushing_thread.terminate(block=True, timeout=1.0)
    __GL_STATE = _GlobalLoggingState()


def _GL_STATE() -> _GlobalLoggingState:
    """Get the global logging state."""
    return __GL_STATE


def logging_initialized() -> bool:
    """Return True if logging has been initialized, False otherwise."""
    return _GL_STATE().initialized


@_FLUSHING_LOCK.with_lock
def flush_logs() -> None:
    """Flush logs to the file and console."""
    for logger in __GL_STATE.loggers.values():
        logger.flush()


class _LoggingOverride:
    """A context manager for overriding the logging configuration for a block of code.
    
    Can be used either as a context manager like `with logging_override(...)` or as a function decorator like 
    `@logging_override(...)`.

    Args:
        console_level: The level to log to console at. Leave unset to use the old value. Set to DISABLE_LOGGING to 
            disable console logging.
        file_level: The level to log to file at. Leave unset to use the old value. Set to DISABLE_LOGGING to disable 
            file logging.
        debug_tags: The tags to filter messages by. Set to `DISABLE_TAGS` to disable filtering. Set to None to use the 
            old value.
        name: Qualified name of the frame to override. Defaults to the root frame. Child frames are still filtered
            through this node when walking parents.
        propagate: If True, copy the override into existing child frames (same as `update_logging_frame_config`).
            `max_rate` / `leniency` throttlers are not updated on children.
    """

    def __init__(
        self,
        console_level: Optional[LoggingLevel] = None,
        file_level: Optional[LoggingLevel] = None,
        debug_tags: Optional[Union[str, Iterable[str], DisableTagsType]] = None,
        name: str = ROOT_FRAME_NAME,
        propagate: bool = False,
    ) -> None:
        self.console_level = console_level
        self.file_level = file_level
        self.name = name
        self.propagate = propagate
        
        self.debug_tags: Optional[Union[Set[str], Literal[False]]] = FrameLoggingConfig._validate_debug_tags(debug_tags)

        self._node: Optional[LoggingFrameNode] = None
        self._old_configs: Optional[Dict[str, FrameLoggingConfig]] = None
    
    @_LOGGER_LOCK.with_lock
    def __enter__(self) -> None:
        if self._old_configs is not None:
            raise RuntimeError("Cannot enter the same logging override context manager multiple times.")
        
        self._node = _GL_STATE().find_or_create_node(self.name)
        self._old_configs = {
            n.qual_name: n.config.model_copy() for n in _logging_override_nodes(self._node, self.propagate)
        }
        self._node.update_config(FrameLoggingConfig(
            console_level=self.console_level,
            file_level=self.file_level,
            debug_tags=self.debug_tags,
        ), propagate=self.propagate)
    
    @_LOGGER_LOCK.with_lock
    def __exit__(
        self, exc_type: Optional[Type[BaseException]], exc_value: Optional[BaseException], tb: Optional[TracebackType]
    ) -> None:
        try:
            if self._old_configs is not None:
                for qual_name, config in self._old_configs.items():
                    _GL_STATE().frame_nodes[qual_name].config = config
        finally:
            self._node = None
            self._old_configs = None
    
    def __call__(self, func: Callable[P, R]) -> Callable[P, R]:
        def wrapped(*args: P.args, **kwargs: P.kwargs) -> R:
            with self:
                return func(*args, **kwargs)
        return wrapped


def _logging_override_nodes(node: LoggingFrameNode, propagate: bool) -> Iterable[LoggingFrameNode]:
    """Yield ``node``, and its descendants when ``propagate`` is True."""
    yield node
    if propagate:
        for child in node.children.values():
            yield from _logging_override_nodes(child, True)


logging_override = _LoggingOverride


def __on_system_reset_logging(forked: bool) -> None:
    global __GL_STATE, _LOGGER_LOCK, _FLUSHING_LOCK
    __GL_STATE = _GlobalLoggingState()
    _LOGGER_LOCK = FeatherThreadLock("logger")
    _FLUSHING_LOCK = FeatherThreadLock("flushing_logs")


register_reset_system_function(__on_system_reset_logging)


def get_main_log_dir() -> Optional[Path]:
    """The running process's log directory (`/feathersys/logs/<run>`: `logs/` and `monitoring/` are its children), or
    None before `init_logging()`. For reading this run's events and recordings while the robot runs."""
    return __GL_STATE.main_log_dir
