import os
import sys
import threading
from feathersdk.utils.time import timediff
from feathersdk.utils.feathertypes import *

from .levels import _LONGEST_LVL_LEN, LoggingLevel, TRACE, DEBUG, INFO, WARNING, ERROR, CRITICAL, NOTICE
from .loggers import ROSLogger

if TYPE_CHECKING:
    from feathersdk.logging.init import _GlobalLoggingState


class LoggingNotInitializedError(Exception):
    """Raised when logging is not initialized."""
    pass


_FMT_TIME_DIGITS: Final[int] = 6
"""The number of digits to display in the decimal part of the time delta."""


def _GL_STATE() -> '_GlobalLoggingState':
    """Get the global logging state. Only called in non-critical path."""
    from feathersdk.logging.init import _GL_STATE  # circular import
    return _GL_STATE()


def log(
    level: LoggingLevel, 
    *fmt_args: Any, 
    fmt_sep: str = ' ',
    debug_tags: Optional[Iterable[str]] = None,
    assert_initialized: bool = False,
    _logged_from: Optional[str] = None,
    _call_chain=2,
) -> bool:
    """Log a message with the specified level.
    
    Args:
        level: The level to log at.
        *fmt_args: The arguments to format the message with. Formats similar to print().
        fmt_sep: The separator to use between the arguments. Defaults to a single space.
        debug_tags: Tags to attach to this log message. If we are currently filtering messages by tags, then these
            are used to determine if the message should be logged. See `set_logging_only_tags()` for more information.
        assert_initialized: If True, will raise a RuntimeError if logging has not been initialized.
        _logged_from: Allows you to spoof logging from a different location. Used for testing.
        _call_chain: Do not set! Used internally.
    
    Returns:
        True if the message was logged, False otherwise.
    """
    __GL_STATE = _GL_STATE()
    if len(__GL_STATE.loggers) == 0:
        if __GL_STATE.initialized:
            return False  # Logging has been initialized, but all loggers are disabled
        if assert_initialized:
            raise LoggingNotInitializedError("Logging has not been initialized. Call init_logging() first.")
        return False
    
    stack_loc = _logged_from if _logged_from is not None else _get_message_stack_loc(_call_chain)

    # Find/create node, then do early return instead of checking throttling if we are for sure not logging at this level
    node = __GL_STATE.find_or_create_node(stack_loc)
    if node.config.console_level > level and node.config.file_level > level:
        return False
    
    # Get all the loggers that are allowed to log this message. Return early if we don't have any.
    filtered_loggers = node.get_filtered_loggers(level, debug_tags, __GL_STATE.loggers.copy())
    if len(filtered_loggers) == 0:
        return False

    # Construct and log the message
    time_fmt = fmt_time_delta(timediff(__GL_STATE.logging_init_time))
    log_loc = f"{os.getpid()}:{threading.current_thread().name}:{stack_loc}"
    fmt_msg = fmt_sep.join(list(map(str, fmt_args))).replace("\n", "\n\t")
    log_msg_nl = "\n\t" if __GL_STATE.config.log_message_multiline else " "
    msg = f"[{time_fmt}] {level.name:>{_LONGEST_LVL_LEN}} ({log_loc}):{log_msg_nl}{fmt_msg}\n"
    for logger in filtered_loggers.values():
        if isinstance(logger, ROSLogger):  # ROSLogger needs to know the level to log at to convert to ros's logger()
            logger.log(fmt_msg, level)
        else:
            logger.log(msg)

    return True

def trace(*args: Any, debug_tags: Optional[Iterable[str]] = None, _logged_from: Optional[str] = None) -> bool:
    """Log a trace message. Args work similarly to print(). Returns True if message was logged, False otherwise."""
    return log(TRACE, *args, debug_tags=debug_tags, _logged_from=_logged_from, _call_chain=3)

def debug(*args: Any, debug_tags: Optional[Iterable[str]] = None, _logged_from: Optional[str] = None) -> bool:
    """Log a debug message. Args work similarly to print(). Returns True if message was logged, False otherwise."""
    return log(DEBUG, *args, debug_tags=debug_tags, _logged_from=_logged_from, _call_chain=3)

def info(*args: Any, debug_tags: Optional[Iterable[str]] = None, _logged_from: Optional[str] = None) -> bool:
    """Log an info message. Args work similarly to print(). Returns True if message was logged, False otherwise."""
    return log(INFO, *args, debug_tags=debug_tags, _logged_from=_logged_from, _call_chain=3)

def warning(*args: Any, debug_tags: Optional[Iterable[str]] = None, _logged_from: Optional[str] = None) -> bool:
    """Log a warning message. Args work similarly to print(). Returns True if message was logged, False otherwise."""
    return log(WARNING, *args, debug_tags=debug_tags, _logged_from=_logged_from, _call_chain=3)

def error(*args: Any, debug_tags: Optional[Iterable[str]] = None, _logged_from: Optional[str] = None) -> bool:
    """Log an error message. Args work similarly to print(). Returns True if message was logged, False otherwise."""
    return log(ERROR, *args, debug_tags=debug_tags, _logged_from=_logged_from, _call_chain=3)

def critical(*args: Any, debug_tags: Optional[Iterable[str]] = None, _logged_from: Optional[str] = None) -> bool:
    """Log a critical message. Args work similarly to print(). Returns True if message was logged, False otherwise."""
    return log(CRITICAL, *args, debug_tags=debug_tags, _logged_from=_logged_from, _call_chain=3)

def notice(*args: Any, debug_tags: Optional[Iterable[str]] = None, _logged_from: Optional[str] = None) -> bool:
    """Log a notice message. This is a high-importance informational message that is not a warning or error.
       Args work similarly to print(). Returns True if message was logged, False otherwise."""
    return log(NOTICE, *args, debug_tags=debug_tags, _logged_from=_logged_from, _call_chain=3)
    

if sys.version_info >= (3, 11):
    def _get_frame_local_name(frame: FrameType) -> str:
        """Post-3.11 has co_qualname, use that to get the name of the frame"""
        return frame.f_code.co_qualname
else:
    def _get_frame_local_name(frame: FrameType) -> str:
        """Pre-3.11 doesn't have co_qualname, so default to just the function name"""
        return frame.f_code.co_name


def _get_message_stack_loc(depth: int) -> str:
    """Returns the qualified name of the location `depth` steps upwards on the stack"""
    try:
        frame = sys._getframe(depth)
        module_name = frame.f_globals.get("__name__", None) or "unknown_module"
        local_name = _get_frame_local_name(frame)
        return module_name if local_name == "<module>" else f"{module_name}.{local_name}"
    except Exception:
        return "error_getting_stack_loc"


def fmt_time_delta(seconds: float, decimal_digits: int = _FMT_TIME_DIGITS) -> str:
    """Format a time delta in a human-readable format. Returns a string like '00_00:00:00.000000000'. 
       `decimal_digits` will truncate the decimal part to the given number of digits."""
    neg = seconds < 0
    total_s, ns = divmod(int(round(abs(seconds) * 1_000_000_000)), 1_000_000_000)
    total_m, s = divmod(total_s, 60)
    total_h, m = divmod(total_m, 60)
    d, h = divmod(total_h, 24)

    sign = "-" if neg else ""
    decimal_time = str(ns // 10**(9 - decimal_digits)).zfill(decimal_digits)
    return f"{sign}{d:02d}_{h:02d}:{m:02d}:{s:02d}.{decimal_time}"
