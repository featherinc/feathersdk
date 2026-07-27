from feathersdk.utils.feathertypes import *

class LoggingLevel(UniqueIntEnum):
    """A level for logging messages. Higher levels are more important."""
    TRACE = 5
    DEBUG = 10
    INFO = 20
    WARNING = 30
    ERROR = 40
    CRITICAL = 50
    NOTICE = 100
    DISABLE_LOGGING = 1000


TRACE: Final[LoggingLevel] = LoggingLevel.TRACE
"""Trace messages. The lowest level of logging. Fine-grained messages for deep and extensive debugging."""
DEBUG: Final[LoggingLevel] = LoggingLevel.DEBUG
"""Debugging messages. Useful for debugging, but not as detailed as TRACE."""
INFO: Final[LoggingLevel] = LoggingLevel.INFO
"""Informational messages, and base level for most logging. Useful for tracking the progress of the program."""
WARNING: Final[LoggingLevel] = LoggingLevel.WARNING
"""Warning messages. Something unexpected happened, but the program can continue."""
ERROR: Final[LoggingLevel] = LoggingLevel.ERROR
"""Error messages. Something went wrong - we are uncertain if the program can continue or will crash."""
CRITICAL: Final[LoggingLevel] = LoggingLevel.CRITICAL
"""Critical messages. Something went *very* wrong - the program will crash."""
NOTICE: Final[LoggingLevel] = LoggingLevel.NOTICE
"""Notice messages. High-importance informational messages that are not a warning or error."""
DISABLE_LOGGING: Final[LoggingLevel] = LoggingLevel.DISABLE_LOGGING
"""Disable logging. Set a file/console level to this to completely disable logging for that stream at that level."""


_LONGEST_LVL_LEN: Final[int] = max(len(level.name) for level in LoggingLevel if level != DISABLE_LOGGING)
"""The longest name of a logging level, for formatting purposes."""

LoggingLevelString: TypeAlias = Literal["trace", "debug", "info", "warning", "error", "critical", "notice"]
"""A string representation of a logging level."""

def get_logging_level(level: Union[LoggingLevelString, LoggingLevel]) -> LoggingLevel:
    """Get the logging level from a string or object."""
    if isinstance(level, str):
        return LoggingLevel.get_by_name(level.upper())
    elif isinstance(level, LoggingLevel):
        return level
    else:
        raise ValueError(f"Invalid logging level: {level}")


# Check both the logging level objects, and their global variables in this module
__checksum__ = [LoggingLevel] + [globals()[val.name] for val in LoggingLevel]
