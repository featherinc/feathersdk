"""Classes and functions for working with exceptions."""
from traceback import format_exc as format_exc
from .feathertypes import (
    TYPE_CHECKING, Union, Callable, Optional, Iterable, ExceptionTypeHint, P, R, TracebackType, Tuple,
)
from contextlib import suppress as suppress

if TYPE_CHECKING:
    from feathersdk.logging import LoggingLevel, LoggingLevelString


class UnreachableError(Exception):
    """An exception that should never be raised."""
    def __init__(self, msg: str = "Unreachable code reached.") -> None:
        super().__init__(msg)


class CriticalException(Exception):
    """An exception that should still be raised and crash the program, even when caught for logging purposes."""
    pass


class _TryLogException:
    """Attempt to execute a block of code, logging an exception if it is raised, then continuing peacefully.

    Can be used either as a context manager like `with try_warn(...)` or as a function decorator like `@try_warn(...)`.
    As a decorator, the wrapped function returns ``None`` when the exception is swallowed.

    Note: If the exception is a `CriticalException`, it will always be re-raised no matter what.

    Parameters
    ----------
    msg: ``str``
        The message to log if an exception is raised. Defaults to "Uncaught exception."
    log_exc: ``Optional[Union[ExceptionType, Iterable[ExceptionType]]]``
        The type of exception to log. If not provided, all exceptions will be logged. Can be either a single type, or an
        iterable of types. If using `skip_exc` and `strict_types`, then no exception types in `log_exc` can be 
        subclasses of any exception types in `skip_exc`. Defaults to all exceptions that inherit from `Exception`. 
        IE: most normal exceptions, but not system-level ones like `SystemExit` or `KeyboardInterrupt`.
    skip_exc: ``Optional[Union[ExceptionType, Iterable[ExceptionType]]]``
        Skip logging exceptions of these types, but still capture them peacefully and do not propagate them upwards. 
        Can be either a single type, or an iterable of types. Will skip even if `reraise` is True. Defaults to not 
        skipping any exceptions.
    strict_types: ``bool``
        If True, given exception types in `log_exc` and `skip_exc` must be these exact types. If False, subclasses of 
        those types will also be logged/skipped. Defaults to False.
    reraise: ``bool``
        If True, the exception will be re-raised after logging it. If False, the exception will be logged and then 
        ignored. If the exception is a `skip_exc` type, it will be ignored and not re-raised. Defaults to False.
    traceback: ``bool``
        If True, the traceback of the exception will be included in the log message. Defaults to True.
    log_level: ``Union[Literal["trace", "debug", "info", "warning", "error", "critical"], LoggingLevel]``
        The level to log the exception at. If not provided, the exception will be logged at the `WARNING` level. 
        Defaults to "warning".
    log_func: ``Optional[Callable[[LoggingLevel, str], None]]``
        The function to use to log the exception. Defaults to using the `feathersdk.logging.log()` function. Can be
        overridden to use a different function. Should take two arguments: the level to log at, and the message to log.
    """
    def __init__(
        self, 
        msg: str = "Uncaught exception.",
        log_exc: Optional[Union[ExceptionTypeHint, Iterable[ExceptionTypeHint]]] = None,
        skip_exc: Optional[Union[ExceptionTypeHint, Iterable[ExceptionTypeHint]]] = None,
        strict_types: bool = False,
        reraise: bool = False,
        traceback: bool = True,
        log_level: Union['LoggingLevelString', 'LoggingLevel'] = 'warning',
        log_func: Optional[Callable[['LoggingLevel', str], None]] = None,
    ) -> None:
        from feathersdk.logging import log, get_logging_level  # Circular import

        self.msg = msg
        self.log_exc = _as_exc_tuple(log_exc, (Exception,))
        self.skip_exc = _as_exc_tuple(skip_exc)
        self.strict_types = strict_types
        self.reraise = reraise
        self.traceback = traceback
        self.log_level = get_logging_level(log_level)
        self.log_func = log if log_func is None else log_func

        # Make sure log_exc and skip_exc are not overlapping
        if strict_types:
            if len(set(self.log_exc) & set(self.skip_exc)) > 0:
                raise ValueError("log_exc and skip_exc cannot be overlapping strict types")
        else:
            if any(issubclass(e, self.skip_exc) for e in self.log_exc):
                raise ValueError("log_exc types cannot be subclasses of skip_exc types")
    
    def __call__(self, func: Callable[P, R]) -> Callable[P, Union[R, None]]:
        def wrapped(*args: P.args, **kwargs: P.kwargs) -> Union[R, None]:
            with self:
                return func(*args, **kwargs)
            # The context manager swallowed the exception. Match `with try_log_exc` by returning no value.
            return None
        return wrapped

    def __enter__(self) -> None:
        pass

    def __exit__(
        self, exc_type: Optional[ExceptionTypeHint], exc: Optional[BaseException], tb: Optional[TracebackType]
    ) -> bool:
        if exc_type is not None:
            if _exc_in(exc_type, self.skip_exc, self.strict_types):  # Skip before logging no matter what
                return True
            if _exc_in(exc_type, self.log_exc, self.strict_types) or issubclass(exc_type, CriticalException):
                tb_msg = f"\n{format_exc()}" if self.traceback else ""
                self.log_func(self.log_level, f"{self.msg}{tb_msg}")
                return not (issubclass(exc_type, CriticalException) or bool(self.reraise))
        return False


def _exc_in(exc_type: ExceptionTypeHint, exc_list: Tuple[ExceptionTypeHint, ...], strict_types: bool) -> bool:
    """Returns True if the exception type would be captured by the given exception list, False otherwise.

    If `strict_types` is True, the exception type must be exactly in the list. If False, the exception type must be
    a subclass of any of the exceptions in the list.

    Will always return False if the exception type is a subclass of `CriticalException`.
    """
    if strict_types:
        return not issubclass(exc_type, CriticalException) and exc_type in exc_list
    return any(not issubclass(exc_type, CriticalException) and issubclass(exc_type, exc) for exc in exc_list)


try_log_exc = _TryLogException


def _as_exc_tuple(
    exc: Optional[Union[ExceptionTypeHint, Iterable[ExceptionTypeHint]]],
    default: Tuple[ExceptionTypeHint, ...] = (),
) -> Tuple[ExceptionTypeHint, ...]:
    """Normalize one exception type, or an iterable of them, into a tuple."""
    if exc is None:
        return default
    if isinstance(exc, type):
        return (exc,)
    return tuple(exc)
