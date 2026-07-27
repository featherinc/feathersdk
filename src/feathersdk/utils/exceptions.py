"""Classes and functions for working with exceptions."""
import traceback
from inspect import signature, Parameter
from .feathertypes import *
from contextlib import suppress

if TYPE_CHECKING:
    from feathersdk.logging import LoggingLevel, LoggingLevelString


# So we can import it in other files without having to import traceback
format_exc = traceback.format_exc
"""traceback.format_exc()"""


def make_exception_pickleable(
    cls: Optional[Type[TExc]] = None, *, skip_annotations: Optional[Iterable[str]] = None
) -> Union[Type[TExc], Callable[[Type[TExc]], Type[TExc]]]:
    """Decorate an exception class to modify it to be pickleable.

    This is useful for exceptions that are raised in multiprocessing Pool calls as they get pickled and sent to the
    main process to be re-raised. During the unpickling process, the __init__ method is called and passed a single 
    string argument: the full exception message from the original pickled exception.This means if you create a new 
    exception class which doesn't take any arguments, or takes arguments which are used to build the exception message, 
    you'll get an error when unpickling due to incorrect number of arguments.

    This function modifies the __init__ method. When called, the first argument is expected to be `self`. For most
    calls, the class-overridden __init__ method will be called with the passed args/kwargs. However, if the new
    __init__ method is called with exactly one argument which is positional and a string, then the superclass's
    __init__ method will be called with the string argument, which is expected to be the full final exception message.

    NOTE: If there is ambiguity in the arguments to the overridden __init__ method (meaning: it is at all possible to 
    pass a single string parameter and the function call would be valid), we may not be able to tell if the argument is
    the exception message or the normal positional argument, and thus an exception will be raised. In this case, you can
    either set a non-string type annotation on what you pass in to the __init__ method, or make the argument 
    keyword-only.

    Args:
        cls: The exception class to modify. Should inherit from Exception.
        skip_annotations: Iterable of annotation strings to skip when checking for ambiguity. These annotations will be
            assumed to be valid Python types eventually, and are not subclasses of str. Useful for when you want to
            use this function on a class that uses annotations that are not available at the time of evaluation (EG:
            due to circular imports).
    """
    def wrapper(cls: Type[TExc]) -> Type[TExc]:
        old_init = cls.__init__

        # Inspect the different parameters in the __init__ method
        varpos_arg, pos_args, def_args = None, [], []
        for p in signature(old_init).parameters.values():
            if p.name == 'self':
                continue
            elif p.kind == Parameter.VAR_POSITIONAL:
                varpos_arg = p
            elif p.kind in [Parameter.POSITIONAL_ONLY, Parameter.POSITIONAL_OR_KEYWORD]:
                if p.default is Parameter.empty:
                    pos_args.append(p)
                else:
                    def_args.append(p)
        
        # Check args for ambiguity
        if len(pos_args) <= 1:
            possible_def = [def_args[0]] if len(def_args) > 0 and len(pos_args) == 0 else []
            possible_varpos = [varpos_arg] if varpos_arg is not None and len(pos_args) == 0 else []
            params = possible_varpos + pos_args + possible_def

            try:
                if any(annotation_allows_type(p.annotation, str, skip_annots=skip_annotations) for p in params):
                    raise TypeError(f"Class \"{cls.__name__}\" has ambiguous function signature. Set type annotations "
                                    f"to non-string type, or make the arguments keyword-only to avoid this error.")
            except NameError as e:
                help_msg = f"Could not check signature annotations for class \"{cls.__name__}\" due to error: " \
                        f"{e}\n\tMake sure the annotations are valid Python types at the time of evaluation, or " \
                        f"pass the failing annotation as a string in `skip_annotations`."
                raise NameError(help_msg) from e

        def new_init(self: Exception, *args: Any, **kwargs: Any) -> None:
            """Call super's init if we have exactly one arg, no kwargs, and the arg is a string.
            Otherwise call the original __init__ method with the arguments."""
            if len(args) == 1 and len(kwargs) == 0 and isinstance(args[0], str):
                return super(cls, self).__init__(*args)
            return old_init(self, *args, **kwargs)
        
        cls.__init__ = new_init
        return cls
    
    return wrapper if cls is None else wrapper(cls)


class CriticalException(Exception):
    """An exception that should still be raised and crash the program, even when caught for logging purposes."""
    pass


class _TryLogException:
    """Attempt to execute a block of code, logging an exception if it is raised, then continuing peacefully.

    Can be used either as a context manager like `with try_warn(...)` or as a function decorator like `@try_warn(...)`.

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
        log_exc: Optional[Union[ExceptionType, Iterable[ExceptionType]]] = None,
        skip_exc: Optional[Union[ExceptionType, Iterable[ExceptionType]]] = None,
        strict_types: bool = False,
        reraise: bool = False,
        traceback: bool = True,
        log_level: Union['LoggingLevelString', 'LoggingLevel'] = 'warning',
        log_func: Optional[Callable[['LoggingLevel', str], None]] = None,
    ) -> None:
        from feathersdk.logging import log, get_logging_level  # Circular import

        self.msg = msg
        self.log_exc = (log_exc,) if isinstance(log_exc, ExceptionType) else \
            tuple(log_exc) if log_exc is not None else (Exception,)
        self.skip_exc = (skip_exc,) if isinstance(skip_exc, ExceptionType) else \
            tuple(skip_exc) if skip_exc is not None else tuple()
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
    
    def __call__(self, func: Callable[P, R]) -> Callable[P, R]:
        def wrapped(*args: P.args, **kwargs: P.kwargs) -> R:
            with self:
                return func(*args, **kwargs)
        return wrapped

    def __enter__(self) -> None:
        pass

    def __exit__(
        self, exc_type: Optional[ExceptionType], exc: Optional[BaseException], tb: Optional[TracebackType]
    ) -> bool:
        if exc_type is not None:
            if _exc_in(exc_type, self.skip_exc, self.strict_types):  # Skip before logging no matter what
                return True
            if _exc_in(exc_type, self.log_exc, self.strict_types) or issubclass(exc_type, CriticalException):
                tb = f"\n{format_exc()}" if self.traceback else ""
                self.log_func(self.log_level, f"{self.msg}{tb}")
                return not (issubclass(exc_type, CriticalException) or bool(self.reraise))


def _exc_in(exc_type: ExceptionType, exc_list: Tuple[ExceptionType, ...], strict_types: bool) -> bool:
    """Returns True if the exception type would be captured by the given exception list, False otherwise.

    If `strict_types` is True, the exception type must be exactly in the list. If False, the exception type must be
    a subclass of any of the exceptions in the list.

    Will always return False if the exception type is a subclass of `CriticalException`.
    """
    if strict_types:
        return not issubclass(exc_type, CriticalException) and exc_type in exc_list
    return any(not issubclass(exc_type, CriticalException) and issubclass(exc_type, exc) for exc in exc_list)


try_log_exc = _TryLogException


class _TransformError:
    """Capture an exception and raise a new exception.

    Can be used either as a context manager like `with transform_error(...)` or as a function decorator like 
    `@transform_error(...)`.

    Exception types not in `capture_exc` will be re-raised.

    Parameters
    ----------
    capture_exc: Union[ExceptionType, Iterable[ExceptionType]]
        The type of exception to capture and transform. Can be either a single type, or an iterable of types.
    new_exc: ExceptionType
        The new exception to raise.
    *args: ``Any``
        Additional arguments to pass to the new exception.
    strict_types: ``bool``
        If True, given exception types in `capture_exc` must be these exact types. If False, subclasses of those types
        will also be captured. Defaults to False.
    raise_from: ``bool``
        If True, raise the new exception with the caught exception as explicit cause (``raise ... from exc``), so both
        appear in the traceback. If False, raise the new exception with chaining suppressed (``raise ... from None``),
        so only the new exception's traceback is printed. Defaults to True.
    **kwargs: ``Any``
        Additional keyword arguments to pass to the new exception.
    """
    def __init__(
        self, 
        capture_exc: Union[ExceptionType, Iterable[ExceptionType]], 
        new_exc: ExceptionType,
        *args: Any,
        strict_types: bool = False,
        raise_from: bool = True,
        **kwargs: Any,
    ) -> None:
        self.capture_exc = (capture_exc,) if isinstance(capture_exc, ExceptionType) else tuple(capture_exc)
        self.new_exc = new_exc
        self.strict_types = strict_types
        self.raise_from = raise_from
        self.args = args
        self.kwargs = kwargs
    
    def __call__(self, func: Callable[P, R]) -> Callable[P, R]:
        def wrapped(*args: P.args, **kwargs: P.kwargs) -> R:
            with self:
                return func(*args, **kwargs)
        return wrapped
    
    def __enter__(self) -> None:
        pass

    def __exit__(
        self, exc_type: Optional[ExceptionType], exc: Optional[BaseException], tb: Optional[TracebackType]
    ) -> bool:
        if exc_type is not None:
            if _exc_in(exc_type, self.capture_exc, self.strict_types):
                raise self.new_exc(*self.args, **self.kwargs) from (exc if self.raise_from else None)
            return False
        return True


transform_error = _TransformError
