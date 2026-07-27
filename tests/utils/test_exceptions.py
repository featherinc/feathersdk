import re
import pytest
import pickle
import multiprocessing as mp
from feathersdk.logging import *
from feathersdk.utils.exceptions import *
from feathersdk.utils.feathertypes import *
from ..conftest import MP_CONTEXT_METHOD


def test_make_exception_pickleable_builds_class():
    class FE1(Exception):
        def __init__(self, message):
            pass
    class FE2(Exception):
        def __init__(self, message: str):
            pass
    class FE4(Exception):
        pass
    class FE5(Exception):
        def __init__(self, message: 'str', *args, **kwargs):
            pass
    class FE6(Exception):
        def __init__(self, message: str, testval: int = 2):
            pass
    class FE7(Exception):
        def __init__(self, message, *, testval=2):
            pass
    class FE8(Exception):
        def __init__(self, *args, **kwargs):
            pass
    class FE9(Exception):
        def __init__(self, *args):
            pass
    class FE10(Exception):
        def __init__(self, val=4):
            pass
    class FE11(Exception):
        def __init__(self, val: Any):
            pass
    class FE12(Exception):
        def __init__(self, val: Union[int, str]):
            pass
    class FE13(Exception):
        def __init__(self, val: 'Union[int, Literal["a"], Optional[Union[Union[str, float], Literal[1]]]]'):
            pass
    class FE14(Exception):
        def __init__(self, val, *args: int, val2: int = 1):
            pass
    
    for exc in [FE1, FE2, FE4, FE5, FE6, FE7, FE8, FE9, FE10, FE11, FE12, FE13, FE14]:
        try:
            make_exception_pickleable(exc)
            assert False, f"Expected TypeError for {exc.__name__}"
        except TypeError as e:
            pass
    
    class VE1(Exception):
        def __init__(self):
            pass
    class VE2(Exception):
        def __init__(self, message: int):
            pass
    class VE3(Exception):
        def __init__(self, message: str, val):
            pass
    class VE4(Exception):
        def __init__(self, **kwargs):
            pass
    class VE5(Exception):
        def __init__(self, *args: int, **kwargs):
            pass
    class VE6(Exception):
        def __init__(self, val: int = 1):
            pass
    class VE7(Exception):
        def __init__(self, *args: float, val: int = 1):
            pass
    class VE8(Exception):
        def __init__(self, val: int, *args: Any):
            pass
    class VE9(Exception):
        def __init__(self, val: float, *args, val2: Any = 1.0):
            pass
    class VE10(Exception):
        def __init__(self, *, message: str):
            pass
    
    for exc in [VE1, VE2, VE3, VE4, VE5, VE6, VE7, VE8, VE9, VE10]:
        make_exception_pickleable(exc)


@make_exception_pickleable
class TE1(Exception):
    _ARGS, _KWARGS = tuple(), dict()
    def __init__(self):
        super().__init__("Test Exception")

@make_exception_pickleable
class TE2(Exception):
    _ARGS, _KWARGS = (1, 'apples', 'bananas'), {'val2': 2, 'val3': 3.0}
    def __init__(self, val: int, *args, **kwargs):
        super().__init__(f"message: {val}, args: {args}, kwargs: {kwargs}")

_EXCEPTIONS = {TE1.__name__: TE1, TE2.__name__: TE2}

def _raise_exception(name: str):
    exc = _EXCEPTIONS[name]
    raise exc(*exc._ARGS, **exc._KWARGS)

def test_pickle_exception():
    for name, te in _EXCEPTIONS.items():
        with pytest.raises(te):
            raise te(*te._ARGS, **te._KWARGS)
        
        with pytest.raises(te):
            raise pickle.loads(pickle.dumps(te(*te._ARGS, **te._KWARGS)))

        with pytest.raises(te):
            with mp.get_context(MP_CONTEXT_METHOD).Pool(1) as pool:
                pool.apply(_raise_exception, (name,))


def _get_log_func():
    result = []
    def log_func(level: LoggingLevel, msg: str):
        result.append((level, msg))
    return result, log_func


def _tl_test(
    func: Callable[[], T], 
    exp_result: Literal["value", "caught_err", "uncaught_err"], 
    err_match: Optional[str] = None, 
    **kwargs
):
    """Call the given function in both a context manager and a decorator, and check results.

    Will also check for expected log level.

    Args:
        func: Function to call.
        exp_result: Whether to expect a value, a caught error, or uncaught error.
        err_match: Regex to match in the error message. Only used if exp_result is "caught_err" or "uncaught_err".
        kwargs: Keyword arguments to send to try_log_exc.
    
    Returns:
        Tuple of (result, message). Result will be value returned by function if no error, None if there was a caught
        error, or the exception if there was an uncaught error. Message will be a tuple of (level, message) if there was
        a caught error, the traceback if there was an uncaught error, or None if there was no error.
    """
    logs1, log_func1 = _get_log_func()
    logs2, log_func2 = _get_log_func()
    traceback1 = None
    traceback2 = None

    try:
        result1 = None
        with try_log_exc(**kwargs, log_func=log_func1):
            result1 = func()
    except BaseException as e:
        result1 = e
        traceback1 = format_exc()
    
    try:
        @try_log_exc(**kwargs, log_func=log_func2)
        def _try_func():
            return func()
        result2 = _try_func()
    except BaseException as e:
        result2 = e
        traceback2 = format_exc()
    

    if exp_result == "caught_err":
        assert result1 == result2
        assert traceback1 is None and traceback2 is None
        assert len(logs1) == 1 and len(logs2) == 1

        if err_match is not None:
            assert re.search(err_match, logs1[0][1], flags=re.DOTALL) is not None, \
                f"No err match: `{err_match}` in logs1:\n{logs1[0][1]}"
            assert re.search(err_match, logs2[0][1], flags=re.DOTALL) is not None
        assert get_logging_level(kwargs.get("log_level", WARNING)) == logs1[0][0]

        msg = logs1[0]

    elif exp_result == "uncaught_err":
        assert isinstance(result1, BaseException) and isinstance(result2, BaseException)
        assert type(result1) == type(result2)
        assert str(result1) == str(result2)
        assert traceback1 is not None and traceback2 is not None
        assert traceback1.splitlines()[-3:] == traceback2.splitlines()[-3:]

        if err_match is not None:
            assert re.search(err_match, traceback1) is not None
            assert re.search(err_match, traceback2) is not None

        msg = traceback1
    else:
        assert result1 == result2, f"Result mismatch: {result1} != {result2}"
        msg = None
    
    return result1, msg


def _rerrf(exc: ExceptionType, msg: str = "oops"):
    """Returns a function that raises the given exception with the given message."""
    def _raise_err():
        raise exc(msg)
    return _raise_err


def test_try_log_exc():
    # Simple exception and non-exception return
    _tl_test(func=_rerrf(ValueError, "oops"), exp_result="caught_err", err_match="Traceback.*ValueError.*oops")
    assert _tl_test(func=lambda: 1, exp_result="value") == (1, None)

    # Set our own message
    assert _tl_test(func=_rerrf(ValueError, "oops"), exp_result="caught_err", err_match="zxybfg.*oops", msg="zxybfg")

    # Change log level
    assert _tl_test(func=_rerrf(ValueError, "oops"), exp_result="caught_err", log_level="error")[1][0] is ERROR
    assert _tl_test(func=_rerrf(StopIteration, "oops"), exp_result="caught_err", log_level="debug")[1][0] is DEBUG

    # No traceback
    assert "Traceback" not in _tl_test(func=_rerrf(ValueError, "oops"), exp_result="caught_err", traceback=False)[1][1]

    # Reraise
    assert type(_tl_test(func=_rerrf(ValueError, "oops"), exp_result="uncaught_err", reraise=True)[0]) is ValueError

    # CriticalError and KeyboardInterrupt make it through by default
    assert type(_tl_test(func=_rerrf(CriticalException, "oops"), exp_result="uncaught_err")[0]) is CriticalException
    assert type(_tl_test(func=_rerrf(KeyboardInterrupt, "oops"), exp_result="uncaught_err")[0]) is KeyboardInterrupt

    # CriticalError always makes it through, no matter what
    assert type(_tl_test(func=_rerrf(CriticalException, "oops"), exp_result="uncaught_err", log_exc=CriticalException)[0]) is CriticalException

    # Conflicting non-strict exceptions
    class CustomError(ValueError):
        pass
    with pytest.raises(ValueError, match="subclasses of skip_exc types"):
        with try_log_exc(log_exc=ValueError, skip_exc=ValueError, strict_types=False):
            raise KeyError("oops")
    with pytest.raises(ValueError, match="subclasses of skip_exc types"):
        with try_log_exc(log_exc=[CustomError, StopIteration], skip_exc=[KeyboardInterrupt, ValueError], strict_types=False):
            raise KeyError("oops")
    
    # Conflicting strict exceptions
    with pytest.raises(ValueError, match="strict types"):
        with try_log_exc(log_exc=ValueError, skip_exc=ValueError, strict_types=True):
            raise KeyError("oops")
    with pytest.raises(ValueError, match="strict types"):
        with try_log_exc(log_exc=[ValueError, StopIteration], skip_exc=[KeyboardInterrupt, ValueError], strict_types=True):
            raise KeyError("oops")
    
    # Non-conflicting non-strict exceptions
    with pytest.raises(KeyError, match="oops"):
        with try_log_exc(log_exc=[ValueError, StopIteration], skip_exc=[KeyboardInterrupt, CustomError], strict_types=False):
            raise KeyError("oops")
    _tl_test(func=lambda: 1, exp_result="value", log_exc=[ValueError, StopIteration], skip_exc=KeyboardInterrupt)
    _tl_test(func=lambda: 1, exp_result="value", log_exc=[ValueError, StopIteration], skip_exc=KeyError)

    # Non-conflicting strict exceptions
    _tl_test(func=lambda: 1, exp_result="value", log_exc=[ValueError, StopIteration], skip_exc=[CustomError], strict_types=True)

    # Skipping exception doesn't log it and doesn't re-raise it
    assert _tl_test(func=_rerrf(ValueError, "oops"), exp_result="value", skip_exc=ValueError, reraise=True) == (None, None)

    # Unlogged exceptions make it through
    assert type(_tl_test(func=_rerrf(ValueError, "oops"), exp_result="uncaught_err", log_exc=KeyError)[0]) is ValueError


def test_transform_error():
    with pytest.raises(ValueError, match="notoops"):
        with transform_error(KeyError, ValueError, "notoops"):
            raise KeyError("oops")
    
    with pytest.raises(ValueError, match="notoops"):
        @transform_error(KeyError, ValueError, "notoops")
        def _test_func():
            raise KeyError("oops")
        _test_func()
    
    with pytest.raises(KeyError, match="oops"):
        with transform_error(PermissionError, ValueError, "notoops"):
            raise KeyError("oops")
    
    with pytest.raises(KeyError, match="oops"):
        @transform_error(KeyboardInterrupt, ValueError, "notoops")
        def _test_func():
            raise KeyError("oops")
        _test_func()
    
    with pytest.raises(KeyError, match="oops"):
        with transform_error([KeyboardInterrupt, ValueError], ValueError, "notoops"):
            raise KeyError("oops")
    
    class CustomError(Exception):
        def __init__(self, *args: Any, **kwargs):
            super().__init__(" ".join(map(str, args + (kwargs,))))

    try:
        with transform_error(ValueError, CustomError, "BBBB", raise_from=True, CCCC="DDDD"):
            raise ValueError("AAAA")
    except CustomError:
        tb = format_exc()
        assert re.search("ValueError: AAAA.*CustomError: BBBB.*CCCC.*DDDD", tb, flags=re.DOTALL) is not None
        assert "The above exception was the direct cause of the following exception" in tb

    try:
        with transform_error(ValueError, CustomError, "BBBB", raise_from=False, CCCC="DDDD"):
            raise ValueError("AAAA")
    except CustomError:
        tb = format_exc()
        assert re.search("ValueError: AAAA.*CustomError: BBBB.*CCCC.*DDDD", tb, flags=re.DOTALL) is None
        assert re.search("CustomError: BBBB.*CCCC.*DDDD", tb, flags=re.DOTALL) is not None
        assert "During handling of the above exception" not in tb
