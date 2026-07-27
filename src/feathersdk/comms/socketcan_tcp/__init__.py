from ctypes import *
from socket import CAN_EFF_FLAG, CAN_EFF_MASK
from feathersdk.utils.feathertypes import Callable, Literal, Generator, Any, Union, T
import os
from .recompilation import recompile_if_needed, _LIB_SO
from feathersdk.utils import UniqueEnum, UniqueIntEnum, FeatherTime

# Info for loading the library
_LIB = None

# C lib structure info
_SOCKET_NAME_MAX_LEN = 32
_CAN_DATA_SIZE = 8
_TCP_BUF_SIZE = 512
_MAX_ERR_STR_LEN = 1024
_POLL_TIMEOUT_MS = 1


class SCTError(Exception):
    """Base class for Socketcan_tcp errors."""
    pass

class SCTSystemError(SCTError):
    """Error raised when a system error occurs."""
    pass

class SCTOverflowError(SCTError):
    """Error raised when a buffer overflow occurs."""
    pass

class SCTUserError(SCTError):
    """Error raised when a user passes bad arguments."""
    pass

class SCTTimeoutError(SCTError):
    """Error raised when a timeout occurs."""
    pass


class SCTErrorType(UniqueEnum):
    NO_OVERRIDE = -1
    NONE = 0
    SYSTEM = 1
    OVERFLOW = 2
    USER = 3
    TIMEOUT = 4

    @classmethod
    def raise_error(cls, err_type: int, err_msg: str) -> None:
        if err_type == cls.NO_OVERRIDE.value:
            raise SCTError("Should not be able to get NO_OVERRIDE error type!")
        elif err_type == cls.NONE.value:
            raise SCTError("No error occurred, but negative value returned! Error message: " + err_msg)
        elif err_type == cls.SYSTEM.value:
            raise SCTSystemError(err_msg)
        elif err_type == cls.OVERFLOW.value:
            raise SCTOverflowError(err_msg)
        elif err_type == cls.USER.value:
            raise SCTUserError(err_msg)
        elif err_type == cls.TIMEOUT.value:
            raise SCTTimeoutError(err_msg)
        else:
            raise ValueError(f"Unhandled error type: {err_type}")


class ResultStructure(Structure):
    """Base class for result structures."""
    socket_idx: int = -1  # Set by the CommsManager
    """The socket index of the result."""
    socket_name: str = ""  # Set by the CommsManager
    """The name of the socket of the result."""

    def __getattribute__(self, name: str):
        """Custom getter for uint8_t array fields to return bytes/strings instead of ctypes array objects."""
        ret = super().__getattribute__(name)

        if type(type(ret)) is _C_ARRAY_TYPE:
            if ret._type_ is c_ubyte:
                return bytes(ret)
            else:
                raise TypeError(f"Unhandled array type: {type(ret).__name__}")
            
        return ret
    
    def __field_vals(self) -> dict[str, Any]:
        return {field[0]: getattr(self, field[0]) for field in self._fields_}
    
    def __repr__(self) -> str:
        def _get_val_repr(name: str, val: Any) -> str:
            if name == "can_id":
                return f"0x{val:08X}"
            return repr(val)
        val_reprs = [f'{k}={_get_val_repr(k, v)}' for k, v in self.__field_vals().items()]
        return f"{self.__class__.__name__}({','.join(val_reprs)})"
    
    def __str__(self) -> str:
        return self.__repr__()
    
    def __hash__(self) -> int:
        return hash(tuple(self.__field_vals().values()))
    
    def __eq__(self, other: Any) -> bool:
        if not isinstance(other, self.__class__):
            return False
        return tuple(self.__field_vals().values()) == tuple(other.__field_vals().values())


class CanSocketResult(ResultStructure):
    """Result of a CAN socket operation. Packed to match C layout (13 bytes, no padding)."""

    _pack_ = 1
    _layout_ = 'ms'
    _fields_ = [
        ("timestamp", c_uint64),
        ("dlc", c_uint8),
        ("can_id", c_uint32),
        ("data", c_uint8 * _CAN_DATA_SIZE),
    ]

    def is_extended_can(self) -> bool:
        """Check if the result is an extended CAN message."""
        return (self.can_id & CAN_EFF_FLAG) != 0
    
    @property
    def can_id_no_flags(self) -> int:
        """Get the CAN ID without the can protocol flags (set first 3 bits to 0)"""
        return self.can_id & CAN_EFF_MASK


class TcpSocketResult(ResultStructure):
    """Result of a TCP socket operation."""

    _pack_ = 1
    _layout_ = 'ms'
    _fields_ = [
        ("timestamp", c_uint64),
        ("tcp_buf_len", c_uint32),
        ("tcp_buffer", c_uint8 * _TCP_BUF_SIZE),
    ]


class ErrorSocketResult(ResultStructure):
    """Result of a socket error."""

    _pack_ = 1
    _layout_ = 'ms'
    _fields_ = [
        ("timestamp", c_uint64),
        ("err_type", c_uint8),
        ("err_msg", c_char * _MAX_ERR_STR_LEN),
    ]


SocketResultType = Union[CanSocketResult, TcpSocketResult, ErrorSocketResult]
"""Type containing all possible socket result types."""


class SocketCircularBufferSnapshot(Structure):
    """Snapshot of a socket circular buffer."""

    _fields_ = [
        ("buffer", c_void_p),
        ("start", c_uint64),
        ("count", c_uint64),
        ("size", c_uint32),
        ("type", c_uint8),
    ]


class SocketType(UniqueIntEnum):
    UNINITIALIZED = 0
    CAN = 1
    TCP = 2
    ERROR = 3

    __result_types__ = {CAN: CanSocketResult, TCP: TcpSocketResult, ERROR: ErrorSocketResult}

    @staticmethod
    def get_result_type(socket_type: 'SocketType') -> Literal[CanSocketResult, TcpSocketResult, ErrorSocketResult]:
        return SocketType.__result_types__[socket_type]


def __compile_load_lib() -> None:
    """Load the shared library, attempting to compile it if it doesn't exist. Should only be called in this file."""
    global _LIB
    
    # Load the library, and set up prototypes.
    _LIB = CDLL(recompile_if_needed())

    _LIB.get_err_str.argtypes = [c_char_p]
    _LIB.get_err_str.restype = None

    _LIB.get_err_type.argtypes = None
    _LIB.get_err_type.restype = c_int32

    _LIB.clear_err_str.argtypes = None
    _LIB.clear_err_str.restype = None

    _LIB.cansend.argtypes = [c_uint8, c_bool, c_uint32, c_uint8 * _CAN_DATA_SIZE, c_uint8]
    _LIB.cansend.restype = c_int

    _LIB.tcpsend_modbus.argtypes = [c_uint8, c_uint16, c_uint16, c_uint8, c_uint16, c_uint16]
    _LIB.tcpsend_modbus.restype = c_int

    _LIB.clear_all_sockets.argtypes = None
    _LIB.clear_all_sockets.restype = c_int

    _LIB.on_fork_reset.argtypes = None
    _LIB.on_fork_reset.restype = None

    _LIB.remove_endpoint.argtypes = [c_uint8]
    _LIB.remove_endpoint.restype = c_int

    _LIB.add_endpoint.argtypes = [c_char_p]
    _LIB.add_endpoint.restype = c_int

    _LIB.get_socket_result_buffer_snapshot.argtypes = [c_uint8, c_bool]
    _LIB.get_socket_result_buffer_snapshot.restype = SocketCircularBufferSnapshot


def _unload_socketcan_library(delete_lib: bool = False) -> None:
    """Unload the socketcan library, deleting the library .so file if requested.
    
    Mostly just used for testing purposes.

    Args:
        delete_lib: If True, will delete the library .so file after unloading it.
    """
    global _LIB
    _LIB = None
    if delete_lib and os.path.exists(_LIB_SO):
        os.remove(_LIB_SO)
    
    # Force the gc to run. Will unload the library so long as it has no more references.
    import gc
    gc.collect()


# All of the main super-types for C types. All c-types are derivatives of these.
_C_SIMPLE_TYPE = type(c_uint8)
_C_ARRAY_TYPE = type(c_uint8 * 2)
_C_POINTER_TYPE = type(POINTER(c_uint8))
_C_STRUCT_TYPE = type(Structure)
_C_FUNC_TYPE = type(CFUNCTYPE(None, c_uint8))
_C_SUPER_TYPES = set([_C_SIMPLE_TYPE, _C_ARRAY_TYPE, _C_POINTER_TYPE, _C_STRUCT_TYPE, _C_FUNC_TYPE])

# Bounds for the integer types in the library (since python doesn't have native integer bounds). Inclusive on both ends.
_SINT_TS = [c_int, c_int16, c_int32, c_int64, c_int8, c_long, c_longdouble, c_longlong, c_short, c_byte, c_char]
_UINT_TS = [c_size_t, c_ssize_t, c_ubyte, c_uint, c_uint16, c_uint32, c_uint64, c_uint8, c_ulong, c_ulonglong, c_ushort]
_INT_BOUNDS = {
    **{t: (-2**(8*sizeof(t)-1), 2**(8*sizeof(t)-1)-1) for t in _SINT_TS},
    **{t: (0, 2**(8*sizeof(t))-1) for t in _UINT_TS},
}

# Types that don't need validation.
_UNVALIDATED_SUPER_TYPES = set([_C_POINTER_TYPE, _C_STRUCT_TYPE, _C_FUNC_TYPE])
_UNVALIDATED_TYPES = set([c_void_p, c_char_p, c_wchar_p])


def _ensure_lib() -> CDLL:
    """Get the shared library, loading it if it isn't already loaded. Should only be called in this file."""
    global _LIB
    if _LIB is None:
        __compile_load_lib()
    return _LIB

def __check_for_error(result: T) -> T:
    """Check for an error in the result and raise the appropriate error."""
    if isinstance(result, int) and result < 0:
        err_type, err_str = _get_err_type(), _get_err_str()
        _clear_err_str()
        SCTErrorType.raise_error(err_type, err_str)
    return result

def __validate_simple_arg(arg: Any, arg_type: type) -> None:
    """Validate a simple argument."""
    if arg_type in _INT_BOUNDS:
        min_val, max_val = _INT_BOUNDS[arg_type]
        if not (min_val <= arg <= max_val):
            raise OverflowError(f"Argument {arg} out of bounds for type {arg_type.__name__}: [{min_val}, {max_val}]")
    elif arg_type is c_bool:
        if arg is not True and arg is not False:
            raise TypeError(f"Expected boolean, got {arg}")
    elif arg_type is c_float or arg_type is c_double:
        if arg_type(arg).value == float("inf"):
            raise OverflowError(f"Argument {arg} is infinity or too large to store in a {arg_type.__name__}")
    elif arg_type not in _UNVALIDATED_TYPES:
        raise ValueError(f"Unhandled simple C type: {arg_type.__name__}")

def __validate_and_call(func: Callable[[Any], Any], *args: Any) -> Any:
    """Validate the arguments and call the library function, returning the result
    
    Does some validation to make sure the arguments will work with the library function. Currently:
    - Ensures integer overflow/underflow will raise an error.
    - Ensured floats/doubles are not infinity or too large to store in a C type (unless they are already C types).
    - Ensures boolean args are exact booleans like True or False.
    """
    args = list(args)
    if func.argtypes is None and len(args) > 0:
        raise ValueError(f"Expected no arguments, got {len(args)}")
    elif func.argtypes is not None and len(args) != len(func.argtypes):
        raise ValueError(f"Expected {len(func.argtypes)} lib arguments, got {len(args)}")

    for i, (arg, arg_type) in enumerate(zip(args, func.argtypes or [])):
        # If the arg is already a C type, don't validate it.
        if type(type(arg)) in _C_SUPER_TYPES:
            continue
        
        # Simple and array types can be handled
        elif type(arg_type) is _C_SIMPLE_TYPE:
            __validate_simple_arg(arg, arg_type)
        elif type(arg_type) is _C_ARRAY_TYPE:
            if len(arg) != arg_type._length_:
                raise ValueError(f"Invalid length for array {arg_type.__name__}: {len(arg)} != {arg_type._length_}")
            for item in arg:
                __validate_simple_arg(item, arg_type._type_)
            args[i] = arg_type(*arg)  # Convert the iterable of items to a ctypes array.

        # Other types like structures and functions are assumed to be validated already.
        elif type(arg_type) not in _UNVALIDATED_SUPER_TYPES:
            raise ValueError(f"Unhandled argument super-type: {type(arg_type).__name__}")
    
    return __check_for_error(func(*args))


_VALIDATE_LIB_ARGS = False
"""Whether to validate the args to dll functions. In general, turn on for testing/debugging, and off for production."""

def _set_validate_lib_args(validate: bool) -> None:
    """Set whether to validate the args to dll functions. Should only be turned on for testing/debugging."""
    global _VALIDATE_LIB_ARGS
    _VALIDATE_LIB_ARGS = validate


def _get_err_str() -> str:
    """Get the current error string from the library."""
    err_str = create_string_buffer(_MAX_ERR_STR_LEN)
    _LIB.get_err_str(err_str)
    return err_str.value.decode("ascii")

def _get_err_type() -> int:
    """Get the current error type from the library."""
    return _LIB.get_err_type()

def _clear_err_str() -> None:
    """Clear the current error string from the library."""
    _LIB.clear_err_str()

def _cansend(socket_idx: int, extended: bool, can_id: int, data: bytes) -> None:
    """Send a CAN message to the given interface."""
    if _VALIDATE_LIB_ARGS:
        __validate_and_call(_LIB.cansend, socket_idx, extended, can_id, data, len(data))
    else:
        __check_for_error(_LIB.cansend(socket_idx, extended, can_id, (c_uint8 * _CAN_DATA_SIZE)(*data), len(data)))

def _tcpsend_modbus(socket_idx: int, tid: int, uid: int, fcode: int, reg_addr: int, reg_val: int) -> None:
    """Send a Modbus TCP message to the given IP address."""
    if _VALIDATE_LIB_ARGS:
        __validate_and_call(_LIB.tcpsend_modbus, socket_idx, tid, uid, fcode, reg_addr, reg_val)
    else:
        __check_for_error(_LIB.tcpsend_modbus(socket_idx, tid, uid, fcode, reg_addr, reg_val))

def _clear_all_sockets() -> None:
    """Clear all sockets."""
    if _VALIDATE_LIB_ARGS:
        __validate_and_call(_LIB.clear_all_sockets)
    else:
        __check_for_error(_LIB.clear_all_sockets())

def _remove_endpoint(socket_idx: int) -> None:
    """Remove an endpoint."""
    if _VALIDATE_LIB_ARGS:
        __validate_and_call(_LIB.remove_endpoint, socket_idx)
    else:
        __check_for_error(_LIB.remove_endpoint(socket_idx))

def _add_endpoint(endpoint: str) -> int:
    """Add an endpoint. Return the socket index on success."""
    if _VALIDATE_LIB_ARGS:
        return int(__validate_and_call(_LIB.add_endpoint, endpoint.encode("ascii")))
    else:
        return __check_for_error(int(_LIB.add_endpoint(endpoint.encode("ascii"))))

def _get_socket_result_buffer_snapshot(socket_idx: int, get_error: bool) -> SocketCircularBufferSnapshot:
    """Get a snapshot of the result buffer for a socket."""
    if _VALIDATE_LIB_ARGS:
        return __validate_and_call(_LIB.get_socket_result_buffer_snapshot, socket_idx, get_error)
    else:
        return _LIB.get_socket_result_buffer_snapshot(socket_idx, get_error)

def _get_current_result_buffer_generator(socket_idx: int, get_error: bool) -> Generator[ResultStructure, None, None]:
    """Get an iterator over the current unprocessed results in the buffer."""
    snapshot = _get_socket_result_buffer_snapshot(socket_idx, get_error)
    if snapshot.count == snapshot.start:  # No new results to process
        return

    # Check if we've dropped results due to overflow. Currently, don't process them because we don't know which ones
    # are still ok to read, and I don't feel like thinking about it right now lol
    if snapshot.count - snapshot.start > snapshot.size:
        raise SCTOverflowError(f"Dropped {snapshot.count - snapshot.start} results due to overflow")
    
    # Cast the buffer to the correct type and yield the results
    buffer = cast(snapshot.buffer, POINTER(SocketType.get_result_type(snapshot.type) * snapshot.size)).contents
    for i in range(snapshot.start, snapshot.count):
        yield buffer[i % snapshot.size]

def _on_fork_reset() -> None:
    """Reset the library on fork."""
    _LIB.on_fork_reset()