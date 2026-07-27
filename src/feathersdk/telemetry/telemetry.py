import numpy as np
from feathersdk.utils.feathertypes import *
from feathersdk.utils import UniqueIntEnum, make_exception_pickleable, np2py_numeric, FeatherTime, currtime, \
    no_dupe_dict
from feathersdk.configs import PyDField, PyDBaseModel, PyDConfigDict, pyd_model_validator
from .circular_buffer import TimedCircularBuffer


# Makes sure that any telemetry value is one that can be stored in numpy as a single value.
TelemetryValueType = Union[float, int, bool, complex, UniqueIntEnum]
TTelemVal = TypeVar("TTelemVal", bound=TelemetryValueType)

class TelemetryParameter(PyDBaseModel, Generic[TTelemVal]):
    """A parameter that can be telemetered."""
    model_config = PyDConfigDict(frozen=False, arbitrary_types_allowed=True)

    mode: Literal["r", "w", "rw", "x"]  # 'x' params are set/reported by non-read/write param commands
    """Whether the parameter is readable and/or writable."""
    dtype: NpDtype
    """Type of the data for this parameter."""
    telem_capacity: int = PyDField(ge=1, default=10)
    """Size of the telemetry buffer for this parameter."""
    name: str = PyDField(init=False, default='', frozen=True)  # Set by TelemetryParameterSet
    """A unique name for the parameter."""
    itemsize: int = PyDField(init=False, default=0)
    """The size of the data for this parameter in bytes. Will be set automatically based on the dtype."""

    @pyd_model_validator(mode='after')
    def _set_itemsize(self):
        self.itemsize = np.dtype(self.dtype).itemsize
        return self

    @property
    def is_floating(self) -> bool:
        """True if the parameter is a floating point type."""
        return issubclass(self.dtype, np.floating)
    
    @property
    def is_signed(self) -> bool:
        """True if the parameter is a signed type."""
        return issubclass(self.dtype, np.signedinteger)

    def __hash__(self) -> int:
        """Assume each class + name is unique."""
        return hash(f"{self.__class__.__name__}:{self.name}")
    
    @property
    def readable(self) -> bool:
        return self.mode in ["r", "rw"]
    
    @property
    def writable(self) -> bool:
        return self.mode in ["w", "rw"]
    
    def __repr__(self) -> str:
        return f"{self.__class__.__name__}.{self.name}"
    
    def __eq__(self, other: Any) -> bool:
        return isinstance(other, self.__class__) and hash(self) == hash(other)


TTelemParam = TypeVar("TTelemParam", bound=TelemetryParameter[TTelemVal])

class TelemetryParameterSet(Generic[TTelemParam, TTelemVal]):
    """Baseclass for all telemetry parameter sets.
    
    Modifies the class in the following ways:
    - There can only be one instance of the class (of that specific class. subclasses can still be instantiated)
    - The instance is immutable after initialization
    - The instance has __iter__ and __len__ methods (over the parameters in the class)
    - All parameters in the class have a name attribute, which is the variable name of the parameter
    """
    _params_list: List[TTelemParam]
    _name_to_param: Dict[str, TTelemParam]

    def __init__(self: Self) -> None:
        # Set the names of all the parameters, and create the list of parameters
        for n, param in [(n, p) for n, p in self.__class__.__dict__.items() if isinstance(p, TelemetryParameter)]:
            object.__setattr__(param, "name", n)

        plist = [p for p in self.__class__.__dict__.values() if isinstance(p, TelemetryParameter)]
        object.__setattr__(self, "_params_list", plist)

        # Shouldn't be possible to have duplicate names but just in case...
        object.__setattr__(self, "_name_to_param", no_dupe_dict((p.name, p) for p in self))
    
    def __iter__(self: Self) -> Iterator[TTelemParam]:
        return iter(self._params_list)
    
    def __len__(self: Self) -> int:
        return len(self._params_list)

    def get_param_from_name(self, name: str) -> TTelemParam:
        """Get the parameter from the given name."""
        if name not in self._name_to_param:
            raise UnknownTelemetryParamError(param_name=name)
        return self._name_to_param[name]


@make_exception_pickleable
class UnknownTelemetryParamError(Exception):
    """Raised when an unknown telemetry parameter is encountered."""
    def __init__(self, *, param_name: Union[str, int]):
        s = f"\"{param_name}\"" if isinstance(param_name, str) else f"`{param_name}`"
        super().__init__(f"Unknown telemetry parameter: {s}")


TTelemParamSet = TypeVar("TTelemParamSet", bound=TelemetryParameterSet[TTelemParam, TTelemVal])

class TelemetryManager(Generic[TTelemParamSet, TTelemParam, TTelemVal]):
    """Holds the telemetry for a motor."""
    name: str
    """The name of the telemetry manager."""
    buffers: dict[TTelemParam, TimedCircularBuffer[TTelemVal]]
    """The buffers for the telemetry manager. Keyed by parameter (but can also be accessed by param.name)"""
    
    def __init__(self, name: str, param_set: TTelemParamSet) -> None:
        self.name = name
        self.buffers: dict[TTelemParam, TimedCircularBuffer[TTelemVal]] = \
            {p: TimedCircularBuffer(p.telem_capacity, p.dtype) for p in param_set}
    
    def append(self, param: TTelemParam, value: TTelemVal, timestamp: Optional[FeatherTime] = None) -> None:
        """Appends the given value for the given parameter into the telemetry, with optional timestamp

        Args:
            param: the parameter the given `value` corresponds to
            value: the value to insert
            timestamp: optional timestamp to use. If None, currtime() will be used
        """
        self.buffers[param].append(value, currtime() if timestamp is None else timestamp)
    
    def get_latest(self, param: TTelemParam, default: U = SENTINEL) -> Union[tuple[TTelemVal, FeatherTime], U]:
        """Gets the latest value and timestamp for the given parameter, or None if no value is available.
        
        Args:
            param: the parameter to get the latest value and timestamp for
            default: the value to return if the buffer is empty. If no default is provided, an error will be raised
        """
        return np2py_numeric(self.buffers[param].get_latest(default=default))
    
    def get_latest_value(self, param: TTelemParam, default: U = SENTINEL) -> Union[TTelemVal, U]:
        """Gets the latest value for the given parameter, or None if no value is available.
        
        Args:
            param: the parameter to get the latest value for
            default: the value to return if the buffer is empty. If no default is provided, an error will be raised
        """
        return np2py_numeric(self.buffers[param].get_latest_value(default=default))
    
    def get_latest_timestamp(self, param: TTelemParam, default: U = SENTINEL) -> Union[FeatherTime, U]:
        """Gets the latest timestamp for the given parameter, or None if no timestamp is available.
        
        Args:
            param: the parameter to get the latest timestamp for
            default: the value to return if the buffer is empty. If no default is provided, an error will be raised
        """
        return np2py_numeric(self.buffers[param].get_latest_timestamp(default=default))
    
    def __eq__(self, other: Any) -> bool:  # Mostly just for testing
        return isinstance(other, self.__class__) and set(self.buffers.keys()) == set(other.buffers.keys()) and \
            all(self.buffers[p] == other.buffers[p] for p in self.buffers.keys()) and self.name == other.name


TelemetryManagerType = TypeVar("TelemetryManagerType", bound=TelemetryManager[TTelemParamSet, TTelemParam, TTelemVal])
"""Type variable for telemetry manager instances, bound with generic types"""