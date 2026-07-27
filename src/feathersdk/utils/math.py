import math
import numpy as np
from functools import total_ordering

from pydantic import GetCoreSchemaHandler
from pydantic.json_schema import GetJsonSchemaHandler, JsonSchemaValue
from pydantic_core import CoreSchema, core_schema

from .feathertypes import *
from .time import FeatherTime, timediff, currtime
from feathersdk.configs import PyDFrozenBaseModel, PyDSequencedMixin, PyDAfterValidator, pyd_model_validator, \
    PyDBeforeValidator


pi = math.pi  # Here so we can import it without importing math
"""The math constant pi: 3.141592653589793"""

tau = 2 * pi
"""The math constant tau: 2 * pi"""

inf = math.inf
"""The math constant infinity."""


def deg2rad(degrees: float) -> float:
    """Convert degrees to radians."""
    return degrees * pi / 180.0


def rad2deg(radians: float) -> float:
    """Convert radians to degrees."""
    return radians * 180.0 / pi


def change_in_vel(a0: float, jerk: float, t1: FeatherTime, t2: FeatherTime) -> float:
    """Calculate the change in velocity between two times given initial acceleration and jerk."""
    return a0 * (t2 - t1) + jerk * (t2 - t1)**2 / 2


def np2py_numeric(value: Any) -> Any:
    """Convert a numpy integer/float value to a python integer/float. If not numpy type, return as is."""
    return value if not isinstance(value, (np.integer, np.floating)) else value.item()


# Pydantic cannot generate a schema for np.integer/np.floating. Use int|float and coerce numpy scalars on input.
_NumericRangeField = Annotated[Union[int, float], PyDBeforeValidator(np2py_numeric)]


class NumericRange(PyDFrozenBaseModel, PyDSequencedMixin[NumericType]):
    """A range of values. Can be used like a tuple, and range is validated at construction. Values are inclusive!
    
    Adds in a few helper functions to make it easier to work with ranges.
    """
    min: _NumericRangeField
    """The minimum value of the range."""
    max: _NumericRangeField
    """The maximum value of the range."""
    
    def __init__(self, min: _NumericRangeField, max: _NumericRangeField):
        super().__init__(min=min, max=max)

    @pyd_model_validator(mode='after')
    def validate_min_max(self):
        if self.min > self.max:
            raise ValueError(f"Invalid range: {self.min} > {self.max}")
        return self

    def clamp(self, value: TNumeric) -> TNumeric:
        """Clamp a value to the range."""
        return max(self.min, min(self.max, value))
    
    def span(self) -> NumericType:
        """Get the span of the range."""
        return self.max - self.min
    
    def __contains__(self, value: Union[NumericType, 'NumericRange']) -> bool:
        """Check if a value or range is within this range."""
        if isinstance(value, NumericRange):
            return self.min <= value.min and self.max >= value.max
        return self.min <= value <= self.max
    
    def __str__(self) -> str:
        return f"[{self.min}, {self.max}]"
    
    def __repr__(self) -> str:
        return f"NumericRange(min={self.min}, max={self.max})"
    
    # We constitute a field!
    def __add__(self, other: NumericType) -> Self:
        return NumericRange(self.min + other, self.max + other)
    def __radd__(self, other: NumericType) -> Self:
        return NumericRange(other + self.min, other + self.max)
    def __sub__(self, other: NumericType) -> Self:
        return NumericRange(self.min - other, self.max - other)
    def __rsub__(self, other: NumericType) -> Self:
        return NumericRange(other - self.min, other - self.max)
    def __mul__(self, other: NumericType) -> Self:
        return NumericRange(self.min * other, self.max * other)
    def __rmul__(self, other: NumericType) -> Self:
        return NumericRange(other * self.min, other * self.max)
    def __truediv__(self, other: NumericType) -> Self:
        return NumericRange(self.min / other, self.max / other)
    def __rtruediv__(self, other: NumericType) -> Self:
        return NumericRange(other / self.min, other / self.max)
    
    def assert_in_range(
        self, 
        value: NumericType, 
        obj_name: Optional[str] = None, 
        left_endpoint: bool = True, 
        right_endpoint: bool = True,
        msg: str = ''
    ) -> None:
        """Assert that a value is within the range.
        
        Args:
            value: The value to check.
            obj_name: The name of the object to use in the error message. If not provided, "value" will be used.
            left_endpoint: Whether to include the left endpoint of the range.
            right_endpoint: Whether to include the right endpoint of the range.
            msg: Any extra message to add to the error message.
        
        Raises:
            ValueError: If the value is not within the range.
        """
        obj_name = obj_name if obj_name is not None else "value"
        lp, rp = "[" if left_endpoint else "(", "]" if right_endpoint else ")"
        err_str = f"{obj_name} is out of range: `{value}` not in `{lp}{self.min}, {self.max}{rp}`. {msg}"

        if (left_endpoint and value < self.min) or (not left_endpoint and value <= self.min):
            raise ValueError(err_str)
        if (right_endpoint and value > self.max) or (not right_endpoint and value >= self.max):
            raise ValueError(err_str)
        return True
    
    @classmethod
    def tolerance_range(cls: Type[Self], value: NumericType, tolerance_pct: float) -> Self:
        """Get a range with a tolerance around the given value."""
        if tolerance_pct <= 0.0 or tolerance_pct > 1.0:
            raise ValueError(f"Tolerance percentage must be between 0.0 and 1.0, got {tolerance_pct}")
        step = abs(value) * tolerance_pct
        return cls(value - step, value + step)


def ConstrainedRange(outer: NumericRange) -> Annotated[NumericRange, PyDAfterValidator]:
    """Creates a new NumericRange Type that validates that a new range or value is within the given `outer` range."""
    def validator(value: NumericRange) -> NumericRange:
        if value not in outer:
            raise ValueError(f"{value} is not within allowed range {outer}")
        return value

    return Annotated[NumericRange, PyDAfterValidator(validator)]


class EventThrottler:
    """A class that throttles events based on an exponential decay formula.

    Call the `update` method to signal a new event. If the event rate is too high, an exception will be raised and the
    load will not be updated. Otherwise, the load will be updated.
    
    Parameters
    ----------
    max_rate: ``float``
        The maximum rate of events per second before throttling occurs.
    leniency: ``float``
        The leniency of the throttler. Should be >= 1.0. Lower values mean more leniency. 
        
        IE: 1.0 means it will take an infinite amount of time to reach the maximum load when sending messages at exactly
        the maximum rate. When sending messages at a higher rate for a shorter period of time, it will take longer to 
        start throttling. At full-speed, sending messages with incredibly short intervals will take ~1 second worth of
        messages before throttling occurs. If you had the limit at 3000 events per second, a leniency of 1.0 would mean
        at minimum, 3000 events would be allowed before throttling occurs.
        
        At higher values, it will take less time to start throttling, and thus a smaller burst of fast messages will be
        allowed before throttling occurs.

        In general, this change is linear. If you have a leniency of 2.0, it will take at `minimum max_rate / 2.0`
        events to reach the maximum load. If you want to allow a burst of up to 30 events with a max rate of 3000 events
        per second, you would need a leniency of 100.0. Instantaneous rate limiting would occur at a leniency equal to
        `max_rate` (IE: you could pass one event, then it will take an infinite amount of time before you could
        pass another event). Passing a leniency less than 1.0 will have the same effect. EG: passing leniency of 0.5
        would require minimum of `max_rate * 2.0` events to reach the maximum load.

        Must be in range (0.0, `max_rate`].
    """
    def __init__(self, max_rate: float, leniency: float):
        NumericRange(0.0, max_rate).assert_in_range(
            leniency, "leniency", left_endpoint=False, right_endpoint=True, msg=f"leniency is out of range"
        )
        self.max_rate = max_rate
        self.leniency = leniency
        self._last_time = currtime()
        self._last_load = 0.0

    def new_event(self, _time_diff: Optional[float] = None) -> None:
        """Signal a new event. Raise an exception if the event rate is too high."""
        td = timediff(self._last_time) if _time_diff is None else _time_diff
        new_load = self._last_load * math.exp(-(td * self.leniency)) + self.leniency

        if new_load > self.max_rate:
            raise EventOverloadError(f"Event rate too high, throttling event.")
            
        self._last_load = new_load
        self._last_time = currtime()
    
    def __repr__(self) -> str:
        return f"EventThrottler(max_rate={self.max_rate}, leniency={self.leniency}, last_load={self._last_load}, last_time={self._last_time})"
    
    def __str__(self) -> str:
        return repr(self)
    
    def reset(self) -> None:
        """Reset the throttler to the initial state."""
        self._last_load = 0.0
        self._last_time = currtime()
    

class EventOverloadError(Exception):
    """Error raised when an event rate is too high."""
    pass


KB: int = 2**10
"""The number of bytes in a kilobyte."""
MB: int = 2**20
"""The number of bytes in a megabyte."""
GB: int = 2**30
"""The number of bytes in a gigabyte."""


@total_ordering
class Version:
    """A version string. Can be used to compare versions."""
    def __init__(self, version_str: str):
        self._version = tuple(int(v) for v in version_str.split("."))

    def __str__(self) -> str:
        return ".".join(str(n) for n in self._version)

    def __repr__(self) -> str:
        return f"{self.__class__.__name__}({str(self)!r})"

    def __hash__(self) -> int:
        return hash(self._version)

    def __lt__(self, other: 'Version') -> bool:
        if not isinstance(other, Version):
            return NotImplemented
        return self._version < other._version
    
    def __eq__(self, other: 'Version') -> bool:
        if not isinstance(other, Version):
            return NotImplemented
        return self._version == other._version

    @classmethod
    def __get_pydantic_core_schema__(cls, source_type: Any, handler: GetCoreSchemaHandler) -> CoreSchema:
        def validate_version(value: object) -> Version:
            if isinstance(value, Version):
                return value
            if isinstance(value, str):
                return cls(value)
            raise TypeError(f"Expected str or Version, got {type(value).__name__}")

        def serialize_version(value: Version) -> str:
            return str(value)

        return core_schema.no_info_plain_validator_function(
            validate_version,
            serialization=core_schema.plain_serializer_function_ser_schema(
                serialize_version,
                return_schema=core_schema.str_schema(),
                when_used="json",
            ),
        )

    @classmethod
    def __get_pydantic_json_schema__(cls, _core_schema: CoreSchema, handler: GetJsonSchemaHandler) -> JsonSchemaValue:
        return {"type": "string", "title": "Version"}


__checksum__ = [pi, tau, KB, MB, GB]
