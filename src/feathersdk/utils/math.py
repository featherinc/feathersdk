import math
from .feathertypes import NumericType, Tuple, Optional
from .time import timediff, currtime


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

    
def value_in_range(value: NumericType, in_range: Tuple[NumericType, NumericType]) -> bool:
    """Whether ``value`` lies in the inclusive range ``(min_val, max_val)``."""
    return bool(in_range[0] <= value <= in_range[1])


def clamp_to_range(value: NumericType, in_range: Tuple[NumericType, NumericType]) -> NumericType:
    """Clamp ``value`` to the inclusive range ``(min_val, max_val)``."""
    return max(in_range[0], min(in_range[1], value))


def assert_in_range(
    value: NumericType,
    in_range: Tuple[NumericType, NumericType],
    obj_name: Optional[str] = None, 
    left_endpoint: bool = True, 
    right_endpoint: bool = True,
    msg: str = ''
) -> None:
    """Assert that a value is within the range.
    
    Args:
        value: The value to check.
        in_range: Tuple of (min_val, max_val) for values to use for the asserted range
        obj_name: The name of the object to use in the error message. If not provided, "value" will be used.
        left_endpoint: Whether to include the left endpoint of the range.
        right_endpoint: Whether to include the right endpoint of the range.
        msg: Extra message to add to the error message.
    
    Raises:
        ValueError: If the value is not within the range.
    """
    obj_name = obj_name if obj_name is not None else "value"
    lp, rp = "[" if left_endpoint else "(", "]" if right_endpoint else ")"
    err_str = f"{obj_name} is out of range: `{value}` not in `{lp}{in_range[0]}, {in_range[1]}{rp}`. {msg}"

    if (left_endpoint and value < in_range[0]) or (not left_endpoint and value <= in_range[0]):
        raise ValueError(err_str)
    if (right_endpoint and value > in_range[1]) or (not right_endpoint and value >= in_range[1]):
        raise ValueError(err_str)


def range_span(in_range: Tuple[NumericType, NumericType]) -> float:
    """Get the span of a range."""
    return float(in_range[1] - in_range[0])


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
        assert_in_range(leniency, (0.0, max_rate), obj_name="leniency", left_endpoint=False, right_endpoint=True)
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
        return f"EventThrottler(max_rate={self.max_rate}, leniency={self.leniency}, last_load={self._last_load}, " \
               f"last_time={self._last_time})"
    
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
