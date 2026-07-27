import time
from .feathertypes import *


FeatherTime = float
"""Type hint for storing time in seconds."""


def currtime() -> FeatherTime:
    """Get the current time in seconds. Guaranteed to be monotonic.

    Currently (pun intended), this returns time.monotonic(), which returns time since computer power-on on linux from
    a monotonically increasing clock.
    """
    return time.monotonic()


def currtime_ns() -> int:
    """Get the current time in nanoseconds. Guaranteed to be monotonic."""
    return time.monotonic_ns()


def timediff(start_time: FeatherTime) -> FeatherTime:
    """Get the time difference in seconds between the current time and the given start time."""
    return currtime() - start_time


def exponential_timeout(
    timeout: float, 
    await_nonnull: Optional[Callable[P, Optional[R]]] = None,
    await_true: Optional[Callable[P, R]] = None,
    await_false: Optional[Callable[P, R]] = None,
    args: P.args = (),
    kwargs: P.kwargs = {},
    start_delay: float = 1e-4,  # 100 microseconds
    max_delay: float = 1e-2,  # 10 milliseconds
    mult: float = 1.5,
    msg: Optional[str] = None,
) -> R:
    """Perform an exponential timeout.

    Will run the given function, sleeping for longer and longer until the function returns a value that causes the
    loop to exit. You must pass exactly one `await_*` function:
    - await_nonnull: await until the function returns a non-None value
    - await_true: await until the function returns a truthy value, gotten by calling `bool()` on the result
    - await_false: await until the function returns a falsy value, gotten by calling `bool()` on the result

    Upon exiting peacefully, the function will return the value that caused the loop to exit.
    
    Args:
        timeout: The timeout in seconds.
        await_nonnull: Should return a non-None value once complete.
        await_true: Should return a truthy value once complete, gotten by calling `bool()` on the result.
        await_false: Should return a falsy value once complete, gotten by calling `bool()` on the result.
        args: Arguments to pass to the function.
        kwargs: Keyword arguments to pass to the function.
        start_delay: The starting delay in seconds.
        max_delay: The maximum delay in seconds.
        mult: Delay is multiplied by this factor after each iteration. (but not allowed to exceed max_delay)
        msg: Message to add to error if a timeout occurs.
    
    Raises:
        TimeoutError: If the function does not return a value that causes the loop to exit before timeout is reached.
    """
    funcs = [f for f in [await_nonnull, await_true, await_false] if f is not None]
    if len(funcs) != 1:
        raise ValueError("Must pass exactly one `await_*` function")
    
    init_time, delay = currtime(), start_delay
    while True:
        result = funcs[0](*args, **kwargs)

        if await_nonnull is not None and result is not None:
            return result
        elif await_true is not None and result:
            return result
        elif await_false is not None and not result:
            return result
        
        time.sleep(delay)

        if timediff(init_time) > timeout:
            raise TimeoutError(f"Timeout after {timediff(init_time)} seconds" + (f": {msg}" if msg else ""))
        delay = min(delay * mult, max_delay, max(timeout - timediff(init_time), 0))


_NS_IN_S: float = 1_000_000_000
_US_IN_S: float = 1_000_000
_MS_IN_S: float = 1_000


def us2s(us: float) -> float:
    """Convert microseconds to seconds."""
    return us / _US_IN_S


def ms2s(ms: float) -> float:
    """Convert milliseconds to seconds."""
    return ms / _MS_IN_S


def s2us(s: float) -> float:
    """Convert seconds to microseconds."""
    return s * _US_IN_S


def s2ns(s: float) -> float:
    """Convert seconds to nanoseconds."""
    return s * _NS_IN_S


# At mult=1.5, start=0.6us, max=100ms, we will do ~30 outer loop iterations.
# Takes ~1.7 seconds to 1 million currtime() + time() + currtime() iterations on jetson nano.
MATCHING_TIME_START_SECONDS: float = us2s(0.6)
MATCHING_TIME_ATTEMPTS: int = 5_000
MATCHING_TIME_MULT: float = 1.5
MATCHING_TIME_MAX_DELAY_SECONDS: float = ms2s(100)  # If we reach this much time, assume we're in an infinite loop.


def get_matching_wall_currtime_times() -> Tuple[FeatherTime, float, float]:
    """Returns a tuple of (currtime seconds, wall clock time seconds, time accuracy seconds).
       
    Wall clock time is the system time since unix epoch factoring in time zones and whatnot (coming from `time.time()`).
    There are no guarantees on the accuracy, monotonicity, or consistency of the wall clock time, but it matches the
    time that's shown on your phone's clock, so it's useful for debugging and logging. Check the documentation for 
    `currtime()` for more details on how its time is measured.

    The time accuracy is a maximum bound on how unsynced the wall time is from the currtime. Since it takes some
    amount of time to make the function calls to get the times (during which, our process could have been
    preempted), it is possible that the times will not match up well. In my testing on the jetson nano, this could
    be as much as 700 microseconds! We ensure that the two times are within the returned time accuracy of one
    another.

    We first attempt to get the time accuracy to be within `MATCHING_TIME_START_MICROS` microseconds by trying
    `MATCHING_TIME_ATTEMPTS` times. If that failes, we multiply the time accuracy by `MATCHING_TIME_MULT` and trying
    again for `MATCHING_TIME_ATTEMPTS` times. This process repeats until we either get a valid time accuracy.

    Returns:
        tuple[FeatherTime, float, float]: A tuple of (currtime seconds, wall clock time seconds, 
            time accuracy seconds).
    """
    acc_bounds = MATCHING_TIME_START_SECONDS

    while acc_bounds < MATCHING_TIME_MAX_DELAY_SECONDS:
        for _attempt in range(MATCHING_TIME_ATTEMPTS):
            currtime_t = currtime()
            wall_clock_t = time.time()
            currtime_t2 = currtime()

            if currtime_t2 - currtime_t < acc_bounds:  # Returns the midpoint between the two currtime calls.
                return (currtime_t + currtime_t2) / 2, wall_clock_t, acc_bounds

        acc_bounds *= MATCHING_TIME_MULT

    raise TimeoutError(f"Failed to get matching wall currtime times")


__checksum__ = [_NS_IN_S, _US_IN_S, _MS_IN_S, MATCHING_TIME_START_SECONDS, MATCHING_TIME_ATTEMPTS, MATCHING_TIME_MULT, 
                MATCHING_TIME_MAX_DELAY_SECONDS]
