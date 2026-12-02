"""Contains a collection of base classes for the FeatherSDK.

Split up like this due to circular imports.
"""
import time
from .feathertypes import *
from .time import timediff, currtime


class AbortedError(Exception):
    """An error raised when a system is aborted."""


class Abortable(ABC):
    """A system that can be aborted thread-safely.

    Make sure to call `super().__init__` and/or `Abortable.__init__` in your subclass to initialize.
    
    Automatically handles checking if we've already aborted, and will not run the on_abort function again if so
    (silently ignoring the call). Implement the `on_abort` method to define what happens when the system is aborted.
    """

    def __init__(self) -> None:
        self.__aborted = False
        self.__abort_completed = False

        from feathersdk.utils import FeatherThreadLock
        self.__abort_lock = FeatherThreadLock(f"Abortable-{self.__class__.__name__}")

    def is_aborted(self) -> bool:
        """Whether the system has been aborted."""
        return self.__aborted
    
    def abort_completed(self) -> bool:
        """Whether the system has completed its abort logic."""
        return self.__abort_completed
    
    def assert_not_aborted(self) -> None:
        """Assert that the system is not aborted."""
        if self.is_aborted():
            raise AbortedError(f"{self} is aborted")
    
    def assert_not_abort_completed(self) -> None:
        """Assert that the system has not completed its abort logic."""
        if self.abort_completed():
            raise AbortedError(f"{self} has completed its abort logic")

    @final
    def abort(self) -> None:
        """Abort the system."""
        with self.__abort_lock:
            if self.__aborted:
                return
            self.__aborted = True
        
        self._abort_impl()
        self.__abort_completed = True

    @abstractmethod
    def _abort_impl(self) -> None:
        """Function that is run when the system is being shut down, either manually, due to error, or due to signal."""
        ...


_DEFAULT_SLEEP_THRESHOLD_MS: float = 0.010
"""The threshold in milliseconds below which we will sleep between steps by default in `Steppable`."""


class Steppable(ABC):
    """A system that can be stepped at a specific frequency.
    
    Subclasses should call __init__ with `operating_frequency` as the frequency at which the system should be stepped,
    as well as implement the `_step` method to be called at each successful step.

    Handling of time and call frequency of `_step` is handled automatically when calling `step()`.

    You can override the `_sleep` method to use a different sleep/wait mechanism (EG: threading.Event.wait()).

    Parameters
    ----------
    operating_frequency: ``float``
        The frequency at which the system should be stepped.
    sleep_between_steps: ``Optional[bool]``
        Whether to sleep between steps to maintain the operating frequency. If not passed, whether to sleep is 
        determined by how fast the `operating_frequency` is (a large frequency will mean no sleep).
    """

    operating_frequency: float
    """The frequency at which the system should be stepped."""
    last_step_time: float
    """The time of the last step."""

    def __init__(self, operating_frequency: float, sleep_between_steps: Optional[bool] = None) -> None:
        self.operating_frequency = operating_frequency
        self.last_step_time = 0
        self.sleep_between_steps = sleep_between_steps if sleep_between_steps is not None else \
            (1.0 / self.operating_frequency) < _DEFAULT_SLEEP_THRESHOLD_MS
    
    @final
    def step(self) -> None:
        """Step the system.

        The period is measured from the start of the previous step. A step that takes part of the period sleeps
        for the rest of it, so a 5 ms step on a 20 ms period sleeps 15 ms. A step that runs longer than the period
        is followed immediately by the next one.

        If `sleep_between_steps` is False, a call that arrives before the period has elapsed does nothing.
        """
        if self.last_step_time != 0:
            remaining = (1.0 / self.operating_frequency) - timediff(self.last_step_time)
            if remaining > 0:
                if not self.sleep_between_steps:
                    return
                self._sleep(remaining)
                if self._sleep_interrupted():
                    return

        self.last_step_time = currtime()
        self._step_impl()
    
    def _sleep(self, duration: float) -> None:
        """Sleep for the given duration. Can be overridden to use a different sleep/wait mechanism."""
        time.sleep(duration)

    def _sleep_interrupted(self) -> bool:
        """Return True if `_sleep` woke early and this step should be skipped.

        Used when a wait between steps is interrupted (for example, thread termination) so the step target does not
        run once more before the caller observes the interrupt.
        """
        return False

    @abstractmethod
    def _step_impl(self) -> None:
        """Abstract method to implement the step logic for the system."""
        ...


def no_dupe_dict(pairs: Iterable[Tuple[T, U]]) -> Dict[T, U]:
    """Create a dictionary from the given pairs, ensuring that the keys are unique and no duplicates are present."""
    ret = {}
    for k, v in pairs:
        if k in ret:
            raise ValueError(f"Duplicate key `{k}` found in dictionary")
        ret[k] = v
    return ret
