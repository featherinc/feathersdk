"""Contains a collection of base classes for the FeatherSDK.

Split up like this due to circular imports.
"""
import time
from .feathertypes import *
from .time import timediff, currtime


class AbortedError(Exception):
    """An error raised when a system is aborted."""


class Abortable(ABC):
    """A system that can be aborted.

    Make sure to call `super().__init__` and/or `Abortable.__init__` in your subclass to initialize.
    
    Automatically handles checking if we've already aborted, and will not run the on_abort function again if so
    (silently ignoring the call). Implement the `on_abort` method to define what happens when the system is aborted.
    """

    def __init__(self) -> None:
        self.__aborted = False
        self.__abort_completed = False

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
        
        If `sleep_between_steps` is True, wait until it is time to step then step the system.
        Otherwise if the system has not reached the operating frequency, do nothing.
        """
        if timediff(self.last_step_time) < 1.0 / self.operating_frequency:
            if self.sleep_between_steps:
                self._sleep((1.0 / self.operating_frequency) - timediff(self.last_step_time))
            else:
                return
        self._step_impl()
        self.last_step_time = currtime()
    
    def _sleep(self, duration: float) -> None:
        """Sleep for the given duration. Can be overridden to use a different sleep/wait mechanism."""
        time.sleep(duration)

    @abstractmethod
    def _step_impl(self) -> None:
        """Abstract method to implement the step logic for the system."""
        ...


class EnumKeyedDict(Generic[TEnum, U], dict[TEnum, U]):
    """A dictionary keyed by an enum. Ensures all enum values are present as keys, and all keys are enum values."""
    _frozen: bool = False
    """Whether the dictionary is frozen."""
    _hash_val: int = 0
    """The hash value of the dictionary. Only valid if the dictionary is frozen."""

    def __init__(self, enum_class: UniqueEnumMeta, keyed_dict: dict[TEnum, U]) -> None:
        self._check_enum_keyed_dict(enum_class, keyed_dict)
        super().__init__(keyed_dict)

    def update_inplace(self, keyed_dict: dict[TEnum, U]) -> Self:
        """Update the dictionary in place."""
        for key, value in keyed_dict.items():
            self[key] = value
        return self
    
    @staticmethod
    def _check_enum_keyed_dict(enum_class: UniqueEnumMeta, keyed_dict: dict[TEnum, U]) -> None:
        for enum_value in enum_class:
            if enum_value not in keyed_dict:
                raise ValueError(f"Enum value `{enum_value}` not found in dict")
        for key in keyed_dict:
            if not isinstance(key, enum_class) or key not in enum_class:
                raise ValueError(f"Key `{key}` not found in enum class `{enum_class.__name__}`")
        return True

    # Setters for the FrozenEnumKeyedDict
    def __setattr__(self, name: str, value: Any) -> None:
        if self._frozen:
            raise TypeError(f"FrozenEnumKeyedDict is frozen, cannot set attribute `{name}`")
        super().__setattr__(name, value)
    
    def __setitem__(self, key: TEnum, value: U) -> None:
        if self._frozen:
            raise TypeError(f"FrozenEnumKeyedDict is frozen, cannot set item `{key}`")
        super().__setitem__(key, value)
    
    def __hash__(self) -> int:
        if not self._frozen:
            raise TypeError(f"EnumKeyedDict is not frozen, cannot hash")
        return self._hash_val


class FrozenEnumKeyedDict(Generic[TEnum, U], EnumKeyedDict[TEnum, U]):
    """A frozen EnumKeyedDict. Cannot be modified after initialization."""
    def __init__(self, enum_class: UniqueEnumMeta, keyed_dict: dict[TEnum, U]) -> None:
        super().__init__(enum_class, keyed_dict)
        self._frozen = True


def super_new(base: type, cls: Type[T], *args: Any, **kwargs: Any) -> T:
    """Call super().__new__, either with args if it's not object.__new__, or with no args if it is.
    
    Args:
        base: The current place in the MRO that we are.
        cls: The class to create a new instance of.
        args: The arguments to pass to the __new__ method.
        kwargs: The keyword arguments to pass to the __new__ method.
    """
    if not isinstance(base, type) or not isinstance(cls, type):
        raise TypeError(f"`base` and `cls` must be types, got `{type(base)}` and `{type(cls)}`")
    next_in_mro = cls.__mro__[cls.__mro__.index(base) + 1]
    
    # NOTE: must check __new__ instead of types because Generic.__new__ is object.__new__, but Generic is not object.
    return object.__new__(cls) if next_in_mro.__new__ is object.__new__ else next_in_mro.__new__(cls, *args, **kwargs)


def no_dupe_dict(pairs: Iterable[Tuple[T, U]]) -> Dict[T, U]:
    """Create a dictionary from the given pairs, ensuring that the keys are unique and no duplicates are present."""
    ret = {}
    for k, v in pairs:
        if k in ret:
            raise ValueError(f"Duplicate key `{k}` found in dictionary")
        ret[k] = v
    return ret
