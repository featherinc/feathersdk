from feathersdk.utils.feathertypes import Generic, T, Union, Any, SENTINEL, Optional, U
import numpy as np
from feathersdk.utils import currtime, FeatherTime


MAX_CIRCULAR_BUFFER_CAPACITY = 10_000_000
"""The maximum capacity of a circular buffer. This is a sanity limit to prevent memory issues."""


class BufferEmptyError(IndexError):
    """Exception raised when a buffer is empty and no default value is provided. Subclass of IndexError."""
    def __init__(self, message: str = "Cannot perform that operation on an empty buffer"):
        super().__init__(message)


class CircularBuffer(Generic[T]):
    """A circular buffer.
    
    This is a circular buffer that stores items in a fixed-size array. When the buffer is full, the oldest item is
    overwritten. Has fast append, peek, pop-first, and pop-last operations.

    Implementation:

    We use two pointers to track the start and end of the buffer. The start pointer is the index of the earliest item
    in the buffer, and the end pointer is the index of the next item to be written. The count is the number of items in
    the buffer. We keep count separate because we need to differentiate between the buffer being empty and full, both
    of which would have the same start and end pointer.

    This allows us to have fast append, peek, pop-first, and pop-last operations, while keeping the circular nature of
    the buffer.

    Parameters
    ----------
    capacity: ``int``
        The maximum number of items to store in the buffer.
    dtype: ``type``
        The dtype of the items in the buffer. Use numpy-compatible dtypes.
    """
    def __init__(self, capacity: int, dtype: type):
        if capacity < 1:
            raise ValueError(f"Capacity must be at least 1, got {capacity}")
        elif capacity > MAX_CIRCULAR_BUFFER_CAPACITY:
            raise ValueError(f"Capacity is too large, got {capacity}")
        
        self.capacity = capacity
        self.dtype = dtype
        self._buffer: 'np.ndarray[T]' = np.empty(capacity, dtype=_np_safe_dtype(dtype))
        self._start = 0
        self._end = 0
        self.count = 0
    
    def append(self, item: T):
        """Append an item to the buffer. If the buffer is full, the oldest item is overwritten."""
        self._buffer[self._end] = item
        if self.count == self.capacity:  # Only increment start if the buffer is full
            self._start = (self._start + 1) % self.capacity
        self._end = (self._end + 1) % self.capacity
        self.count = min(self.count + 1, self.capacity)
    
    def get_used_buffer(self) -> 'np.ndarray[T]':
        """Returns a numpy array of the items currently in the buffer, in correct order"""
        if self.count == 0:
            return np.empty(0, dtype=self._buffer.dtype)
        elif self._start < self._end:
            return self._buffer[self._start:self._end]
        return np.concatenate((self._buffer[self._start:], self._buffer[:self._end]))
    
    def is_empty(self) -> bool:
        """Returns True if the buffer is empty, False otherwise."""
        return self.count == 0
    
    def _check_valid_index(self, index: int, default: U) -> Optional[int]:
        """Raises IndexError if the index is out of range, unless default is provided in which case we return None.
        Otherwise, returns the index shifted to be in the correct range."""
        if (index < -self.count) or (index >= self.count) or self.is_empty():  # Index out of range or buffer is empty
            if default is SENTINEL:
                if self.is_empty():
                    raise BufferEmptyError(f"Cannot perform that operation on an empty buffer")
                raise IndexError(f"Index out of range: {index} for buffer of current size {self.count}")
            return None
        return (index + self.count) if index < 0 else index
    
    def _check_not_empty(self, default: U) -> bool:
        """Raises BufferEmptyError if the buffer is empty, unless default is provided in which case we return True
        (indicating that the default value should be returned). Otherwise, returns False."""
        if self.is_empty():
            if default is SENTINEL:
                raise BufferEmptyError(f"Cannot perform that operation on an empty buffer")
            return True
        return False
    
    def peek(self, index: int, default: U = SENTINEL) -> Union[T, U]:
        """Peek at an item in the buffer.
        
        Args:
            index: the index of the item to peek at
            default: the value to return if the buffer is empty. If no default is provided, an error will be raised
        """
        index = self._check_valid_index(index, default)
        return default if index is None else self._buffer[(self._start + index) % self.capacity]
    
    def pop(self, index: int, default: U = SENTINEL) -> Union[T, U]:
        """Pop an item from the buffer.
        
        Args:
            index: the index of the item to pop
            default: the value to return if the buffer is empty. If no default is provided, an error will be raised
        """
        index = self._check_valid_index(index, default)
        if index is None:
            return default
        item = self.peek(index)

        # Check if we don't have to copy memory around
        if index == 0:
            self._start = (self._start + 1) % self.capacity
        elif index == self.count - 1:
            self._end = (self._end - 1) % self.capacity
        else:
            # Note: this is pretty slow with so many copies but I don't intend to call it anytime soon
            self._buffer = self.get_used_buffer()
            self._buffer[index:-1] = self._buffer[index+1:]
            self._start, self._end = 0, self.count - 1
        
        self.count -= 1
        return item
    
    def __getitem__(self, key: Union[int, slice]) -> Union[T, 'np.ndarray']:
        """Support numpy-like slicing and indexing."""
        if isinstance(key, int):
            return self.peek(key)
        return self.get_used_buffer()[key]
    
    def mean(self, default: Any = SENTINEL) -> Any:
        """Compute the mean of the items currently in the buffer.
        
        Args:
            default: the value to return if the buffer is empty. If no default is provided, an error will be raised
        """
        if self._check_not_empty(default):
            return default
        if self._start <= self._end:
            return np.mean(self._buffer[self._start:self._end])
        return (np.mean(self._buffer[self._start:]) + np.mean(self._buffer[:self._end])) / 2
    
    def max(self, default: Any = SENTINEL) -> Any:
        """Compute the max of the items currently in the buffer.
        
        Args:
            default: the value to return if the buffer is empty. If no default is provided, an error will be raised
        """
        if self._check_not_empty(default):
            return default
        elif self._start <= self._end:
            return np.max(self._buffer[self._start:self._end])
        return max(np.max(self._buffer[self._start:]), np.max(self._buffer[:self._end]))
    
    def min(self, default: Any = SENTINEL) -> Any:
        """Compute the min of the items currently in the buffer.
        
        Args:
            default: the value to return if the buffer is empty. If no default is provided, an error will be raised
        """
        if self._check_not_empty(default):
            return default
        if self._start <= self._end:
            return np.min(self._buffer[self._start:self._end])
        return min(np.min(self._buffer[self._start:]), np.min(self._buffer[:self._end]))
    
    def __len__(self) -> int:
        return self.count
    
    def clear(self) -> None:
        """Clear the buffer"""
        self._start = 0
        self._end = 0
        self.count = 0
    
    def __eq__(self, other: Any) -> bool:  # Mostly just for testing
        return isinstance(other, self.__class__) and np.array_equal(self.get_used_buffer(), other.get_used_buffer()) \
            and self.count == other.count and self._start == other._start and self._end == other._end


class TimedCircularBuffer(Generic[T]):
    """A circular buffer that stores items with timestamps."""
    def __init__(self, capacity: int, dtype: type) -> None:
        self.buffer = CircularBuffer(capacity, dtype)
        self.timestamps = CircularBuffer(capacity, FeatherTime)

    def append(self, item: T, timestamp: Optional[FeatherTime] = None) -> None:
        self.buffer.append(item)
        self.timestamps.append(timestamp if timestamp is not None else currtime())
    
    def get_latest_value(self, default: U = SENTINEL) -> Union[T, U]:
        """Gets the most recent value from the buffer
        
        Args:
            default: the value to return if the buffer is empty. If no default is provided, an error will be raised
        """
        return self.buffer.peek(-1, default)
    
    def get_latest_timestamp(self, default: U = SENTINEL) -> Union[FeatherTime, U]:
        """Gets the most recent timestamp from the buffer
        
        Args:
            default: the value to return if the buffer is empty. If no default is provided, an error will be raised
        """
        return self.timestamps.peek(-1, default)
    
    def get_latest(self, default: U = SENTINEL) -> Union[tuple[T, FeatherTime], U]:
        """Gets the most recent item and timestamp from the buffer
        
        Args:
            default: the value to return if the buffer is empty. If no default is provided, an error will be raised
        """
        ret = self.get_latest_value(), self.get_latest_timestamp()
        return ret if ret[0] is not None and ret[1] is not None else default
    
    def __eq__(self, other: Any) -> bool:  # Mostly just for testing. Don't check timestamps
        return isinstance(other, self.__class__) and self.buffer == other.buffer


def _np_safe_dtype(dtype: type) -> np.dtype:
    """Returns a numpy dtype that is safe to use with numpy arrays.
    
    The main concern is how numpy sucks at handling strings, so we force them to be objects.
    """
    if dtype is str:
        return object
    return dtype