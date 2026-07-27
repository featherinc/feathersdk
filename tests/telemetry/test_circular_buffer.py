import pytest
import numpy as np
from feathersdk.telemetry.circular_buffer import *
from feathersdk.utils import FeatherTime, currtime
    

def test_initialization():
    """Test that CircularBuffer initializes correctly."""
    buf = CircularBuffer(capacity=5, dtype=float)
    assert buf.capacity == 5
    assert buf._start == 0
    assert buf._end == 0
    assert buf.count == 0
    assert len(buf._buffer) == 5
    assert buf._buffer.dtype == np.float64
    assert len(buf) == 0


def test_append():
    """Test appending items, including past buffer size"""
    size = 3
    num_iters = 5

    buf = CircularBuffer(capacity=size, dtype=int)
    buf._buffer.fill(-1)
    for loop_idx in range(num_iters):
        for i in range(size):
            buf.append(i)
            assert buf.count == ((i + 1) if loop_idx == 0 else size), f"Failed on loop {loop_idx}, {i=}"
            assert len(buf) == buf.count, f"Failed on loop {loop_idx}, {i=}"
            assert buf._buffer[i] == i, f"Failed on loop {loop_idx}, {i=}"
            assert buf._start == (0 if loop_idx == 0 else (i + 1) % size), f"Failed on loop {loop_idx}, {i=}"
            assert buf._end == (i + 1) % size, f"Failed on loop {loop_idx}, {i=}"
    
    assert tuple(buf._buffer.tolist()) == tuple(range(size))


def test_simple_stats_funcs():
    """Test computing simple numpy stats on the buffer (EG: mean, max, min, etc.)"""
    simple_funcs = ['mean', 'max', 'min']
    vals = [10, -20, 55, 12.0, 13.7]
    
    for size_mult in [1, 2]:
        buf = CircularBuffer(capacity=len(vals) * 2, dtype=float)
        default = object()
        for func in simple_funcs:
            assert getattr(buf, func)(default=default) is default, f"Default failed on func {func}, {size_mult=}"
        for val in vals:
            buf.append(val)
        for func in simple_funcs:
            assert getattr(buf, func)() == getattr(np, func)(vals), f"Failed on func {func}, {size_mult=}"


def test_get_used_buffer():
    """Test getting the used buffer."""
    buf = CircularBuffer(capacity=5, dtype=int)
    for i in range(5):
        buf.append(i)
    assert np.array_equal(buf.get_used_buffer(), np.array([0, 1, 2, 3, 4]))

    buf.append(5)
    buf.append(6)
    buf.append(7)
    assert np.array_equal(buf.get_used_buffer(), np.array([3, 4, 5, 6, 7]))


def test_indexing():
    """Test indexing the buffer."""
    buf = CircularBuffer(capacity=5, dtype=int)
    for i in range(5):
        buf.append(i)
    assert buf[0] == 0
    assert np.array_equal(buf[1:3], np.array([1, 2]))
    assert buf[-1] == 4
    assert np.array_equal(buf[::2], np.array([0, 2, 4]))

    buf.append(5)
    buf.append(6)
    buf.append(7)
    assert buf[0] == 3
    assert np.array_equal(buf[1:3], np.array([4, 5]))
    assert buf[-1] == 7
    assert np.array_equal(buf[::2], np.array([3, 5, 7]))
    assert np.array_equal(buf[-3:], np.array([5, 6, 7]))
    assert np.array_equal(buf[-3::2], np.array([5, 7]))


def test_peek_pop():
    buf = CircularBuffer(capacity=5, dtype=int)

    # Peek/pop with default
    test_obj = object()
    assert buf.peek(0, default=test_obj) is test_obj
    assert buf.peek(-1, default=test_obj) is test_obj
    assert buf.pop(0, default=test_obj) is test_obj
    assert buf.pop(-1, default=test_obj) is test_obj

    # Peek/pop while empty
    for val in [0, -1, 1, -2, 2]:
        with pytest.raises(BufferEmptyError):
            buf.peek(val)
        with pytest.raises(BufferEmptyError):
            buf.pop(val)

    buf._buffer.fill(0)

    # Tests with a single item in the buffer
    init_obj = buf._buffer
    buf.append(1)
    assert buf.peek(0) == 1
    assert buf.peek(-1) == 1
    with pytest.raises(IndexError):
        buf.peek(1)
    with pytest.raises(IndexError):
        buf.pop(1)
    assert buf.pop(0) == 1
    with pytest.raises(BufferEmptyError):
        buf.pop(-1)
    with pytest.raises(BufferEmptyError):
        buf.pop(0)
    with pytest.raises(BufferEmptyError):
        buf.peek(0)
    buf.append(1)
    assert buf.pop(-1) == 1
    assert buf._buffer is init_obj
    assert buf._start == buf._end == 2

    # Put many items in the buffer, but only popping first or last
    buf = CircularBuffer(capacity=5, dtype=int)
    init_obj = buf._buffer
    for i in range(10):
        buf.append(i)
    assert buf.peek(0) == 5
    assert buf.peek(-1) == 9
    assert buf.pop(0) == 5
    assert buf.pop(-1) == 9
    assert buf._buffer is init_obj
    assert np.array_equal(buf.get_used_buffer(), np.array([6, 7, 8]))

    # Test popping in the middle
    buf = CircularBuffer(capacity=5, dtype=int)
    for i in range(10):
        buf.append(i)
    assert buf.pop(2) == 7
    assert buf.pop(-2) == 8
    assert buf.pop(1) == 6
    with pytest.raises(IndexError):
        buf.pop(2)
    assert np.array_equal(buf.get_used_buffer(), np.array([5, 9]))


def test_clear():
    """Test clearing the buffer."""
    buf = CircularBuffer(capacity=5, dtype=int)
    for i in range(3):
        buf.append(i)
    buf.clear()
    assert buf.count == 0
    assert buf._start == 0
    assert buf._end == 0
    assert np.array_equal(buf.get_used_buffer(), np.array([]))

    for i in range(5):
        buf.append(i + 5)
    assert buf.count == 5
    assert buf._start == 0
    assert buf._end == 0
    assert np.array_equal(buf.get_used_buffer(), np.array([5, 6, 7, 8, 9]))


def test_timed_circular_buffer():
    """Test the TimedCircularBuffer class."""
    buf = TimedCircularBuffer(capacity=5, dtype=int)

    for i in range(5):
        buf.append(i, FeatherTime(i))
        assert buf.get_latest_value() == i
        assert buf.get_latest_timestamp() == FeatherTime(i)
        assert buf.get_latest() == (i, FeatherTime(i))
    for i in range(5, 10):
        start_time = currtime()
        buf.append(i)
        assert buf.get_latest_value() == i
        assert start_time < buf.get_latest_timestamp() < currtime()


def test_invalid_capacity():
    """Test that the CircularBuffer raises an error if the capacity is too large."""
    with pytest.raises(ValueError, match="Capacity is too large"):
        CircularBuffer(capacity=MAX_CIRCULAR_BUFFER_CAPACITY + 1, dtype=int)
    with pytest.raises(ValueError, match="Capacity must be at least 1"):
        CircularBuffer(capacity=0, dtype=int)


def test_with_string_elements():
    """Test the CircularBuffer with string elements."""
    str_size = 10_000  # Test large strings to confirm numpy doesn't mess it up
    buf = CircularBuffer(capacity=5, dtype=str)
    for i in range(5):
        buf.append(str(i) * str_size)
    
    assert buf[0] == "0" * str_size
    assert buf[1] == "1" * str_size
    assert buf[2] == "2" * str_size
    assert buf[3] == "3" * str_size
    assert buf[4] == "4" * str_size

    assert buf.pop(0) == "0" * str_size
    assert buf.peek(-1) == "4" * str_size
    assert buf.peek(1) == "2" * str_size
    assert buf.pop(2) == "3" * str_size

    assert len(buf) == 3
    assert list(buf.get_used_buffer()) == ["1" * str_size, "2" * str_size, "4" * str_size]
