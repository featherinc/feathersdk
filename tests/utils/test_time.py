import pytest
import time
from pydantic import ValidationError
from feathersdk.utils.time import *
from feathersdk.configs import PyDBaseModel, PyDField
from feathersdk.utils import NumericRange
from .._testing_utils import assert_approx_eq, is_testing_in_vm


@pytest.mark.flaky(reruns=5, reruns_delay=1.0)
def test_exponential_timeout():
    sleep_time = 0.3
    eps = 0.10 if is_testing_in_vm() else 0.03
    num_tries = 3

    err = None
    for _ in range(num_tries):  # Sometimes, we have to try multiple times because of slow systems.
        try:
            start_time = currtime()
            time.sleep(sleep_time)
            assert_approx_eq(timediff(start_time), sleep_time, rel=eps, abs=eps)

            start_time = currtime()
            time_func = lambda: None if timediff(start_time) < sleep_time else timediff(start_time)
            result = exponential_timeout(sleep_time * 2, time_func)
            assert_approx_eq(result, sleep_time, rel=eps, abs=eps)
            
            err = None  # Clear the error if we pass on a retry
        except AssertionError as e:
            err = e
    
    if err is not None:
        raise err

    with pytest.raises(TimeoutError):
        start_time = currtime()
        exponential_timeout(sleep_time * 0.5, time_func)


def test_currtime_works_for_pydantic():
    class MyClass(PyDBaseModel):
        timestamp: FeatherTime
    MyClass(timestamp=currtime())
    MyClass(timestamp=FeatherTime(1.0))


def test_get_matching_wall_currtime_times():
    start_curr, start_wall = currtime(), time.time()
    currtime_t, wall_clock_t, acc_bounds = get_matching_wall_currtime_times()

    assert acc_bounds in NumericRange(0, 1/1000.0), f"Time accuracy is not within 1ms: {acc_bounds}"
    assert start_curr <= currtime_t <= currtime(), f"Currtime is not within the start time and now"
    assert start_wall <= wall_clock_t <= time.time(), f"Wall clock time is not within the start time and now"


def test_time_conversions():  # Mostly just to make sure we don't accidentally change these functions.
    times = [1.0, -1000.0, 1000, 1000000, 17254, 182647126]
    for v in times:
        assert us2s(v) == v / 1_000_000
    for v in times:
        assert ms2s(v) == v / 1_000
    for v in times:
        assert s2us(v) == v * 1_000_000
 