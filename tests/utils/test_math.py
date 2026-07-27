from feathersdk.utils.math import *
import numpy as np
import pytest
from feathersdk.configs import PyDBaseModel


def test_numeric_range():
    # Initialization
    r1 = NumericRange(0, 10)
    r2 = NumericRange(-5.5, 5.4)
    with pytest.raises(ValueError, match="Invalid range: 10 > 0"):
        NumericRange(10, 0)
    
    # Mix, max, and span
    assert r1.min == 0 and r1.max == 10.0
    assert r2.min == -5.5 and r2.max == 5.4
    assert r1.span() == 10
    assert r2.span() == 10.9

    # Clamping values
    assert r1.clamp(5) == 5 and r1.clamp(0) == 0 and r1.clamp(10) == 10
    assert r1.clamp(-1) == 0 and r1.clamp(11.0) == 10
    assert r2.clamp(5) == 5 and r2.clamp(-5.5) == -5.5 and r2.clamp(5.4) == 5.4
    assert r2.clamp(-6) == -5.5 and r2.clamp(5.5) == 5.4

    # Contains
    assert 5 in r1 and 0 in r1 and 10 in r1
    assert -1 not in r1 and 11 not in r1
    assert NumericRange(2, 8) in r1
    assert NumericRange(-0.001, 5) not in r1
    assert NumericRange(5, 11) not in r1
    assert NumericRange(1, 10) in r1

    # Arithmetic
    assert r1 + 1 == NumericRange(1, 11) and 1 + r1 == NumericRange(1, 11) and r1 + 1 is not r1
    assert r1 - 1.0 == NumericRange(-1, 9.0)
    assert r1 * 3.0 == NumericRange(0, 30) == 3.0 * r1
    assert r1 / 2 == NumericRange(0, 5)
    assert (r1 + 1.0) * 3 / 2 == NumericRange(1.5, 16.5)

    # Tolerance range
    assert NumericRange.tolerance_range(10, 0.1) == NumericRange(9, 11)
    with pytest.raises(ValueError, match="Tolerance percentage must be between 0.0 and 1.0"):
        NumericRange.tolerance_range(10, 1.1)

    # Repr can be eval'd to get the original object, and equality works
    assert eval(repr(r1)) == r1 and eval(repr(r2)) == r2
    assert r1 != r2

    # Assert in range
    r1.assert_in_range(1)
    r1.assert_in_range(10)
    with pytest.raises(ValueError, match="value is out of range"):
        r1.assert_in_range(-0.001)
    with pytest.raises(ValueError, match="value is out of range"):
        r1.assert_in_range(11)
    with pytest.raises(ValueError, match="foo is out of range"):
        r1.assert_in_range(-1, obj_name="foo")
    
    r1.assert_in_range(1, left_endpoint=False, right_endpoint=False)
    r1.assert_in_range(10, left_endpoint=False, right_endpoint=True)
    with pytest.raises(ValueError, match="value is out of range"):
        r1.assert_in_range(0, left_endpoint=False, right_endpoint=False)
    with pytest.raises(ValueError, match="value is out of range"):
        r1.assert_in_range(10.0, left_endpoint=False, right_endpoint=False)
    
    # SequencedMixin: len, __getitem__, __iter__
    assert len(r1) == 2
    assert r1[0] == 0 and r1[1] == 10
    assert list(r1) == [0, 10]
    with pytest.raises(IndexError):
        r1[2]


def test_constrained_range():
    class A(PyDBaseModel):
        r: ConstrainedRange(NumericRange(0, 10))
    
    for r in [NumericRange(11, 20), NumericRange(9, 20), NumericRange(-1, 20), NumericRange(-0.0001, 3)]:
        with pytest.raises(ValueError, match="is not within allowed range"):
            A(r=r)
    for r in [NumericRange(0, 10), NumericRange(1.0, 9), NumericRange(10, 10), NumericRange(0, 0.0)]:
        assert A(r=r).r == r


def test_np2py_numeric():
    assert np2py_numeric(None) is None
    assert np2py_numeric(1) is 1
    assert np2py_numeric(1.0) == 1.0
    assert np2py_numeric(np.int8(1)) is 1
    assert np2py_numeric(np.int16(5)) is 5
    assert np2py_numeric(np.uint32(13)) is 13
    assert np2py_numeric(np.int64(-1)) is -1
    assert np2py_numeric(np.float32(1.5)) == 1.5
    assert np2py_numeric(np.float64(-1.5)) == -1.5
    assert type(np2py_numeric(np.int8(1))) is int
    assert type(np2py_numeric(np.uint64(2**62))) is int
    assert type(np2py_numeric(np.float32(1.5))) is float
    assert type(np2py_numeric(np.float64(-1.5))) is float


def test_deg2rad_and_rad2deg():
    assert deg2rad(0) == 0
    assert deg2rad(90) == pi / 2
    assert deg2rad(180) == pi
    assert deg2rad(270) == 3 * pi / 2
    assert deg2rad(360) == 2 * pi
    assert deg2rad(720) == 4 * pi
    assert rad2deg(0) == 0
    assert rad2deg(pi / 2) == 90
    assert rad2deg(pi) == 180
    assert rad2deg(3 * pi / 2) == 270
    assert rad2deg(2 * pi) == 360
    assert rad2deg(4 * pi) == 720
    for v in np.random.uniform(low=-1000, high=1000, size=100):
        assert rad2deg(deg2rad(v)) == pytest.approx(v)
        assert deg2rad(rad2deg(v)) == pytest.approx(v)


def test_event_throttler():
    # We should be able to send at infinite speed up until rate/leniency, then very next message should overload
    for rate in [1.0, 100.0, 3000.0]:
        for leniency in [0.5, 1.0, 100.0, 300.0]:
            if leniency > rate:
                with pytest.raises(ValueError, match="leniency is out of range"):
                    EventThrottler(max_rate=rate, leniency=leniency)
                continue
            
            throttler = EventThrottler(max_rate=rate, leniency=leniency)
            for _ in range(int(rate / leniency)):
                throttler.new_event(_time_diff=0)
            with pytest.raises(EventOverloadError):
                throttler.new_event(_time_diff=0)
            throttler.reset()
            for _ in range(int(rate / leniency)):
                throttler.new_event(_time_diff=0)


def test_version():
    v1, v2, v3, v4 = Version("1.0.0"), Version("1.2.1"), Version("1.10.0"), Version("2.0.0")
    assert v1 < v2 < v3 < v4 and v1 <= v2 <= v3 <= v4 and v4 > v3 > v2 > v1 and v4 >= v3 >= v2 >= v1
    assert v1 == Version("1.0.0") and v2 == Version("1.2.1") and v3 == Version("1.10.0") and v4 == Version("2.0.0")
    assert v1 <= Version("1.0.0") and v2 <= Version("1.2.1") and v3 <= Version("1.10.0") and v4 <= Version("2.0.0")
    assert v1 >= Version("1.0.0") and v2 >= Version("1.2.1") and v3 >= Version("1.10.0") and v4 >= Version("2.0.0")
    assert v1 != v2 and v1 != v3 and v1 != v4 and v2 != v3 and v2 != v4 and v3 != v4

    class _PydanticTest(PyDBaseModel):
        v: Version
    a = _PydanticTest(v="1.0.0")
