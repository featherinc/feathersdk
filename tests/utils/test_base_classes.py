import time
import pytest
from feathersdk.utils.base_classes import *
from feathersdk.utils.time import currtime, timediff


def test_steppable():
    class A(Steppable):
        def __init__(self, operating_frequency: float = 10, sleep_between_steps: bool = False):
            super().__init__(operating_frequency=operating_frequency, sleep_between_steps=sleep_between_steps)
        def _step_impl(self):
            pass
    
    class B(A):
        def __init__(self):
            super().__init__(operating_frequency=10, sleep_between_steps=True)
        def _step_impl(self):
            pass
    
    a = A()
    assert a.operating_frequency == 10
    assert a.last_step_time == 0

    start = currtime()
    a.step()
    assert start <= a.last_step_time <= currtime()

    # Make sure step only happens once per operating frequency
    a.step()
    start_step_time = a.last_step_time
    while True:
        if timediff(start_step_time) > 0.05:
            break
        a.step()
        assert a.last_step_time == start_step_time
    
    time.sleep(0.1)
    a.step()
    assert a.last_step_time > start_step_time

    # Check we sleep between steps
    b = B()
    assert b.last_step_time == 0
    b.step()
    assert b.last_step_time > 0
    last_step_time = b.last_step_time

    b.step()
    assert b.last_step_time > last_step_time


def test_enum_keyed_dict():
    class E(UniqueEnum):
        A = 1
        B = 2
        C = 3

    # Valid: all enum values as keys, no extra keys
    d = EnumKeyedDict(E, {E.A: 10, E.B: 20, E.C: 30})
    assert d == {E.A: 10, E.B: 20, E.C: 30}
    
    # Invalid: missing enum value, and extra key
    with pytest.raises(ValueError, match="Enum value .* not found in dict"):
        EnumKeyedDict(E, {E.A: 10, E.B: 20})
    with pytest.raises(ValueError, match="Key .* not found in enum class"):
        EnumKeyedDict(E, {E.A: 10, E.B: 20, E.C: 30, "X": 0})

    # Ensure we have normal dictionary operations (if superclass is changed, then we have to add more tests)
    assert isinstance(d, dict)

    # update_inplace
    x = d.update_inplace({E.B: 21, E.C: 22})
    assert d == {E.A: 10, E.B: 21, E.C: 22}
    assert x is d

    # Frozen
    d = FrozenEnumKeyedDict(E, {E.A: 10, E.B: 20, E.C: 30})
    with pytest.raises(TypeError, match="FrozenEnumKeyedDict is frozen,"):
        d[E.A] = 12
    with pytest.raises(TypeError, match="FrozenEnumKeyedDict is frozen,"):
        d.x = 12
    hash(d)


def test_abortable():
    ran_abort = False

    class A(Abortable):
        def _abort_impl(self):
            nonlocal ran_abort
            ran_abort = True

            assert self.is_aborted()
            assert not self.abort_completed()

            with pytest.raises(AbortedError, match="A is aborted"):
                self.assert_not_aborted()
            self.assert_not_abort_completed()
        
        def __repr__(self):
            return f"{self.__class__.__name__}"
    
    a = A()
    assert not a.is_aborted()
    assert not a.abort_completed()
    a.assert_not_aborted()
    a.assert_not_abort_completed()

    a.abort()
    assert a.is_aborted()
    assert a.abort_completed()
    with pytest.raises(AbortedError, match="A is aborted"):
        a.assert_not_aborted()
    with pytest.raises(AbortedError, match="A has completed its abort logic"):
        a.assert_not_abort_completed()


def test_super_new():
    call_order = []

    class A:
        def __new__(cls, *args, **kwargs):
            call_order.append(("A", *args, kwargs))
            return super_new(A, cls, *args, **kwargs)
    
    class B(A):
        def __new__(cls, *args, **kwargs):
            call_order.append(("B", *args, kwargs))
            return super_new(B, cls, *args, **kwargs)

    class C(A):
        def __new__(cls, *args, **kwargs):
            call_order.append(("C", *args, kwargs))
            return super_new(C, cls, *args, **kwargs)
    
    class D(C, B):
        def __new__(cls, *args, **kwargs):
            call_order.append(("D", *args, kwargs))
            return super_new(D, cls, *args, **kwargs)
    
    d = D(1, None, a="a", x=2)
    assert call_order == [
        ("D", 1, None, {"a": "a", "x": 2}), 
        ("C", 1, None, {"a": "a", "x": 2}), 
        ("B", 1, None, {"a": "a", "x": 2}), 
        ("A", 1, None, {"a": "a", "x": 2})
    ]


def test_no_dupe_dict():
    with pytest.raises(ValueError, match="Duplicate key `a` found in dictionary"):
        no_dupe_dict([('a', 1), ('b', 2), ('a', 3)])
    assert no_dupe_dict([('a', 1), ('b', 2), ('c', 3)]) == {'a': 1, 'b': 2, 'c': 3}
