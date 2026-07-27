import pytest
from feathersdk.utils.feathertypes import *
from feathersdk.utils.math import NumericRange
from inspect import Parameter


def test_annotation_allows_type():
    assert annotation_allows_type(str, str)
    assert annotation_allows_type('Union[int, str]', str)
    assert annotation_allows_type(Union[int, Literal[1], Optional[Union[Union[str, int], Literal[1]]]], str)

    assert annotation_allows_type(Any, int)
    assert annotation_allows_type('Any', str)
    assert annotation_allows_type(Parameter.empty, None)


def test_unique_enum():
    class A(UniqueEnum):
        A = 1
        B = 2
    with pytest.raises(ValueError, match="duplicate values found in <enum 'E'>: C -> A"):
        class E(UniqueEnum):
            A = 1
            C = 1
    class C(UniqueIntEnum):
        A = 1
        B = 2
    class D(UniqueIntEnum):
        A = -17
        B = -16
        S = 4
        Z = 31
    with pytest.raises(ValueError, match="duplicate values found in <enum 'C'>: C -> A"):
        class C(UniqueIntEnum):
            A = 1
            C = 1
    with pytest.raises(ValueError, match="invalid literal for int()"):
        class D(UniqueIntEnum):
            A = 'a'
    
    assert A.get_by_name('A') == A.A
    assert A.get_by_name('B') == A.B
    with pytest.raises(ValueError, match="`A` has no value with name C"):
        A.get_by_name('C')
    assert C.get_by_name('A') == C.A
    assert C.get_by_name('B') == C.B
    with pytest.raises(ValueError, match="`C` has no value with name C"):
        C.get_by_name('C')
    
    assert C.range() == NumericRange(1, 2)
    assert D.range() == NumericRange(-17, 31)


def test_sentinel():
    assert SENTINEL is SENTINEL
    assert SENTINEL == SENTINEL
    assert SENTINEL is SentinelType() is SentinelType() is SentinelType() is SentinelType() is SENTINEL
    assert isinstance(SENTINEL, SentinelType)
