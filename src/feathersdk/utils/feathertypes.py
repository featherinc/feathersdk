import sys
import types
from inspect import Parameter, isclass
import numpy as np
from enum import Enum, Flag, EnumMeta, unique as unique_enum
from typing import Union, TypedDict, Literal, Optional, Tuple, List, Dict, Any, TypeVar, Callable, Generic, TextIO, \
    Type, TYPE_CHECKING, Sequence, NamedTuple, Iterable, get_origin as get_type_origin, get_args as get_type_args, \
    Iterator, Protocol, NoReturn, overload, runtime_checkable, Generator, ForwardRef, Final, final, Set, cast
from types import TracebackType, FrameType, ModuleType, MethodType
from typing_extensions import Self, ParamSpec, deprecated, Annotated, TypeAlias
from abc import ABC, ABCMeta, abstractmethod
from pathlib import Path

if TYPE_CHECKING:
    from feathersdk.utils.math import NumericRange


class UniqueEnumMeta(EnumMeta):
    def __new__(mcls, name, bases, namespace, **kwargs):
        return unique_enum(super().__new__(mcls, name, bases, namespace, **kwargs))

class UniqueEnum(Enum, metaclass=UniqueEnumMeta):
    """An enum that ensures all values are unique."""
    @classmethod
    def get_by_name(cls, name: str) -> Self:
        """Get an enum value by name."""
        try:
            return next(v for v in cls if v.name == name)  # TODO: speed up with dictionary?
        except StopIteration:
            raise ValueError(f"`{cls.__name__}` has no value with name {name}")

class UniqueIntEnum(int, UniqueEnum):
    """An int enum that ensures all values are unique."""
    @classmethod
    def range(cls) -> 'NumericRange':
        from feathersdk.utils.math import NumericRange  # Circular import
        return NumericRange(min(cls), max(cls))

class UniqueFlagEnum(Flag, UniqueEnum):
    """A flag enum that ensures all values are unique."""


P = ParamSpec("P")  # Parameter specification
R = TypeVar("R")  # Generic return type
T = TypeVar("T")  # Generic type
U = TypeVar("U")  # Generic type # 2
TEnum = TypeVar("TEnum", bound=UniqueEnum)
TExc = TypeVar('TExc', bound=Exception)
TType = TypeVar("TType", bound=type)
TKey = TypeVar("TKey")
TValue = TypeVar("TValue")


if TYPE_CHECKING:
    from _typeshed import SupportsWrite, SupportsRead, SupportsFlush
else:
    _TSupportsReadWrite = TypeVar("_TSupportsReadWrite")
    @runtime_checkable
    class SupportsRead(Protocol, Generic[_TSupportsReadWrite]):
        def read(self, __n: int = ...) -> _TSupportsReadWrite: ...
    @runtime_checkable
    class SupportsWrite(Protocol, Generic[_TSupportsReadWrite]):
        def write(self, __s: _TSupportsReadWrite) -> object: ...
    class SupportsFlush(Protocol):
        def flush(self) -> object: ...

@runtime_checkable
class FlushableStream(SupportsWrite, SupportsFlush, Protocol):
    """A stream that can be flushed."""
    def close(self) -> None: ...


NumericType = Union[int, float, np.integer, np.floating]
"""Types we know that can be converted into scalar values. Works with int(), float(), and numpy"""

NpDtype: TypeAlias = Union[type, np.dtype]
"""A numpy dtype or a Python type that can be converted into a numpy dtype."""

TNumeric = TypeVar("TNumeric", bound=NumericType)

TypeHint = Any
"""Type of a type hint. TODO: figure out what this should be later."""


class _SentinelSingleton:
    _sentinel: Optional[Self] = None

    def __new__(cls) -> Self:
        if cls._sentinel is not None:
            return cls._sentinel
        cls._sentinel = super().__new__(cls)
        return cls._sentinel
    
    def __repr__(self) -> str:
        return "<SENTINEL>"
    
    def __str__(self) -> str:
        return self.__repr__()


SentinelType: TypeAlias = _SentinelSingleton
"""Type of the sentinel object."""

SENTINEL: SentinelType = _SentinelSingleton()
"""Sentinel object, often used to indicate that a default value is not provided."""


def get_union_types(union: type) -> List[type]:
    """Get the types of a union.
    
    Normal isinstance() check doesn't work for unions in Python 3.9 and earlier, so we need to use this function.
    """
    return get_type_args(union) if sys.version_info < (3, 10) else union


# Types of builtin objects that aren't easy to access
NoneType = type(None)
"""Type of the None object."""
DictItemsType = type({}.items())
"""Type of the items() method of a dictionary."""
ExceptionType = type(BaseException)  # Have to use type() due to inability to use subscripted generics with isinstance()
"""Type of an exception."""

# Types of commonly used objects
PathLike = Union[str, Path]
"""Type of a path-like object."""


def annotation_allows_type(annot: Any, type_to_check: type, skip_annots: Optional[Iterable[str]] = None) -> bool:
    """Check if a type annotation allows for the given type."""
    if skip_annots is not None and annot in skip_annots:
        return False
    
    if isinstance(annot, str):
        try:
            annot = eval(annot)
        except NameError as e:
            raise NameError(f"Failed to evaluate annotation \"{annot}\"") from e
    
    if annot in [Parameter.empty, Any, type_to_check]:
        return True
    
    # Recursively check if any of the union args allow the given type
    if get_type_origin(annot) in [Union, getattr(types, 'UnionType', None)]:
        return any(annotation_allows_type(arg, type_to_check) for arg in get_type_args(annot))
    
    return False


# Explicit exports and re-exports for mypy. TODO: find a better way to do this...
__all__ = ["Any", "Callable", "Dict", "Generic", "Iterable", "List", "Literal", "NamedTuple", "Optional", "ParamSpec", 
           "Self", "Sequence", "TYPE_CHECKING", "TextIO", "Tuple", "Type", "TypedDict", "TypeVar", "Union", "Iterator",
           "get_type_args", "get_type_origin", "deprecated", "get_union_types", "Protocol", "P", "R", "T", "TEnum", 
           "TExc", "NoReturn", "U", "SENTINEL", "NumericType", "TNumeric", "overload", "ABC", "UniqueEnum", "Path",
           "abstractmethod", "SupportsWrite", "SupportsRead", "TType", "runtime_checkable", "isclass", "Generator", 
           "UniqueIntEnum", "NoneType", "DictItemsType", "UniqueEnumMeta", "ABC", "abstractmethod", "PathLike", "Final",
           "annotation_allows_type", "FrameType", "Annotated", "TypeHint", "ForwardRef", "ABCMeta", "TypeAlias", "Set",
           "FlushableStream", "SentinelType", "final", "ExceptionType", "NpDtype", "TracebackType", "ModuleType",
           "TKey", "TValue", "cast", "MethodType"]
