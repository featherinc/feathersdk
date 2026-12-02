import sys
import types
from inspect import Parameter, isclass
import numpy as np
from enum import Enum, EnumMeta, unique as unique_enum, _EnumDict
from typing import (
    Union, Optional, Tuple, List, Dict, Any, TypeVar, Callable, Generic, TextIO, BinaryIO, Type, cast, ContextManager,
    TYPE_CHECKING, Sequence, NamedTuple, Iterable, Iterator, NoReturn, overload, Generator, ForwardRef, Set,
)
from types import TracebackType, FrameType, ModuleType, MethodType
from typing_extensions import (
    Self, ParamSpec, deprecated, Annotated, TypeAlias, TypedDict, Literal, get_origin as get_type_origin, 
    get_args as get_type_args, Protocol, runtime_checkable, Final, final,
)
from abc import ABC, ABCMeta, abstractmethod
from pathlib import Path
from contextlib import nullcontext


class UniqueEnumMeta(EnumMeta):
    def __new__(mcls, name: str, bases: Tuple[type, ...], namespace: _EnumDict, **kwargs: Any) -> Type[Enum]:
        # EnumMeta.__new__ is typed as Self, which unique() will not accept as type[Enum].
        cls = cast(Type[Enum], super().__new__(mcls, name, bases, namespace, **kwargs))
        return unique_enum(cls)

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
    def range(cls) -> Tuple[int, int]:
        return min(cls), max(cls)


P = ParamSpec("P")  # Parameter specification
R = TypeVar("R")  # Generic return type
T = TypeVar("T")  # Generic type
U = TypeVar("U")  # Generic type # 2
TEnum = TypeVar("TEnum", bound=UniqueEnum)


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

TStreamOutput = TypeVar("TStreamOutput", contravariant=True)

@runtime_checkable
class FlushableStream(SupportsWrite[TStreamOutput], SupportsFlush, Protocol, Generic[TStreamOutput]):
    """A stream that can be flushed."""
    def close(self) -> None: ...


IntLike = Union[int, np.integer]
"""An integer, including numpy integer scalars."""

FloatLike = Union[float, np.floating]
"""A float, including numpy floating scalars."""

NumericType = Union[IntLike, FloatLike]
"""Types we know that can be converted into scalar values. Works with int(), float(), and numpy"""

NpDtype: TypeAlias = Union[type, np.dtype]
"""A numpy dtype or a Python type that can be converted into a numpy dtype."""

TNum = TypeVar("TNum", bound=NumericType)
"""TypeVar bound to NumericType."""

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


if sys.version_info >= (3, 8):
    from functools import cached_property
else:
    _CACHED_PROPERTY_NOT_FOUND = object()

    class cached_property:
        """Compute a property once per instance and store it on the instance.

        Matches ``functools.cached_property`` (Python 3.8+): the result is written to
        ``instance.__dict__[attrname]`` so later lookups hit the instance dict.
        """

        def __init__(self, func: Callable[[Any], T]) -> None:
            self.func = func
            self.attrname: Optional[str] = None
            self.__doc__ = func.__doc__

        def __set_name__(self, owner: type, name: str) -> None:
            assert self.attrname is None or self.attrname == name
            self.attrname = name

        def __get__(self, instance: Optional[Any], owner: Optional[type] = None) -> Any:
            try:
                return instance.__dict__[self.attrname]
            except KeyError:
                val = self.func(instance)
                instance.__dict__[self.attrname] = val
                return val


if sys.version_info >= (3, 10):
    from types import NoneType
else:
    NoneType = type(None)


def get_union_types(union: Any) -> Tuple[Any, ...]:
    """Get the types of a union.
    
    Normal isinstance() check doesn't work for unions in Python 3.9 and earlier, so we need to use this function.
    The result is always a tuple of member types, which isinstance() accepts on every supported Python.
    """
    return get_type_args(union)


# Types of builtin objects that aren't easy to access
ExceptionTypeHint = Type[BaseException]
"""Type hint for an exception. Use as a type hint, can't be used with isinstance()"""

# Types of commonly used objects
PathLike = Union[str, Path]
"""Type of a path-like object."""


def annotation_allows_type(annot: TypeHint, type_to_check: type, skip_annots: Optional[Iterable[str]] = None) -> bool:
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


def ensure(value: Union[T, SentinelType, None]) -> T:
    """Assert that a value is not None or the sentinel object and return it."""
    if value is None or isinstance(value, SentinelType):
        raise ValueError(f"Value is {SENTINEL if isinstance(value, SentinelType) else 'None'}")
    return value


def assert_nonsentinel(value: Union[T, SentinelType]) -> T:
    """Assert that a value is not the sentinel object and return it."""
    if isinstance(value, SentinelType):
        raise ValueError(f"Value is {SENTINEL}")
    return value


# Explicit exports and re-exports for mypy. TODO: find a better way to do this...
__all__ = ["Any", "Callable", "Dict", "Generic", "Iterable", "List", "Literal", "NamedTuple", "Optional", "ParamSpec", 
           "Self", "Sequence", "TYPE_CHECKING", "TextIO", "BinaryIO", "Tuple", "Type", "TypedDict", "TypeVar", "Union",
           "Iterator", "get_type_args", "get_type_origin", "deprecated", "get_union_types", "Protocol", "P", "R", "T",
           "TEnum", "NoReturn", "U", "SENTINEL", "IntLike", "FloatLike", "NumericType", "TNum", "overload",
           "Path", "abstractmethod", "SupportsWrite", "SupportsRead", "runtime_checkable", "isclass", "ABC",
           "UniqueIntEnum", "UniqueEnumMeta", "ABC", "abstractmethod", "PathLike", "Final",
           "annotation_allows_type", "FrameType", "Annotated", "TypeHint", "ForwardRef", "ABCMeta", "TypeAlias", "Set",
           "FlushableStream", "SentinelType", "final", "ExceptionTypeHint", "NpDtype", "TracebackType", "ModuleType",
           "cast", "MethodType", "ContextManager", "nullcontext", "Generator", "NoneType",
           "cached_property", "ensure", "assert_nonsentinel", "ExceptionTypeHint", "UniqueEnum"]
