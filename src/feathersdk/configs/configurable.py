"""Contains base classes for configs and objects that require them"""
import inspect
from feathersdk.utils.feathertypes import (
    Dict, Any, get_union_types, PathLike, Path, Self, Union, SupportsWrite, Optional, Type, SupportsRead, Generator, 
    ensure, get_type_origin, Literal, get_type_args, NoneType, isclass, UniqueEnum, TypeVar, TypeHint, Set, ForwardRef,
    Tuple, ABCMeta, cast, Generic, Callable,
)
from feathersdk.utils.files import thread_safe_file_writer
from pydantic import BaseModel as _PydanticBaseModel, ConfigDict as PyDConfigDict, Field as PyDField, \
    model_validator as pyd_model_validator, AfterValidator as PyDAfterValidator, \
    BeforeValidator as PyDBeforeValidator, field_validator as pyd_field_validator, ValidationError
from pydantic_core import PydanticUndefined


TEST_DEFAULT = "testing_default"
"""The key in the json_schema_extra dictionary to use for the testing default value."""


assert get_union_types(PathLike) == (str, Path)
"""We assume this below in the PyDBaseModel just to make the type checker happy."""


class PyDBaseModel(_PydanticBaseModel):
    """A base pydantic model"""
    def json_dump(
        self: Self, file_path: Union[PathLike, SupportsWrite[str]], perms: Optional[int] = None, **kwargs: Any
    ) -> None:
        """Dump this object to a JSON file or IO stream.

        Args:
            file_path: The path to the file to write to, or an IO stream to write to.
            perms: The permissions to set on the final file. Should be a value between 0o000 and 0o777.
            kwargs: Additional keyword arguments to pass to `model_dump_json`.
        """
        if isinstance(file_path, (str, Path)):
            with thread_safe_file_writer(file_path, 'w', perms=perms) as f:
                f.write(self.model_dump_json(**kwargs))
        else:
            file_path.write(self.model_dump_json(**kwargs))
    
    @classmethod
    def json_load(cls: Type[Self], file_path: Union[PathLike, SupportsRead[str]], **kwargs: Any) -> Self:
        """Load this object from a JSON file or IO stream."""
        if isinstance(file_path, (str, Path)):
            with open(file_path, "r") as f:
                return cls.model_validate_json(f.read(), **kwargs)
        else:
            return cls.model_validate_json(file_path.read(), **kwargs)
    
    def model_dump_dict(self) -> Dict[str, Any]:
        """Dump this object to a dictionary of plain python values (no serialization)"""
        return {k: getattr(self, k) for k in type(self).model_fields.keys()}

    def __iter__(self) -> Generator[Any, None, None]:
        yield from self.model_dump().values()
    
    @classmethod
    def _test_default(cls: Type[Self], **kwargs: Any) -> Self:
        """Get a set of default values for the model. Kwargs will override the defaults."""
        ret = {}
        for name, field in cls.model_fields.items():
            if field.default not in [None, PydanticUndefined]:
                ret[name] = field.default
                continue
            elif field.default_factory is not None and cast(object, field.default_factory) is not PydanticUndefined:
                ret[name] = field.get_default(call_default_factory=True, validated_data=ret)
                continue
            elif isinstance(field.json_schema_extra, dict) and TEST_DEFAULT in field.json_schema_extra.keys():
                ret[name] = field.json_schema_extra[TEST_DEFAULT]
                continue

            # Could not make good default, attempt to create ourselves.
            ret[name] = _create_default_for_annotation(ensure(field.annotation), name)
            
        ret.update({k: v for k, v in kwargs.items() if k in ret})
        return cls(**ret)

    def frozen_copy(self: Self) -> Self:
        """Return a copy whose fields cannot be changed. Nested configs are frozen too.

        Containers and nested configs are copied. Other objects, such as streams and loggers, stay shared so the
        caller still owns them. Only this instance is frozen. The caller's instance stays mutable.
        """
        def frozen_value(value: Any) -> Any:
            if isinstance(value, PyDBaseModel):
                return value.frozen_copy()
            if isinstance(value, dict):
                return {k: frozen_value(v) for k, v in value.items()}
            if isinstance(value, (list, tuple, set)):
                return type(value)(frozen_value(item) for item in value)
            return value

        copied = self.model_copy(deep=False)
        for name in type(copied).model_fields:
            object.__setattr__(copied, name, frozen_value(getattr(copied, name)))
        object.__setattr__(copied, "__copy_frozen__", True)

        return copied

    def __setattr__(self, name: str, value: Any) -> None:
        if self.__dict__.get("__copy_frozen__"):
            raise RuntimeError("Cannot set attributes on a frozen config.")
        super().__setattr__(name, value)

    def __delattr__(self, name: str) -> None:
        if self.__dict__.get("__copy_frozen__"):
            raise RuntimeError("Cannot delete attributes on a frozen config.")
        super().__delattr__(name)


def _create_default_for_annotation(annotation: object, name: str) -> Any:
    """Create a default value for a type annotation.

    ``annotation`` is ``object`` so this accepts both ``type`` and Pydantic 2.14's ``TypeForm``.
    """
    ann = cast(Type[Any], annotation)
    if ann in [int, float]:
        return ann(0)
    elif ann in [str]:
        return ""
    elif ann in [bool]:
        return False
    elif ann in [list, tuple, set, dict]:
        return ann()
    elif get_type_origin(ann) is Literal:
        lit_args = get_type_args(ann)
        if len(lit_args) == 0:
            raise ValueError(f"Literal field `{name}` has no values: `{annotation}`")
        return lit_args[0]
    elif get_type_origin(ann) is Union:
        union_args = get_type_args(ann)
        if len(union_args) == 0:
            raise ValueError(f"Union field `{name}` has no values: `{annotation}`")
        # Optional fields are a union with None. Keep None instead of inventing the other member.
        if any(arg is NoneType for arg in union_args):
            return None
        return _create_default_for_annotation(union_args[0], f"{name}.Union")
    elif isclass(ann) and issubclass(ann, UniqueEnum):
        return list(ann)[0]
    elif isclass(ann) and issubclass(ann, PyDBaseModel):
        return ann._test_default()
    else:
        raise ValueError(f"Could not create default for field `{name}` with annotation `{annotation}`")


TConfig = TypeVar("TConfig", bound=PyDBaseModel, covariant=True)


class PyDFrozenBaseModel(PyDBaseModel):
    """A frozen pydantic model. Cannot be modified after initialization."""
    model_config = PyDConfigDict(frozen=True)


_CONFIGURABLE_CLASS_TO_CONFIG: Dict[str, Union[Type[PyDBaseModel], TypeVar]] = {}
"""A dictionary mapping configurable class names to their configuration classes or TypeVars."""


_CONFIG_CLASS_TO_CONFIGURABLE: Dict[str, Type['Configurable[PyDBaseModel]']] = {}
"""A dictionary mapping configuration class names to their configurable classes."""


def _resolve_for_class(name: str, cls: type, subst: Dict[TypeVar, TypeHint], seen: Set[type]) -> Union[TypeHint, None]:
    """Resolve the config type-expression for an already-created class, expressed in its typevars."""
    if cls in seen:
        raise TypeError(f"Cyclic configurable inheritance while resolving config type for {name}: {cls}")
    seen = set(seen)
    seen.add(cls)

    exprs = [v for v in list(set([_get_expected_from_TH(name, ob, subst, seen) 
                for ob in getattr(cls, "__orig_bases__", ())])) if v is not None]

    if len(exprs) == 0:
        return None
    if len(exprs) > 1:  # I don't this is reachable since any Configurable already has # of config types checked?
        raise TypeError(f"Configurable `{name}` has multiple conflicting config types via `{cls.__name__}`: {exprs}")
    return exprs[0]


def _get_expected_from_TH(
    name: str, t_hint: Any, subst: Optional[Dict[TypeVar, TypeHint]] = None, seen: Optional[Set[type]] = None
) -> Union[TypeHint, None]:
    """Returns the expected config type implied by a Type Hint, or None if the type hint is not for a config class."""
    subst, seen = ({}, set()) if subst is None else (subst, seen)
    origin, args = get_type_origin(t_hint), get_type_args(t_hint)
    if origin is None:
        origin, args = t_hint, ()

    def _substitute_typevars(th: TypeHint) -> TypeHint:
        if isinstance(th, ForwardRef):
            raise TypeError(f"Configurable `{name}`'s config type `{th}` is a forward reference which is not allowed. "
                            f"Remove the quote marks around the class name.")
        return subst.get(th, th) if isinstance(th, TypeVar) else th

    # Direct: Configurable[...]
    if origin is Configurable:
        if len(args) != 1:
            raise TypeError(f"Configurable base must be parameterized as `Configurable[TConfig]`, got: `{t_hint!r}`")
        return _substitute_typevars(args[0])

    # Indirect: SomeBase[...] where SomeBase ultimately inherits Configurable[...]
    if isclass(origin) and issubclass(origin, Configurable):
        params: Tuple[TypeVar, ...] = getattr(origin, "__parameters__", ())

        # If the base is parameterized (e.g. Base[X]), map its type vars to the provided args.
        next_subst = dict(subst)
        if args:
            if len(params) != len(args):
                raise TypeError(f"`{origin.__name__}` expects {len(params)} type params, got {len(args)}: {t_hint!r}")
            for tv, arg in zip(params, args):
                next_subst[tv] = _substitute_typevars(arg)

        expr = _resolve_for_class(name, origin, next_subst, ensure(seen))
        return expr

    return None


def _get_expected_config_class(name: str, dct: Dict[str, Any]) -> Union[Type[PyDBaseModel], TypeVar]:
    """Infer the config type for a `Configurable` subclass from its declared generic bases.

    Requirements:
    - A `Configurable` subclass must either directly inherit from `Configurable[MyConfig]`, OR
      inherit from some other base that ultimately passes a config type down to `Configurable[...]`.
    - The inferred config "type" must be either:
      - a subclass of `PyDBaseModel`, OR
      - a `TypeVar` whose bound is a subclass of `PyDBaseModel`.
    - Multiple inheritance paths that imply conflicting config types are rejected.

    Notes:
    - We rely on `__orig_bases__` so we can see the user-declared generic parameters.
    """
    if "__orig_bases__" not in dct:
        raise TypeError(f"Configurable `{name}` needs to specify its generic parameters via a type variable.")

    implied = [v for v in list(set([_get_expected_from_TH(name, ob) for ob in dct["__orig_bases__"]])) if v is not None]
    if len(implied) == 0:  # I don't think this is reachable since we only get called from the metaclass?
        raise TypeError(f"Configurable `{name}` must have parent class `Configurable[...]` (directly or indirectly).")
    if len(implied) > 1:
        raise TypeError(f"Configurable `{name}` has multiple conflicting config types: {implied}")

    expected = implied[0]

    # Don't allow PyDBaseModel or PyDFrozenBaseModel as expected config types.
    if expected is PyDBaseModel or expected is PyDFrozenBaseModel:
        names = f"`{PyDBaseModel.__name__}` or `{PyDFrozenBaseModel.__name__}`"
        raise TypeError(f"Configurable `{name}`'s config type `{expected}` must not be {names}")

    # Validate expected type expression
    if isinstance(expected, TypeVar):
        bound = expected.__bound__
        if bound is None or not isclass(bound) or not issubclass(bound, PyDBaseModel):
            raise TypeError(f"Configurable `{name}`'s config TypeVar `{expected}` must be bound to `PyDBaseModel`")
        return expected

    if not isclass(expected) or not issubclass(expected, PyDBaseModel):
        raise TypeError(f"Configurable `{name}`'s config type `{expected}` must be a subclass of `PyDBaseModel`")
    return expected


class _ConfigurableMetaClass(ABCMeta):
    """Meta class for configurable classes.
    
    Ensures that the new configurable class:
    - has a custom `__init__` method
    - has the first parameter to their `__init__` method be the configuration class
    - is added to the `_CONFIGURABLE_CONFIG_CLASSES` dictionary with value being the configuration class

    Subclass of ABCMeta to ensure that the new configurable class can optionally be an ABC.
    """
    def __new__(cls, name: str, bases: Tuple[type, ...], dct: Dict[str, Any]) -> '_ConfigurableMetaClass':
        if name == "Configurable":  # Skip any of the below checks for the base `Configurable` class.
            return super().__new__(cls, name, bases, dct)
        
        # We haven't already made a configurable class with this name.
        if name in _CONFIGURABLE_CLASS_TO_CONFIG:
            raise TypeError(f"Configurable `{name}` already exists.")
        
        # Find the expected configuration class from the type generic
        exp_cls = _get_expected_config_class(name, dct)

        # Make sure the __init__ method, if it exists, takes at least one parameter, first param being config class.
        if "__init__" in dct:
            # Make sure the __init__ method has at least one parameter
            init_sig = inspect.signature(dct["__init__"])
            if len(init_sig.parameters) < 2:
                raise TypeError(f"Configurable `{name}`'s `__init__` method must have at least two parameters: "
                                f"`self` and the config parameter.")
            
            # Make sure the first parameter is the expected configuration type.
            # - If the expected config is a concrete class, the annotation must be that exact class.
            # - If the expected config is a TypeVar (generic configurable), allow either:
            #   - that TypeVar itself, OR
            #   - a concrete subclass of the TypeVar's bound (making the subclass more specific).
            p_annot = list(init_sig.parameters.values())[1].annotation

            def _annot_matches_expected(annot: Any, expected: Any) -> bool:
                if isinstance(expected, TypeVar):
                    bound = expected.__bound__
                    if isinstance(annot, TypeVar):
                        # Prefer exact TypeVar match; otherwise require compatible bound.
                        return annot is expected or (annot.__bound__ is not None and annot.__bound__ is bound)
                    if isclass(annot):
                        return bound is not None and issubclass(annot, bound)
                    return False

                # expected is a concrete class
                return isclass(annot) and annot is expected

            if not _annot_matches_expected(p_annot, exp_cls):
                bound_name = exp_cls.__bound__ if isinstance(exp_cls, TypeVar) else ""
                exp_str = (
                    f"TypeVar({exp_cls}, bound={bound_name}) [or subclass of `{bound_name}`]"
                    if isinstance(exp_cls, TypeVar)
                    else exp_cls.__name__
                )
                raise TypeError(
                    f"Configurable `{name}`'s `__init__` method must have first parameter annotated as "
                    f"`{exp_str}` not `{p_annot!r}`."
                )
        
        # Add the configurable class to the dictionary, and the config class to the dictionary and create the new class.
        _CONFIGURABLE_CLASS_TO_CONFIG[name] = exp_cls
        new_cls = super().__new__(cls, name, bases, dct)

        # Add the config class to the dictionary if it is not a TypeVar.
        if not isinstance(exp_cls, TypeVar):
            # Make sure the config class is not already defined
            if exp_cls.__name__ in _CONFIG_CLASS_TO_CONFIGURABLE:
                cn = _CONFIG_CLASS_TO_CONFIGURABLE[exp_cls.__name__].__name__
                raise TypeError(f"Config `{exp_cls.__name__}` is already used by another configurable class: `{cn}`")
            _CONFIG_CLASS_TO_CONFIGURABLE[exp_cls.__name__] = cast(Type['Configurable[PyDBaseModel]'], new_cls)
        
        return new_cls


class Configurable(Generic[TConfig], metaclass=_ConfigurableMetaClass):
    """An object with an associated configuration."""
    config: TConfig
    """The configuration for the object."""
    
    def __new__(cls, config: TConfig, *args: Any, **kwargs: Any) -> Self:
        # Check the given config is of the expected type. Allow subclasses if expected is TypeVar, exact class if not.
        expected = _CONFIGURABLE_CLASS_TO_CONFIG[cls.__name__]
        cn = config.__class__.__name__
        if isinstance(expected, TypeVar):
            bound = expected.__bound__
            if bound is None or not isclass(bound) or not issubclass(bound, PyDBaseModel):
                n = PyDBaseModel.__name__
                raise TypeError(f"Configurable `{cls.__name__}`'s config TypeVar `{expected}` must be bound to `{n}`")
            if not isinstance(config, bound):
                raise TypeError(f"Configurable `{cls.__name__}`'s config `{cn}` not subclass of `{bound.__name__}`")
        elif config.__class__ is not expected:
            raise TypeError(f"Configurable `{cls.__name__}`'s config `{cn}` not expected class `{expected.__name__}`")
        
        # Keep a frozen copy. The caller's config stays editable.
        mro_next = cls.__mro__[cls.__mro__.index(Configurable) + 1]
        ret = object.__new__(cls) if cast(object, mro_next.__new__) is object.__new__ else \
            mro_next.__new__(cls, *args, **kwargs)
        ret.config = config.frozen_copy()
        return ret
    
    def __init__(self, config: TConfig, *args: Any, **kwargs: Any) -> None:
        pass

    def __getnewargs_ex__(self) -> Tuple[Tuple[Any, ...], Dict[str, Any]]:
        return (self.config,), {}


TConfigurable = TypeVar("TConfigurable", bound=Configurable[Any])


def create_from_config(
    expected: Callable[..., TConfigurable], config: Optional[TConfig], *args: Any, **kwargs: Any
) -> Optional[TConfigurable]:
    """Create a new instance of the configurable class from the given configuration. Returns None if config is None.
    
    Args:
        expected: Class the created object must be an instance of, including an abstract base. Mostly used for type
            hints. The instance itself is built from the class registered for ``config``, not by calling ``expected``.
        config: The configuration to create the configurable class from, or None to return None.
        *args: The arguments to pass to the configurable class's __init__ method.
        **kwargs: The keyword arguments to pass to the configurable class's __init__ method.
    """
    if config is None:
        return None
    
    if config.__class__.__name__ not in _CONFIG_CLASS_TO_CONFIGURABLE:
        raise TypeError(f"Configuration class `{config.__class__.__name__}` is not a known configurable class.")
    ret = _CONFIG_CLASS_TO_CONFIGURABLE[config.__class__.__name__](config, *args, **kwargs)

   # Should be unreachable if we have no bugs, but it satisfies the type checker.
    if not isinstance(ret, cast(Type[TConfigurable], expected)):
        raise TypeError(f"`{ret.__class__.__name__}` is not expected type `{expected.__name__}`.")
    
    return ret


__all__ = ["Configurable", "TConfig", "PyDBaseModel", "PyDFrozenBaseModel", "TConfigurable", "PyDConfigDict", 
           "pyd_model_validator", "PyDAfterValidator", "create_from_config", "PyDField", "PyDBeforeValidator", 
           "pyd_field_validator", "ValidationError"]
