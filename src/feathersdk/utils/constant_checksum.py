"""Used to calculate the constant hashes for the source code.

Should only be used to update the test_important_constants.py file, and ONLY if you have informed the team of these
changes!

To add new objects to checksum, simply add them to your module's __checksum__ list (similar to __all__).

Notes On Hasing
---------------

- We use sha256 to hash the objects (since python's hash function is not deterministic)
- Types of objects (and the type's name) must remain constant
- Sequences are ordered (i.e. list, tuple, bytes), while non-sequence objects are not (i.e. dict, set, frozenset)
  Note: We manually decide what is a "sequence", we don't actually check if the object is a Sequence type.
- Hashing is applied recursively to all sub-objects.
- If the object is a class, we hash all of its public non-function non-builtin attributes (and check that all 
  non-function non-builtin attributes are public).

Updating Expected Checksums
---------------------------

To make updates to the expected checksums, you should:

1. Inform the team of the changes!
2. Run `python -m feathersdk.utils.constant_checksum` to get the new expected checksums.
3. Copy/paste that checksums dictionary into the EXPECTED_CHECKSUMS variable in the test_constant_hashing.py file.
"""
import hashlib
import importlib
from inspect import isclass, isfunction
from .base_classes import EnumKeyedDict, FrozenEnumKeyedDict
from .feathertypes import *
from feathersdk.configs import PyDBaseModel
from feathersdk.logging import LoggingConfig, init_logging, debug, INFO, info, flush_logs
import numpy as np


class __A(int): pass
_SKIP_CLASS_ATTRS = set([k for o in [tuple, __A] for k in dir(o) if k.startswith("__")]) | \
    set(["__weakref__", "__annotations__", "__annotate_func__", '__annotations_cache__'])
"""__dunder__ attributes that we can comfortably ignore."""

class HashableClassBase:
    """Notate something as a testing class instance for testing hashing."""


def _base_hash(t: Type, string_hashable_obj: Any) -> str:
    """Base hash function. Only pass in objects that can be hashed after turning them into a string."""
    return hashlib.sha256(f"{t.__name__}-{string_hashable_obj}".encode(), usedforsecurity=False).hexdigest()

def _commutative_hash(t: Type, obj: Iterable) -> str:
    """Hash function for iterable objects that are commutative"""
    return _base_hash(t, ','.join(list(sorted(map(_custom_hash, obj)))))

def _custom_hash(obj: object) -> str:
    """Custom hash function for the important constants."""
    # To avoid circular imports
    from feathersdk.telemetry import TelemetryParameterSet

    t = type(obj)

    if obj is None or obj is True or obj is False or t in [int, str]:
        return _base_hash(t, obj)
    elif t is float:
        return _base_hash(t, obj.hex())  # Make sure bytes are exact
    elif t in [list, tuple, bytes]:  # Sequences
        return _base_hash(t, ', '.join(map(_custom_hash, obj)))
    elif t in [set, frozenset]:  # Order doesn't matter
        return _commutative_hash(t, obj)
    elif t is dict:  # Order doesn't matter, but key -> value mapping does
        return _commutative_hash(t, obj.items())
    elif t is DictItemsType:
        return _commutative_hash(t, list(obj))
    
    elif t in [EnumKeyedDict, FrozenEnumKeyedDict]:
        return _commutative_hash(t, {k: v for k, v in obj.items()}.items())
    elif t is UniqueEnumMeta:  # The enum class itself
        return _commutative_hash(t, [(e.name, e.value) for e in obj])
    elif isinstance(obj, (UniqueEnum, UniqueIntEnum)):  # The enum value within an enum class
        return _base_hash(t, f'{obj.name}-{_custom_hash(obj.value)}')
    
    elif isclass(obj) and issubclass(obj, (np.integer, np.floating)):
        return _base_hash(t, obj.__name__)
    
    elif isinstance(obj, TelemetryParameterSet):
        return _commutative_hash(t, obj)
    
    elif isinstance(obj, PyDBaseModel):
        return _base_hash(t, _custom_hash(obj.model_dump()))
    
    elif isinstance(obj, MethodType):
        return _base_hash(t, obj.__name__)
    
    elif isclass(obj) or isinstance(obj, HashableClassBase):  # Custom handling of classes. Final fallback.
        things_to_hash = []
        for attr in dir(obj):
            val = getattr(obj, attr)

            # Ignore functions and properties, which definitely shouldn't be hashed
            if isfunction(val) or isinstance(val, property) or attr in _SKIP_CLASS_ATTRS:
                continue

            assert not attr.startswith("_"), f"Attribute `{attr}` is not public on object: {repr(obj)}"
            things_to_hash.append((attr, val))
        t = obj if isclass(obj) else type(obj)
        return _commutative_hash(t, things_to_hash)
    else:
        raise TypeError(f"Cannot hash object of type `{type(obj).__name__}`: {repr(obj)}")


def calculate_constant_hashes() -> dict[str, str]:
    """Calculate the constant hashes for the source code."""
    import feathersdk

    # Find the base feathersdk directory
    feathersdk_base_dir = Path(feathersdk.__file__).parent.resolve()

    # Recursively iterate through all files attempting to find any that specify __checksum__
    checksummed_files: list[Path] = []
    for file in feathersdk_base_dir.rglob("*.py"):
        with open(file, "r") as f:
            content = f.read()
            if "__checksum__" in content:
                checksummed_files.append(file)
    
    # For each of those files, find all objects that should be checksummed
    checksummed_objects: list[tuple[str, Any]] = []
    for file in checksummed_files:
        rel_path = str(file.resolve().as_posix()).replace(str(feathersdk_base_dir.as_posix()), "")
        qual_name = feathersdk.__name__ + rel_path.replace(".py", "").replace("/", ".")
        
        try:
            module = importlib.import_module(qual_name)
            if '__checksum__' in module.__dict__:
                # Go through each checksum object, and find its name in the module's __dict__ to get full qualname
                for obj in module.__dict__['__checksum__']:
                    for obj_name, mod_obj in module.__dict__.items():
                        if mod_obj is obj:
                            checksummed_objects.append((f"{qual_name}.{obj_name}", obj))
                            break
                    else:
                        debug(f"Object `{obj}` not found in `{qual_name}`")
            else:
                debug(f"No __checksum__ found in `{qual_name}`")
        except ImportError:
            debug(f"Failed to import `{qual_name}`")
    
    # Hash all the objects, checking for errors to give better error messages
    ret: dict[str, str] = {}
    for obj_name, obj in checksummed_objects:
        try:
            ret[obj_name] = _custom_hash(obj)
        except Exception as e:
            raise ConstantChecksumError(f"Error hashing object `{obj_name}`") from e
    
    return ret


class ConstantChecksumError(Exception):
    """Error raised when a constant checksum fails to hash."""
    pass


def get_important_constants_expected_string() -> str:
    hashes = calculate_constant_hashes()
    return "EXPECTED_CHECKSUMS = {\n    %s\n}" % "\n    ".join([f"'{k}':\n        '{v}'," for k, v in hashes.items()])


__checksum__ = []  # Don't need to store anything, just making sure we don't cause debug errors


if __name__ == "__main__":
    init_logging(LoggingConfig(disable_file_logging=True, console_level=INFO))
    print(get_important_constants_expected_string())
    flush_logs()
