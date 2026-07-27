import sys
import time
import random
import string
import numpy as np
from itertools import combinations
from feathersdk.utils.constant_checksum import _custom_hash, HashableClassBase, calculate_constant_hashes
from feathersdk.utils.feathertypes import Any, Optional, UniqueEnum
from feathersdk.utils.featherthreads import FeatherSubProcess
from feathersdk.configs import PyDBaseModel
import traceback  # Needed for _try_wrap_code

# Needed for exec() code
from feathersdk.utils.feathertypes import NoneType
from feathersdk.configs import PyDConfigDict
from ..conftest import MP_CONTEXT_METHOD


# Used to make sure we don't accidentally try to create the same class name twice
_EXEC_OBJECT_IDX = 0

def _get_next_exec_object_name() -> str:
    global _EXEC_OBJECT_IDX
    name = f"ExecObject{_EXEC_OBJECT_IDX}"
    _EXEC_OBJECT_IDX += 1
    return name

def _generate_class_code(class_objects: dict[str, Any], superclass: Optional[type] = None) -> (str, str):
    """We reorder the lines randomly each time, seeded by current system time"""
    lines = [f"{name}: {type(value).__name__} = {repr(value)}" for name, value in class_objects.items()]

    # Mildly cursed way to shuffle the lines
    rng = np.random.default_rng(int(time.time() * 1000000))
    lines = [lines[x] for x in rng.permutation(len(lines))]

    name = _get_next_exec_object_name() + (superclass.__name__ if superclass is not None else "")

    init_lines = '\n        '.join([f"self.{name} = {name}" for name in class_objects.keys()])
    init_code = "" if superclass in [UniqueEnum] else f"""
    def __init__(self, {', '.join([f"{name}: {type(value).__name__} = {repr(value)}" for name, value in class_objects.items()])}):
        {init_lines}
        pass
    """
    dunder_code = f"""
    {"model_config=PyDConfigDict(arbitrary_types_allowed=True)" if superclass in [PyDBaseModel] else ""}

    {init_code if superclass not in [UniqueEnum, PyDBaseModel] else ""}
    def __hash__(self):
        if isinstance(self, UniqueEnum):
            return super().__hash__()
        return sum(hash(getattr(self, name)) for name in {repr(list(class_objects.keys()))})
    def __repr__(self):
        if isinstance(self, UniqueEnum):
            return self.__class__.__name__ + "." + self.name
        return "%s(%s)" % (self.__class__.__name__, ', '.join([f"{{name}}={{repr(getattr(self, name))}}" for name in {repr(list(class_objects.keys()))}]))
    """

    fmt_lines = '\n    '.join(lines)
    superclasses = [HashableClassBase.__name__] + ([superclass.__name__] if superclass is not None else [])
    return f"class {name}({', '.join(superclasses)}):\n    {fmt_lines}{dunder_code}", name


def _try_wrap_code(code: str) -> str:
    """Try to wrap the code in a try-except block to catch any errors."""
    lines = '\n    '.join(code.split('\n'))
    return f"try:\n    {lines}\nexcept Exception as e:\n    raise ValueError(f'Error wrapping code: {{traceback.format_exc()}}')"


_CreateEnum, _CreatePyDClass, _CreateClass, _AsciiStr = object(), object(), object(), object()


def _gen_rand_obj(max_depth: int, works_as_key: bool = True, only_types: tuple[type, ...] = tuple(), min_nelem: int = 0) -> Any:
    """Generate a random object of a given depth.
    
    Args:
        max_depth: The maximum depth of the object.
        works_as_key: Whether the object must be able to be used as a key in a dictionary.
        only_dict: Whether the object must be a dictionary.
        min_nelem: The minimum number of elements to generate for a container type.
    """
    globs = sys.modules[__name__].__dict__

    hashable_base_types = [int, float, str, bytes, None, True, False, _AsciiStr]
    unhashable_container_types = [list, dict, set]
    hashable_container_types = [tuple, _CreateEnum, _CreatePyDClass, _CreateClass]

    usable_types = hashable_base_types
    if max_depth > 1:
        usable_types.extend(hashable_container_types)
        if not works_as_key:
            usable_types.extend(unhashable_container_types)
    
    if only_types:
        usable_types = list(only_types)
    
    next_type = random.choice(usable_types)

    if next_type in [int]:
        return random.randint(-2**63, 2**63 - 1)
    elif next_type in [float]:
        return random.uniform(-2**63, 2**63 - 1)
    elif next_type in [str, _AsciiStr]:
        letters = string.ascii_letters + (string.digits if next_type is not _AsciiStr else '')
        return ''.join(random.choices(letters, k=random.randint(min_nelem, 30)))
    elif next_type in [bytes]:
        return bytes([random.randint(0, 255) for _ in range(random.randint(min_nelem, 30))])
    elif next_type in [list, tuple, set]:
        return next_type([_gen_rand_obj(max_depth - 1, works_as_key=works_as_key) for i in range(random.randint(min_nelem, 10))])
    elif next_type in [dict]:
        return next_type({
            _gen_rand_obj(max_depth - 1, works_as_key=True): 
                _gen_rand_obj(max_depth - 1, works_as_key=works_as_key) 
            for _ in range(random.randint(min_nelem, 10))
        })
    elif next_type in [None, True, False]:
        return next_type
    elif next_type in [_CreatePyDClass, _CreateClass, _CreateEnum]:
        # Create at same depth as this object since being a dict takes one off
        min_nelem = max(1, min_nelem) if next_type in [_CreateEnum] else min_nelem
        cls_objects = _gen_rand_obj(max_depth, works_as_key=works_as_key, only_types=(list,), min_nelem=min_nelem)

        # Enums are very dumb. They will remove any duplicate values and replace them with aliases, which don't appear 
        # in the list() of values, and even change that getattr() returns. Very dumb that it doesn't notify us either, 
        # so I wasted a lot of time debugging this.... Anywho, make sure no elements are equal under `==`.
        while True:
            for i, j in combinations(range(len(cls_objects)), 2):
                if cls_objects[i] == cls_objects[j]:
                    cls_objects[i] = (cls_objects[i], i)
                    break
            else:
                break
        
        cls_obj_names = [_gen_rand_obj(max_depth, only_types=(_AsciiStr,), min_nelem=10) for _ in range(len(cls_objects))]
        attrs = {name: value for name, value in zip(cls_obj_names, cls_objects)}

        cls_type = UniqueEnum if next_type in [_CreateEnum] else PyDBaseModel if next_type in [_CreatePyDClass] else None
        code, name = _generate_class_code(attrs, cls_type)
        exec(_try_wrap_code(code), globs)

        if next_type in [_CreateEnum]:
            key = random.choice(cls_obj_names)
            obj = getattr(globs[name], key)
        else:
            obj = globs[name]()
        return obj
    else:
        raise ValueError(f"Unknown object type: {next_type}")


_SIMPLE_OBJECTS = [None, True, False, 1, 1.0, "1", b"1", np.int16, np.float32, tuple(), bytes(), list(), {}, set()]

_NESTED_OBJECTS = [
    [None, 1, 2, 3],
    set([1, 2, 3]),
    (1, 2, 3),
    [1, 2, 3],
    {1: 2, 3: 4},
    {1: 2, 3: [tuple(), set([None, True, 5.5, "1"])]},
]


def test_simple_hashing_of_base_objects():
    """Hashes equal for same objects, different for different base objects."""
    for obj in _SIMPLE_OBJECTS:
        for obj2 in _SIMPLE_OBJECTS:
            if obj is obj2:
                assert _custom_hash(obj) == _custom_hash(obj2), f"Failed on {repr(obj)} and {repr(obj2)} (same object)"
            else:
                assert _custom_hash(obj) != _custom_hash(obj2), f"Failed on {repr(obj)} and {repr(obj2)} (diff objects)"


def _random_objects() -> list[Any]:
    global _EXEC_OBJECT_IDX
    _EXEC_OBJECT_IDX = 0
    random.seed(2**23)
    max_depth = 7
    n_objects = 40
    return [_gen_rand_obj(max_depth) for _ in range(n_objects)]


def _get_random_obj_hashes() -> list[str]:
    try:
        return [(repr(obj), _custom_hash(obj)) for obj in _random_objects()]
    except:
        print(traceback.format_exc(), flush=True)
        raise
def _get_simple_obj_hashes() -> list[str]:
    try:
        return [(repr(obj), _custom_hash(obj)) for obj in _SIMPLE_OBJECTS]
    except:
        print(traceback.format_exc(), flush=True)
        raise
def _get_nested_obj_hashes() -> list[str]:
    try:
        return [(repr(obj), _custom_hash(obj)) for obj in _NESTED_OBJECTS]
    except:
        print(traceback.format_exc(), flush=True)
        raise


def test_random_object_hashes():
    """Makes sure we can make random objects of a given depth and their hashes are good"""
    random_objects = _random_objects()
    for obj in random_objects:
        for obj2 in random_objects:
            if obj is obj2:
                assert _custom_hash(obj) == _custom_hash(obj2), f"Failed on {repr(obj)} and {repr(obj2)} (same object)"
            else:
                assert _custom_hash(obj) != _custom_hash(obj2), f"Failed on {repr(obj)} and {repr(obj2)} (diff objects)"


def test_nested_object_hashes():
    """Makes sure we can make nested objects and their hashes are good"""
    for obj in _NESTED_OBJECTS:
        for obj2 in _NESTED_OBJECTS:
            if obj is obj2:
                assert _custom_hash(obj) == _custom_hash(obj2), f"Failed on {repr(obj)} and {repr(obj2)} (same object)"
            else:
                assert _custom_hash(obj) != _custom_hash(obj2), f"Failed on {repr(obj)} and {repr(obj2)} (diff objects)"


def test_objects_that_hash_the_same():
    """Objects not in other lists above that should be equivalent"""
    assert _custom_hash([1, 2, 3]) == _custom_hash([1, 2, 3])
    assert _custom_hash({1: 2, 3: 4}) == _custom_hash({3: 4, 1: 2})
    assert _custom_hash(set([1, 2, 3])) == _custom_hash(set([3, 2, 1]))
    assert _custom_hash(tuple([1, 2, 3])) == _custom_hash(tuple([1, 2, 3]))
    assert _custom_hash("123") == _custom_hash(''.join("123"))


def test_multiprocessing_hashes_the_same():
    """Makes different python processes hash the same"""
    for i, obj_list_func in enumerate([_get_random_obj_hashes, _get_simple_obj_hashes, _get_nested_obj_hashes]):
        proc = FeatherSubProcess(step_target=obj_list_func, run_once=True, name=f"mp_hashing_test", start_method=MP_CONTEXT_METHOD).start()
        other_elems = proc.wait(timeout=1.0).get_result()
        our_hashes = obj_list_func()
        for j, ((other_repr, other_hash), (our_repr, our_hash)) in enumerate(zip(other_elems, our_hashes)):
            assert other_hash == our_hash, f"Failed on object list {i} and object {j}. " \
                f"Object:\n {repr(_random_objects()[j])}\nOther repr: {other_repr}\nOur repr: {our_repr}"


_FULL_TO_HASH = "2f229e21ddfe59a6c05b0f495d96531000f030b340e0b7a811f94342c9ceca23"
"""Don't change this without asking Justin about it! The full Testing Objects hash."""


def test_full_hashing_is_same_between_runs():
    """Makes sure that the full hashing is the same between test runs"""
    all_objects = _SIMPLE_OBJECTS + _random_objects() + _NESTED_OBJECTS
    full_hash = _custom_hash(all_objects)
    assert full_hash == _FULL_TO_HASH, f"Full hash is not the same as the previous run: {full_hash} != {_FULL_TO_HASH}"


def test_checksummed_objects_havent_changed():
    """Makes sure that the checksummed objects haven't changed"""
    checksummed_hashes = calculate_constant_hashes()
    
    in_chk_not_exp = set(checksummed_hashes.keys()) - set(EXPECTED_CHECKSUMS.keys())
    in_exp_not_chk = set(EXPECTED_CHECKSUMS.keys()) - set(checksummed_hashes.keys())
    assert len(in_chk_not_exp) == 0, f"Objects in new checksums but not expected: {in_chk_not_exp}"
    assert len(in_exp_not_chk) == 0, f"Objects in expected but not in new checksums: {in_exp_not_chk}"
    for obj_name, obj_hash in checksummed_hashes.items():
        assert obj_hash == EXPECTED_CHECKSUMS[obj_name], \
            f"Object `{obj_name}` has changed hash: {obj_hash} != {EXPECTED_CHECKSUMS[obj_name]}"


EXPECTED_CHECKSUMS = {
    'feathersdk.logging.levels.LoggingLevel':
        'f5c572c537a5abc705394a4818ff61d7533dd239ad71363ce469599041b4145e',
    'feathersdk.logging.levels.TRACE':
        '6b95bc72a5eb8df112072ff138177c4aa310a587da12868620b120fac6dffe38',
    'feathersdk.logging.levels.DEBUG':
        '8ea5d0e0f93e270c8143588430042a38adb3b1d3b951d18f718266c5e8f5aecb',
    'feathersdk.logging.levels.INFO':
        '9be00ee33a4183910e51e97c35cb06147403c0df6e83c5728cd610044212d785',
    'feathersdk.logging.levels.WARNING':
        '100ea256d0caede28a24dabbfb51e9719fdf0c6f33c63bd77108ff67479690e4',
    'feathersdk.logging.levels.ERROR':
        '3a75c46a06d3298943f3cdc8f83113765de0811abbce4780142c0196116a3554',
    'feathersdk.logging.levels.CRITICAL':
        'c52c444e04821cf60e09758c17a3199f624d6c21ff0e3a3a60a94565076fe84c',
    'feathersdk.logging.levels.NOTICE':
        'cd53a913a6218cc61b30c35cb6f513aab3d3dd231f465956d4ea7eb722d0717e',
    'feathersdk.logging.levels.DISABLE_LOGGING':
        '3c721f8645f707560422c98e561993dd04ee07507ef8b21878095ff1a8b0acc0',
    'feathersdk.robot.actuators.robstride.params.RobstrideVersion':
        '89d27ef8c836d5f64013be85c5a81502b304516ad048b1f172faade9cac9e74b',
    'feathersdk.robot.actuators.robstride.params.RobstrideMotorError':
        '4331f6a1642f1e76ee3a50f79b9376c88fdd649a774d0e9eb9f8409376de285b',
    'feathersdk.robot.actuators.robstride.params.RobstrideMotorMode':
        '4376fcaea8807c1a7b91df3a3feeceaea79048d7443a6dca25c7f938f814bbcf',
    'feathersdk.robot.actuators.robstride.params.RobstrideMotorMsg':
        'c6686dfeb62b8dce1062baf9909a28ec5142b574ac890ffc5ba1147bd2fa3c84',
    'feathersdk.robot.actuators.robstride.params.RobstrideOperationCommand':
        '26143742c1da6ba4675553ec978f4908954cb5522847ef54b680a2e8829b27f0',
    'feathersdk.robot.actuators.robstride.params.RobstrideFeedbackMessageBounds':
        '5d2962bdac44efad87859c8409cacb0623c605101a1a718bf012f93be79ee03b',
    'feathersdk.robot.actuators.robstride.params.RobstrideRunMode':
        '2c5eaf0345c1a27040102ab039690a60b14c9f4779c423cacd668bd84ea9284f',
    'feathersdk.robot.actuators.robstride.params.RPS':
        '2dfd195171bba0ebc6257e741e9806c157e88426e51ca7e8319032446c962f38',
    'feathersdk.robot.actuators.robstride.params.ROBSTRIDE_HAS_DUAL_ENCODER':
        'b730102f88c060f64fd645098484414b2ad8bf525ef0f9570b4a523a05f196c3',
    'feathersdk.utils.time._NS_IN_S':
        '834fcaf1107d20ab688a6dcb1d04f40c24676076c49ad05f6aff8715ae62a2a1',
    'feathersdk.utils.time._US_IN_S':
        '1f5b5b9439ba71c5e72b908a84eebd2cace57acd59b0caf1b39088adc4f8b0e4',
    'feathersdk.utils.time._MS_IN_S':
        '01e0cb6036f40915975cbe219e803173fb11510620898100cb6cdde54f9baabc',
    'feathersdk.utils.time.MATCHING_TIME_START_SECONDS':
        'e131e53ceaacf1597771fbc85d43e742b4906c9e1e27b48d947c38ba53ae8e04',
    'feathersdk.utils.time.MATCHING_TIME_ATTEMPTS':
        '3f9bdf8aa55561e5fd2191a5e635eef1018be0d7e127cdafaa397779b5ba087c',
    'feathersdk.utils.time.MATCHING_TIME_MULT':
        '875b9884d0e10c5effc11246f0c30f6fa0c9f550420c1ff377d040a9c76cfa69',
    'feathersdk.utils.time.MATCHING_TIME_MAX_DELAY_SECONDS':
        '1a16c6104bd959a50ab818dfe5b05229c23f99168dbde1ab3afbe8f4cc1d6f77',
    'feathersdk.utils.math.pi':
        'e2cbada47efab7d235853ca74466411e8248ccedf2283340dd4529f04a73de0e',
    'feathersdk.utils.math.tau':
        '97976ace6a339c81a3e38a63553c9bdb6ba5d88885ddc027e57acbeafa712676',
    'feathersdk.utils.math.KB':
        'bc68eb9b8e66320bd66a05bdb66cd76f8192c8955fa1ee812d0968ced846b37a',
    'feathersdk.utils.math.MB':
        '1cfab5dd68b3aa13bbce052d43c1fb6c061b11f29503a0f429d4e10460d71531',
    'feathersdk.utils.math.GB':
        'b644fad5822fb995cfcff4871d43a3d609bd01ea0f3cecf5d887942a72ae3b08',
}
"""Don't change this without informing the team and asking permission for it! The hashes of all objects that are to be 
   checksummed to ensure they don't change without proper notice. See `feathersdk.utils.constant_checksum` for details
   on how to update this."""
