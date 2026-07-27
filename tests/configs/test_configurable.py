from feathersdk.configs import PyDBaseModel, PyDSequencedMixin, PyDField, create_from_config, PyDFrozenBaseModel, \
    ValidationError, TConfigurable, TConfig, Configurable, InvalidConfigTypeError
from feathersdk.configs.configurable import _CONFIGURABLE_CLASS_TO_CONFIG, _CONFIG_CLASS_TO_CONFIGURABLE
from feathersdk.utils.feathertypes import *
import pytest
import io
import tempfile


def test_sequenced_mixin():
    class MyDataClass(PyDBaseModel, PyDSequencedMixin):
        a: int = PyDField(default=1)
        b: int = PyDField(default=10)
    
    class MyDataClass2(PyDBaseModel, PyDSequencedMixin):
        pass

    obj = MyDataClass()
    assert len(obj) == 2
    assert list(obj) == [1, 10]
    assert obj[0] == 1
    assert obj[1] == 10

    obj2 = MyDataClass2()
    assert len(obj2) == 0
    assert list(obj2) == []
    with pytest.raises(IndexError):
        obj2[0]


def test_pydbase_json():
    class Payload(PyDBaseModel):
        x: int
        name: str

    # json_dumps / json_loads roundtrip (json_loads is staticmethod: cls, json_str)
    p = Payload(x=1, name="a")
    assert p.model_dump_json() == '{"x":1,"name":"a"}'
    assert Payload.model_validate_json('{"x": 1, "name": "a"}') == p

    # json_dump / json_load with StringIO
    buf = io.StringIO()
    p.json_dump(buf)
    buf.seek(0)
    assert Payload.json_load(buf) == p

    # json_dumpf / json_loadf with temp file (json_loadf is staticmethod: cls, file_path)
    with tempfile.NamedTemporaryFile(mode="w", suffix=".json") as f:
        p.json_dump(f.name)
        assert Payload.json_load(f.name) == p


def test_pydfrozenbase_model():
    class Payload(PyDFrozenBaseModel):
        x: int
        name: str

    p = Payload(x=1, name="a")
    with pytest.raises(ValidationError, match="Instance is frozen"):
        p.x = 2


class TestConfigurableClass:
    """NOTE: when making tests, don't use a class name found in any other tests for Configurables [configs are ok]"""

    def setup_class(cls):
        cls._configurable_to_configs = _CONFIGURABLE_CLASS_TO_CONFIG.copy()
        cls._config_to_configurable = _CONFIG_CLASS_TO_CONFIGURABLE.copy()
        _CONFIGURABLE_CLASS_TO_CONFIG.clear()
        _CONFIG_CLASS_TO_CONFIGURABLE.clear()

    def teardown_class(cls):
        _CONFIGURABLE_CLASS_TO_CONFIG.update(cls._configurable_to_configs)
        _CONFIG_CLASS_TO_CONFIGURABLE.update(cls._config_to_configurable)
    
    def _valid_create_default(self, cls: Type[TConfigurable], config: TConfig, conf_type: Any) -> TConfigurable:
        """Create a configurable from given config. Does some checks. Make sure config can be created the same with
           default constructor"""
        if not isinstance(conf_type, TypeVar):
            assert _CONFIGURABLE_CLASS_TO_CONFIG[cls.__name__] is conf_type
            assert _CONFIG_CLASS_TO_CONFIGURABLE[config.__class__.__name__] is cls
        
        assert cls(config).config == config
        assert cls(config.__class__()).config == config
        assert type(cls(config).config) is config.__class__

        if not isinstance(conf_type, TypeVar):  # Typevars don't get added to the dictionaries
            assert create_from_config(cls, config).config == config
            assert create_from_config(cls, config).config == config
            assert type(create_from_config(cls, config).config) is config.__class__
        
        return cls(config)
    
    def test_create_simple_valid_configurable(self):
        class ConfSimple(PyDBaseModel):
            x: int = PyDField(default=1)
            name: str = PyDField(default="a")

        class CbleSimple(Configurable[ConfSimple]):
            pass

        self._valid_create_default(CbleSimple, ConfSimple(x=1, name="a"), ConfSimple)
    
    def test_invalid_simple_configurable(self):
        pyd_mn = PyDBaseModel.__name__
        with pytest.raises(TypeError, match=f"Configurable `CbleInv0`'s config type .* subclass of `{pyd_mn}`"):
            class CbleInv0(Configurable[int]):  # Subclassing with invalid type
                pass
        with pytest.raises(TypeError, match="Configurable `CbleInv1` needs to specify its generic parameters"):
            class CbleInv1(Configurable):  # Forgetting the generic parameters
                pass
        with pytest.raises(TypeError, match="Remove the quote marks"):
            class CbleInv2(Configurable['TestConfigurableClass']):  # No forward references
                pass
        for cls in [PyDBaseModel, PyDFrozenBaseModel]:  # Config type must not be PyDBaseModel or PyDFrozenBaseModel
            with pytest.raises(TypeError, match=f"Configurable `CbleInv3`'s .* must not be .*{cls.__name__}"):
                class CbleInv3(Configurable[cls]):
                    pass
        
        class ConfInvValid(PyDBaseModel):
            x: int = PyDField(default=1)
        class ConfInvValid2(PyDBaseModel):
            y: int = PyDField(default=1)
        class CbleInvValid(Configurable[ConfInvValid]):
            pass

        # Already defined configurable class and config class with the same name
        with pytest.raises(TypeError, match="Configurable `CbleInvValid` already exists."):
            class CbleInvValid(Configurable[ConfInvValid2]):
                pass
        with pytest.raises(TypeError, match="Config `ConfInvValid` is already used by another"):
            class CbleInv4(Configurable[ConfInvValid]):
                pass
        
        # Using invalid type in __init__. ConfInvValid2 should not have been used yet since it keeps failing
        with pytest.raises(TypeError, match="Configurable `CbleInv5`'s `__init__` method .* at least two parameters.*"):
            class CbleInv5(Configurable[ConfInvValid2]):
                def __init__(self):
                    pass
        with pytest.raises(TypeError, match=".*`CbleInv6`'s .* annotated as `ConfInvValid2` not .*ConfInvValid.*"):
            class CbleInv6(Configurable[ConfInvValid2]):
                def __init__(self, config: ConfInvValid):
                    pass
        
        with pytest.raises(TypeError, match="Configurable `CbleInv8` has multiple conflicting config types:"):
            class CbleInv8(Configurable[ConfInvValid], Configurable[ConfInvValid2]):
                pass
    
    def test_deep_valid_configurables(self):
        class ConfDeepBase(PyDBaseModel):
            x: int = PyDField(default=1)
            name: str = PyDField(default="a")

        class ConfDeep1A(ConfDeepBase):
            a: int = PyDField(default=2)
        class ConfDeep1B(ConfDeepBase):
            b: int = PyDField(default=3)
        class ConfDeep2A(ConfDeep1A):
            a: int = PyDField(default=4)
            c: int = PyDField(default=4)
        class ConfDeep3(ConfDeep1A):
            z: int = PyDField(default=5)

        TConfDeep1A = TypeVar("TConfDeep1A", bound=ConfDeep1A)
        class CbleDeep1A(Configurable[TConfDeep1A], Generic[TConfDeep1A]):
            def __init__(self, config: TConfDeep1A, *args: Any, **kwargs: Any):
                pass
        class CbleDeep1B(Configurable[ConfDeep1B]):
            pass
        class CbleDeep2A(CbleDeep1A[ConfDeep2A]):
            def __init__(self, config: ConfDeep2A, *args: Any, **kwargs: Any):
                super().__init__(config, *args, **kwargs)
        class CbleDeep3(CbleDeep1A[ConfDeep3]):
            pass

        for cls, config, conf_type in [
            (CbleDeep1A, ConfDeep1A(x=1, name="a", a=2), TConfDeep1A),
            (CbleDeep1B, ConfDeep1B(x=1, name="a", b=3), ConfDeep1B),
            (CbleDeep2A, ConfDeep2A(x=1, name="a", a=4, c=4), ConfDeep2A),
            (CbleDeep3, ConfDeep3(x=1, name="a", a=2, z=5), ConfDeep3),
        ]:
            self._valid_create_default(cls, config, conf_type)
    
    def test_invalid_deep_configurables(self):
        class ConfInvDeepBase(PyDBaseModel):
            x: int = PyDField(default=1)
            name: str = PyDField(default="a")

        class ConfInvDeep1A(ConfInvDeepBase):
            a: int = PyDField(default=2)
        class ConfInvDeep1B(ConfInvDeepBase):
            b: int = PyDField(default=3)
        class ConfInvDeep2A(ConfInvDeep1A):
            a: int = PyDField(default=4)
            c: int = PyDField(default=4)
        class ConfInvDeepX(ConfInvDeep1A):
            a: int = PyDField(default=5)
            c: int = PyDField(default=5)

        TConfInvDeep1A = TypeVar("TConfInvDeep1A", bound=ConfInvDeep1A)
        class CbleInvDeep1A(Configurable[TConfInvDeep1A], Generic[TConfInvDeep1A]):
            def __init__(self, config: ConfInvDeep1A, *args: Any, **kwargs: Any):
                super().__init__(config, *args, **kwargs)
        class CbleInvDeep1B(Configurable[ConfInvDeep1B]):
            pass
        class CbleInvDeep2A(CbleInvDeep1A[ConfInvDeep2A]):
            def __init__(self, config: ConfInvDeep2A, *args: Any, **kwargs: Any):
                super().__init__(config, *args, **kwargs)
        
        with pytest.raises(TypeError, match="Configurable `CbleInvDeepX` has multiple conflicting config types"):
            class CbleInvDeepX(CbleInvDeep1A, Configurable[ConfInvDeepX]):
                def __init__(self, config: ConfInvDeepX, *args: Any, **kwargs: Any):
                    super().__init__(config, *args, **kwargs)

        with pytest.raises(TypeError, match="Configurable `CbleInvDeepBad1`.* generic parameters via a type variable"):
            class CbleInvDeepBad1(CbleInvDeep1A, CbleInvDeep1B):
                pass

        with pytest.raises(TypeError, match=".*`CbleInvDeepBad2`'s .* annotated as .* not .*ConfInvDeep1A.*"):
            class CbleInvDeepBad2(CbleInvDeep1A[ConfInvDeepX]):
                def __init__(self, config: ConfInvDeep1A, *args: Any, **kwargs: Any):
                    super().__init__(config, *args, **kwargs)

    def test_configurable_generic(self):
        class ConfGenBase(PyDBaseModel):
            x: int = PyDField(default=1)
        TConfGen = TypeVar("TConfGen", bound=ConfGenBase)

        class CbleGenBase(Configurable[TConfGen], Generic[TConfGen]):
            def __init__(self, config: TConfGen):
                pass

        class ConfGenSubA(ConfGenBase):
            a: int = PyDField(default=2)
        class ConfGenSubB(ConfGenBase):
            b: int = PyDField(default=3)
        class CbleGenSubA(CbleGenBase[ConfGenSubA]):
            pass
        class CbleGenSubB(CbleGenBase[ConfGenSubB]):
            pass

        class ConfGenDeep1(ConfGenSubA):
            d1: int = PyDField(default=4)
        TDeep1Conf = TypeVar("TDeep1Conf", bound=ConfGenDeep1)
        class ConfGenDeep2(ConfGenSubB):
            d2: int = PyDField(default=5)
        TDeep2Conf = TypeVar("TDeep2Conf", bound=ConfGenDeep2)

        class CbleGenDeep1(CbleGenBase[TDeep1Conf], Generic[TDeep1Conf]):
            def __init__(self, config: TDeep1Conf, *args: Any, **kwargs: Any):
                pass
        class CbleGenDeep2(CbleGenBase[TDeep2Conf], Generic[TDeep2Conf]):
            pass

        class ConfGenDeeperLevel1(ConfGenDeep1):
            d3: int = PyDField(default=6)
        TConfGenDeeperLevel1 = TypeVar("TConfGenDeeperLevel1", bound=ConfGenDeeperLevel1)
        class CbleGenDeeperLevel1(CbleGenDeep1[TConfGenDeeperLevel1], Generic[TConfGenDeeperLevel1]):
            pass

        class ConfGenDeeperLevel2(ConfGenDeeperLevel1):
            d4: int = PyDField(default=7)
        TDeep2Level2Conf = TypeVar("TDeep2Level2Conf", bound=ConfGenDeeperLevel2)
        class CbleGenDeeperLevel2(CbleGenDeeperLevel1[TDeep2Level2Conf], Generic[TDeep2Level2Conf]):
            def __init__(self, config: TDeep2Level2Conf, *args: Any, **kwargs: Any):
                pass

        class ConfGenDeeperLevel3(ConfGenDeeperLevel2):
            d5: int = PyDField(default=8)
        class CbleGenDeeperLevel3(CbleGenDeeperLevel2[ConfGenDeeperLevel3]):
            def __init__(self, config: ConfGenDeeperLevel3, *args: Any, **kwargs: Any):
                pass

        class ConfGenDeeperLevel3B(ConfGenDeeperLevel2):
            d4b: int = PyDField(default=9)
        class CbleGenDeeperLevel3B(CbleGenDeeperLevel2[ConfGenDeeperLevel3B]):
            def __init__(self, config: ConfGenDeeperLevel3B, *args: Any, **kwargs: Any):
                pass

        for cls, config, conf_type in [
            (CbleGenBase, ConfGenBase(x=1), TConfGen),
            (CbleGenSubA, ConfGenSubA(x=1, a=2), ConfGenSubA),
            (CbleGenSubB, ConfGenSubB(x=1, b=3), ConfGenSubB),
            (CbleGenDeep1, ConfGenDeep1(x=1, a=2, d1=4), TDeep1Conf),
            (CbleGenDeep2, ConfGenDeep2(x=1, b=3, d2=5), TDeep2Conf),
            (CbleGenDeeperLevel1, ConfGenDeeperLevel1(x=1, a=2, d1=4, d3=6), TConfGenDeeperLevel1),
            (CbleGenDeeperLevel2, ConfGenDeeperLevel2(x=1, a=2, d1=4, d3=6, d4=7), TDeep2Level2Conf),
            (CbleGenDeeperLevel3, ConfGenDeeperLevel3(x=1, a=2, d1=4, d3=6, d4=7, d5=8), ConfGenDeeperLevel3),
            (CbleGenDeeperLevel3B, ConfGenDeeperLevel3B(x=1, a=2, d1=4, d3=6, d4=7, d4b=9), ConfGenDeeperLevel3B),
        ]:
            self._valid_create_default(cls, config, conf_type)
        
        # Giving invalid configs to the constructor
        with pytest.raises(InvalidConfigTypeError):
            CbleGenDeeperLevel2(ConfGenDeep2(x=1, b=3, d2=5))
        with pytest.raises(InvalidConfigTypeError):
            CbleGenDeeperLevel3B(ConfGenDeeperLevel3(x=1, a=2, d1=4, d3=6, d4=7, d5=8))
        with pytest.raises(InvalidConfigTypeError):
            CbleGenDeeperLevel3B(10)
    
    def test_invalid_configurable_generic(self):
        class ConfInvGenBase(PyDBaseModel):
            x: int = PyDField(default=1)
        class ConfInvGenSubA(ConfInvGenBase):
            a: int = PyDField(default=2)
        class ConfInvGenSubB(ConfInvGenBase):
            b: int = PyDField(default=3)

        TInvGen = TypeVar("TInvGen", bound=ConfInvGenBase)
        class CbleInvGenBase(Configurable[TInvGen], Generic[TInvGen]):
            def __init__(self, config: TInvGen):
                pass

        with pytest.raises(TypeError, match="Configurable `CbleInvGen1`'s config TypeVar .* bound to `PyDBaseModel`"):
            TInvGenBad = TypeVar("TInvGenBad", bound=int)
            class CbleInvGen1(Configurable[TInvGenBad], Generic[TInvGenBad]):
                def __init__(self, config: TInvGenBad):
                    pass

        with pytest.raises(TypeError, match=".*`CbleInvGen3`'s .* annotated as .* not .*ConfInvGenSubB.*"):
            class CbleInvGen3(CbleInvGenBase[ConfInvGenSubA]):
                def __init__(self, config: ConfInvGenSubB):
                    pass

        with pytest.raises(TypeError, match="Configurable `CbleInvGen4` has multiple conflicting config types:"):
            TInvGenA = TypeVar("TInvGenA", bound=ConfInvGenSubA)
            TInvGenB = TypeVar("TInvGenB", bound=ConfInvGenSubB)
            class CbleInvGen4(CbleInvGenBase[TInvGenA], CbleInvGenBase[TInvGenB]):
                def __init__(self, config: ConfInvGenSubA):
                    pass
