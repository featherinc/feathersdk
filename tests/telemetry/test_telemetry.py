from feathersdk.telemetry import *
from feathersdk.utils.feathertypes import *
from feathersdk.utils import currtime
from feathersdk.configs import PyDField
import numpy as np
import pytest


TCustomVal = TypeVar("TCustomVal", bound=Union[float, int, bool])
class MyTelemParam(TelemetryParameter[TCustomVal]):
    mode: Literal["r", "w", "rw", "x"] = PyDField(default="r")
    my_field: str = PyDField(default="default")
    my_id: int = PyDField(default=0)

class MyTelemParamSet(TelemetryParameterSet[MyTelemParam, TCustomVal]):
    param1: MyTelemParam[float] = MyTelemParam(mode='r', dtype=np.float32, telem_capacity=1000, my_id=1)
    param2: MyTelemParam[int] = MyTelemParam(mode='w', dtype=np.uint8, telem_capacity=5, my_field="custom", my_id=2)
    param3: MyTelemParam[bool] = MyTelemParam(mode='rw', dtype=np.bool, telem_capacity=1, my_id=3)
    param4: MyTelemParam[int] = MyTelemParam(mode='x', dtype=np.uint8, telem_capacity=5, my_field="custom2", my_id=4)


def test_telemetry_set_init_and_functions():
    myset, otherset = MyTelemParamSet(), MyTelemParamSet()

    # Make sure the sets can be used as keys even if they are different instances
    d1, d2 = {p: p.my_id for p in myset}, {p: p.my_id for p in otherset}
    for pset, pdict in [(myset, d2), (otherset, d1)]:
        for p in pset:
            assert pdict[p] == p.my_id
    
    assert myset.param1.model_dump() == {"mode": "r", "dtype": np.float32, "itemsize": 4, "telem_capacity": 1000, 
        "name": "param1", "my_field": "default", "my_id": 1}
    assert myset.param2.model_dump() == {"mode": "w", "dtype": np.uint8, "itemsize": 1, "telem_capacity": 5, 
        "name": "param2", "my_field": "custom", "my_id": 2}
    assert myset.param3.model_dump() == {"mode": "rw", "dtype": np.bool, "itemsize": 1, "telem_capacity": 1, 
        "name": "param3", "my_field": "default", "my_id": 3}
    assert myset.param4.model_dump() == {"mode": "x", "dtype": np.uint8, "itemsize": 1, "telem_capacity": 5, 
        "name": "param4", "my_field": "custom2", "my_id": 4}

    assert len(myset) == 4
    assert list(myset) == [myset.param1, myset.param2, myset.param3, myset.param4]
    assert [p for p in myset] == [myset.param1, myset.param2, myset.param3, myset.param4]
    assert myset.get_param_from_name("param1") == myset.param1
    assert myset.get_param_from_name("param2") == myset.param2
    assert myset.get_param_from_name("param3") == myset.param3
    assert myset.get_param_from_name("param4") == myset.param4

    with pytest.raises(UnknownTelemetryParamError):
        myset.get_param_from_name("param5")
    
    for p in myset:
        assert hash(p) == hash(f"{p.__class__.__name__}:{p.name}")


def test_telemetry_manager_init():
    myset = MyTelemParamSet()
    myman: TelemetryManager[MyTelemParamSet, MyTelemParam, TCustomVal] = TelemetryManager("test", myset)
    assert myman.name == "test"
    for param in myset:
        assert param in myman.buffers
        assert isinstance(myman.buffers[param], TimedCircularBuffer)
        assert myman.buffers[param].buffer.capacity == param.telem_capacity
        assert myman.buffers[param].buffer._buffer.dtype == param.dtype


def test_telemetry_manager_append_and_get_latest():
    myset = MyTelemParamSet()
    myman: TelemetryManager[MyTelemParamSet, MyTelemParam, TCustomVal] = TelemetryManager("test", myset)

    start_time = currtime()
    myman.append(myset.param1, 1.0, timestamp=start_time)
    myman.append(myset.param2, 2, timestamp=start_time)
    myman.append(myset.param3, True, timestamp=start_time)
    myman.append(myset.param4, 4, timestamp=start_time)
    assert myman.get_latest(myset.param1) == (1.0, start_time)
    assert myman.get_latest(myset.param2) == (2, start_time)
    assert myman.get_latest(myset.param3) == (True, start_time)
    assert myman.get_latest(myset.param4) == (4, start_time)
    assert myman.get_latest_value(myset.param1) == 1.0
    assert myman.get_latest_value(myset.param2) == 2
    assert myman.get_latest_value(myset.param3) == True
    assert myman.get_latest_value(myset.param4) == 4
    assert myman.get_latest_timestamp(myset.param1) == start_time
    assert myman.get_latest_timestamp(myset.param2) == start_time
    assert myman.get_latest_timestamp(myset.param3) == start_time
    assert myman.get_latest_timestamp(myset.param4) == start_time

    start_time = currtime()
    myman.append(myset.param1, 2.0)
    assert myman.get_latest_value(myset.param1) == 2.0
    assert start_time < myman.get_latest_timestamp(myset.param1) < currtime()
