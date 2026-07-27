import pytest
import numpy as np
import pandas as pd
from feathersdk.utils.feathertypes import *
from feathersdk.telemetry.data_monitor import ParquetDataMonitor, TDataMonitor, DataBlockDtype, DataMonitorDataType, \
    ParquetDataMonitorConfig
from feathersdk.utils.featherthreads import FeatherThread
from feathersdk.logging import reset_logging
from feathersdk.utils import currtime
from ..conftest import init_testing_logging
from feathersdk.comms.socketcan_tcp import CanSocketResult
import ctypes
from numpy.ctypeslib import as_array


class _DataMonitorCM(Generic[TDataMonitor]):
    def __init__(self, cls: Type[TDataMonitor], *args: Any, **kwargs: Any) -> None:
        self._dm = cls(*args, **kwargs)

    def __enter__(self) -> TDataMonitor:
        return self._dm

    def __exit__(self, *args: Any, **kwargs: Any) -> None:
        self._dm.abort()


def test_cant_initialize_data_monitor_before_logging():
    """Test that we can't initialize a data monitor before logging has been initialized."""
    reset_logging()
    with pytest.raises(RuntimeError, match="DataMonitor cannot be initialized before logging has been initialized"):
        ParquetDataMonitor(ParquetDataMonitorConfig(name="test", column_schema=[("a", int)]))
    init_testing_logging(log_init_info=False)


def _check_data_matches_schema(df: pd.DataFrame, schema: list[Tuple[str, DataMonitorDataType]], data: list[list[Any]]) -> None:
    assert len(df) > 0
    assert [len(data[j]) for j in range(len(schema))] == [len(df)] * len(schema)

    arrs = [np.array(data[j]) for j in range(len(schema))]
    for j in range(len(schema)):
        if isinstance(schema[j][1], DataBlockDtype):
            test_arr = np.vstack([df[f"{schema[j][0]}_{i}"].to_numpy() for i in range(schema[j][1].n_cols)]).T
        else:
            test_arr = df[schema[j][0]].to_numpy()
        
        assert np.allclose(test_arr, arrs[j], rtol=1e-6, atol=1e-6)


def test_create_simple_parquet_data_monitor():
    """Test that we can create a simple parquet data monitor."""
    with _DataMonitorCM(ParquetDataMonitor, ParquetDataMonitorConfig(name="test", column_schema=[("a", int), ("b", np.float32)])) as dm:
        dm.append((1, 2.3))
    
    assert dm.file_path.exists()
    df = pd.read_parquet(dm.file_path)
    assert len(df) == 1
    assert df["a"].iloc[0] == 1
    assert df["b"].iloc[0] == 2.3


def test_complicated_parquet_data_monitor_and_type_limits():
    """A parquet data monitor with a complicated schema, and test the type limits."""
    schema = [
        ("a", np.uint32),
        ("b", np.float32),
        ("c", int),  # becomes int64
        ("d", DataBlockDtype(np.float64, 4)),
        ("e", DataBlockDtype(np.bool_, 12)),
        ("g", float),
    ]
    def generate_datapoint() -> list[Any]:
        return [
            rng.integers(0, 2**32 - 1),
            rng.uniform(-2.0**120, 2.0**120),
            rng.integers(-2**63, 2**63 - 1),
            rng.uniform(-2.0**120, 2.0**120, size=4),
            rng.choice([True, False], size=12),
            rng.uniform(-2.0**120, 2.0**120),
        ]
    
    rng = np.random.default_rng(1234567)
    data = [[] for j in range(len(schema))]

    with _DataMonitorCM(ParquetDataMonitor, ParquetDataMonitorConfig(name="test", column_schema=schema)) as dm:
        test_data = generate_datapoint()

        # Check overflows
        for idx, val in [(0, 2**32), (0, -1), (2, 2**63), (2, -2**63 - 1)]:
            old_val, test_data[idx] = test_data[idx], val
            with pytest.raises(OverflowError):
                dm.append(test_data)
            test_data[idx] = old_val
        
        # Check boundaries
        for idx, val in [(0, 2**32 - 1), (0, 0), (2, 2**63 - 1), (2, -2**63)]:
            test_data[idx] = val
            for j in range(len(schema)):
                data[j].append(test_data[j])
            dm.append(test_data)
        
        # Do a bunch of random datapoints
        for _ in range(1000):
            test_data = generate_datapoint()
            for j in range(len(schema)):
                data[j].append(test_data[j])
            dm.append(test_data)
    
    _check_data_matches_schema(pd.read_parquet(dm.file_path), schema, data)


def test_multithreaded_parquet_data_monitor(buffer_size: int = 10_000, flush_interval: float = 1.0):
    """Test that we can use a parquet data monitor in a multithreaded environment."""
    n_threads = 10
    n_datapoints = 20_000
    rng = np.random.default_rng(1234567)

    schema = [
        ("idx", np.int32),
        ("b", DataBlockDtype(np.int16, 12)),
        ("c", np.float64),
        ("d", np.bool_),
        ("e", DataBlockDtype(np.uint8, 4)),
        ("f", DataBlockDtype(np.bool_, 2)),
    ]
    def generate_datapoint() -> list[Any]:
        return [
            rng.integers(-2**15, 2**15 - 1, size=12),
            rng.uniform(-2.0**120, 2.0**120),
            rng.choice([True, False]),
            rng.integers(0, 2**8 - 1, size=4),
            rng.choice([True, False], size=2),
        ]
    
    rows = [generate_datapoint() for _ in range(n_datapoints)]
    data = [list(range(n_datapoints))] + [[rows[i][j] for i in range(n_datapoints)] for j in range(len(schema) - 1)]

    thread_inds = np.array_split(np.arange(n_datapoints), n_threads)
    
    config = ParquetDataMonitorConfig(name="test", column_schema=schema, buffer_size=buffer_size, flush_interval=flush_interval)
    with _DataMonitorCM(ParquetDataMonitor, config) as dm:

        def _thread_func(idx: int) -> None:  # Add all datapoints, randomly flush with small chance
            for i in thread_inds[idx]:
                dm.append([i, *rows[i]])
                if rng.random() < 0.01:
                    dm.flush()
                    
        threads = [FeatherThread(step_target=_thread_func, run_once=True, args=(i,)) for i in range(n_threads)]
        for thread in threads:
            thread.start()
        for thread in threads:
            thread.wait(timeout=10.0)
        for thread in threads:
            if thread.raised_error():
                raise thread.reraise_error()

    _check_data_matches_schema(pd.read_parquet(dm.file_path).sort_values(by="idx"), schema, data)
