from feathersdk.comms.socketcan_tcp import *
from feathersdk.comms.socketcan_tcp import _clear_err_str, _get_err_str, _LIB_SO, _cansend, _CAN_DATA_SIZE, \
    __compile_load_lib, _add_endpoint, _unload_socketcan_library, _clear_all_sockets, _add_endpoint, _ensure_lib, \
    _VALIDATE_LIB_ARGS
from feathersdk.comms.socketcan_tcp.recompilation import recompile_if_needed, _needs_recompile, _get_source_hash, \
    _get_binary_stored_hash
import os
import pytest
import multiprocessing as mp
import traceback
from .._testing_utils import is_slow_test_system
from ..conftest import MP_CONTEXT_METHOD


def test_clear_err_str() -> None:
    _ensure_lib()
    _clear_err_str()
    assert _get_err_str() == ""


def test_is_testing_with_validation() -> None:
    assert _VALIDATE_LIB_ARGS


def _compile_thread(idx: int) -> str:
    try:
        __compile_load_lib()
    except Exception as e:
        return f"Thread {idx} failed to compile the library: {traceback.format_exc()}"
    return ""


class TestNeedsUnloadLibrary:
    """Tests that require that we unload the library before running."""
    
    def setup_method(self):
        _unload_socketcan_library(delete_lib=True)
    
    def test_auto_compile(self) -> None:
        assert not os.path.exists(_LIB_SO)
        _ensure_lib()
        assert os.path.exists(_LIB_SO)
    
    def test_many_compile_at_once(self) -> None:
        n_threads = 10 if is_slow_test_system() else 100
        with mp.get_context(MP_CONTEXT_METHOD).Pool(n_threads) as pool:
            results = pool.map(_compile_thread, range(n_threads))
        assert all(result == "" for result in results), "Some threads failed to compile the library"

    def test_recompile_hash(self) -> None:
        source_hash = _get_source_hash()
        assert _get_source_hash() == source_hash

        assert recompile_if_needed() == _LIB_SO
        assert os.path.exists(_LIB_SO)

        assert not _needs_recompile(source_hash)

        mod_file = os.path.join(os.path.dirname(_LIB_SO), "sct_write.h")
        with open(mod_file, "r") as f:
            old_data = f.read()
        
        try:
            with open(mod_file, 'w') as f:
                f.write(old_data + "aaaa")
            
            new_source_hash = _get_source_hash()
            assert _needs_recompile(new_source_hash)
            assert new_source_hash != _get_binary_stored_hash()

            recompile_if_needed()
            assert _get_source_hash() == new_source_hash
            assert not _needs_recompile(new_source_hash)
            assert new_source_hash == _get_binary_stored_hash()
            
        finally:
            with open(mod_file, 'w') as f:
                f.write(old_data)


def test_cansend(vcan_iface: str) -> None:
    _ensure_lib()
    _clear_all_sockets()
    socket_idx = _add_endpoint(vcan_iface)

    # Test invalid arguments (on python side)
    with pytest.raises(OverflowError):
        _cansend(socket_idx, True, 2**32, b"12345678")  # CAN ID too large
    with pytest.raises(OverflowError):
        _cansend(socket_idx, True, -1, b"12345678")  # CAN ID signed
    with pytest.raises(TypeError):
        _cansend(socket_idx, 1, 0x123, b"12345678")  # Gave non-boolean for extended
    with pytest.raises(ValueError):
        _cansend(socket_idx, True, 0x123, b"1" * (_CAN_DATA_SIZE + 1))  # Data too long
    with pytest.raises(ValueError):
        _cansend(socket_idx, True, 0x123, b"1")  # Data too short
        
    # Send a real command
    _cansend(socket_idx, True, 0x123, b"12345678")
    
    # Test invalid arguments but iface is valid
    with pytest.raises(SCTUserError):
        _cansend(socket_idx, True, 2**31, b"12345678")  # CAN ID too large for extended ID
    with pytest.raises(SCTUserError):
        _cansend(socket_idx, False, 0x7FF + 1, b"12345678")  # CAN ID too large for standard ID
