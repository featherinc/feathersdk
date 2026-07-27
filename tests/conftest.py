from feathersdk.comms.socketcan_tcp import _unload_socketcan_library, _LIB_SO, _set_validate_lib_args
from feathersdk.comms.comms_manager import get_comms_manager, CommsManagerConfig, initialize_comms_manager
import os
import pytest
from ._testing_utils import *
from feathersdk.comms.can_system import disable_can_interface, get_can_links
from feathersdk.logging import init_logging, LoggingConfig, ERROR, flush_logs
from feathersdk.utils import Path, get_lock_file_path
import shutil
import uuid


# Check for errors in the library arguments for testing
_set_validate_lib_args(True)


COMMS_MANAGER_CONFIG = CommsManagerConfig(
    max_can_rate=3500.0,
    can_leniency=30.0,
    result_operating_frequency=PROCESS_RESULTS_HZ,
    await_thread_start_timeout=1.0,
    processing_toggle_timeout=2.0,
    DANGEROUS_disable_overload_checks=True,  # Set this here since most tests don't care. We can override in tests as needed
)

CONSOLE_LOG_LEVEL = ERROR


MP_CONTEXT_METHOD = "spawn"


def remove_all_vcan_interfaces() -> None:
    """Remove all vCAN interfaces."""
    disable_can_interface(list(get_can_links(include_can=False, include_vcan=True).keys()))


def __pre_testing_setup() -> None:
    """Code that runs before testing starts to clean up the environment"""
    if os.path.exists(get_lock_file_path()):
        os.remove(get_lock_file_path())

    _unload_socketcan_library(delete_lib=True)
    initialize_comms_manager(COMMS_MANAGER_CONFIG)
    remove_all_vcan_interfaces()

    if _TEMP_DIR.exists():
        shutil.rmtree(_TEMP_DIR)


def __post_testing_cleanup() -> None:
    """Code that runs after all tests complete to clean up the environment"""
    try:
        get_comms_manager().reset()
    except Exception as e:
        print(f"Testing error resetting comms manager: {e}")

    try:
        remove_all_vcan_interfaces()
    except Exception as e:
        print(f"Testing error removing vCAN interfaces: {e}")
    
    _unload_socketcan_library(delete_lib=True)

    try:
        flush_logs()
    except Exception as e:
        print(f"Testing error flushing logs: {e}")
    
    if _TEMP_DIR.exists():
        shutil.rmtree(_TEMP_DIR)


def init_testing_logging(log_init_info: bool = True) -> None:
    """Initialize logging for testing."""
    init_logging(LoggingConfig(disable_file_logging=True, console_level=CONSOLE_LOG_LEVEL, log_init_info=log_init_info))


def pytest_configure(config):
    """Run right after command line parsing and configuration is done, but before collecting/executing tests."""
    # Register custom markers for tests
    config.addinivalue_line(
        "markers", "hardware: mark test as requiring hardware (deselect with '-m \"not hardware\"')"
    )
    config.addinivalue_line(
        "markers", "stress: mark test as a stress test (may take longer to run)"
    )

    init_testing_logging(log_init_info=True)

    # Remove the library file if it exists, so we can ensure it's recompiled after any changes to the source code.
    if os.path.exists(_LIB_SO):
        os.remove(_LIB_SO)
    
    # Inform user of the testing environment
    if is_testing_in_vm():
        print("Testing in VM environment")
    if is_testing_on_jetson():
        print("Testing on Jetson Nano")
    
    # Run the global testing cleanup to make sure we start with a clean slate
    __pre_testing_setup()


@pytest.fixture(autouse=True)
def __per_test_fixture():
    """Code that is run before (everything before `yield`) and after (everything after `yield`) each test."""
    yield
    flush_logs()


def pytest_sessionfinish(session, exitstatus):
    # Run post-testing cleanup after all tests complete
    __post_testing_cleanup()


@pytest.fixture()
def vcan_iface() -> str:
    """Fixture to spawn a new vCAN interface."""
    return spawn_new_vcans(1)[0]


_TEMP_DIR = Path("/tmp/feathersdk_test_temp_dir")


def _testing_temp_dir() -> Path:
    """Get the testing temporary directory, which is created and cleaned up automatically."""
    _TEMP_DIR.mkdir(parents=True, exist_ok=True)
    return _TEMP_DIR


def _temp_file() -> Path:
    """Create a temporary file."""
    temp_file = _testing_temp_dir() / f"feathersdk_test_temp_file_{uuid.uuid4()}.txt"
    temp_file.touch()
    os.chmod(temp_file, 0o666)
    return temp_file


testing_temp_dir = pytest.fixture()(lambda: _testing_temp_dir())
temp_file = pytest.fixture()(lambda: _temp_file())
