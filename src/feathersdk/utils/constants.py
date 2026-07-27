"""Constants used across the feathersdk library"""
from .feathertypes import Path, Any, Callable


__IN_CONFIGS: bool = False
"""Whether we are currently constructing configs."""

_ROOT_FEATHER_PATH = "/feathersys"
"""The base path to all things feather on the system."""

_CALIBRATION_STATES_DIRNAME = "calibration_states"
"""The name of the calibration states directory. Stores current motor calibration states."""

_SYSTEM_STATE_DIRNAME = "state"
"""The name of the system state directory. Stores current system state (IE: battery state, etc.)."""

_LOCK_FILENAME = ".robot_instance.lock"
"""The name of the lock file for the robot instance."""

_PID_FILENAME = ".robot_instance.pid"
"""The name of the PID file for the robot instance."""

_FEATHER_SERVER_IP = "127.0.0.1"
"""The IP address of the feather server."""

_FEATHER_SERVER_PORT = 51007
"""The port of the feather server."""


def _set_in_configs(in_configs: bool) -> None:
    """Set whether we are currently constructing configs."""
    global __IN_CONFIGS
    __IN_CONFIGS = in_configs


def _only_modify_in_configs(func: Callable[[Any], None]) -> Callable[[Any], None]:
    """Decorator to only allow modification of constants only when we are constructing configs."""
    def wrapper(*args, **kwargs):
        if __IN_CONFIGS:
            return func(*args, **kwargs)
        else:
            raise RuntimeError("Can only modify constants when constructing configs, not during runtime.")
    return wrapper


def get_root_feather_path() -> Path:
    """Get the root feather path."""
    if not Path(_ROOT_FEATHER_PATH).exists():
        raise RuntimeError(f"Root feather path \"{_ROOT_FEATHER_PATH}\" does not exist.")
    return Path(_ROOT_FEATHER_PATH)


@_only_modify_in_configs
def set_root_feather_path(path: Path) -> None:
    """Set the root feather path."""
    global _ROOT_FEATHER_PATH
    _ROOT_FEATHER_PATH = path


def get_calibration_state_dir() -> Path:
    """Get the path to the calibration state directory."""
    return get_root_feather_path() / _CALIBRATION_STATES_DIRNAME


def get_system_state_dir() -> Path:
    """Get the path to the system state directory."""
    return get_root_feather_path() / _SYSTEM_STATE_DIRNAME


def get_lock_file_path() -> Path:
    """Get the path to the lock file for the robot instance."""
    return get_system_state_dir() / _LOCK_FILENAME


def get_pid_file_path() -> Path:
    """Get the path to the PID file for the robot instance."""
    return get_system_state_dir() / _PID_FILENAME


def _build_directories() -> None:
    """Build the directories for the feather system."""
    get_calibration_state_dir().mkdir(parents=True, exist_ok=True)
    get_system_state_dir().mkdir(parents=True, exist_ok=True)


def get_feather_server_ip() -> str:
    """Get the IP address of the feather server."""
    return _FEATHER_SERVER_IP


def get_feather_server_port() -> int:
    """Get the port of the feather server."""
    return _FEATHER_SERVER_PORT
