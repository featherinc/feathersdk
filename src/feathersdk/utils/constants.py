"""Constants used across the feathersdk library"""
from .feathertypes import Path, Callable, P


__IN_CONFIGS: bool = False
"""Whether we are currently constructing configs."""

_ROOT_FEATHER_PATH = "/feathersys"
"""The base path to all things feather on the system."""

_CALIBRATION_STATES_DIRNAME = "calibration_states"
"""The name of the calibration states directory. Stores current motor calibration states."""

_SYSTEM_STATE_DIRNAME = "state"
"""The name of the system state directory. Stores current system state (IE: battery state, etc.)."""

_CONFIGS_DIRNAME = "configs"
"""The name of the configs directory within _ROOT_FEATHER_PATH."""

_URDF_DIRNAME = "urdf"
"""The name of the URDF directory within _ROOT_FEATHER_PATH."""

_LOGS_DIRNAME = "logs"
"""The name of the logs directory within _ROOT_FEATHER_PATH."""

_LOCK_FILENAME = ".robot_instance.lock"
"""The name of the lock file for the robot instance."""

_PID_FILENAME = ".robot_instance.pid"
"""The name of the PID file for the robot instance."""

_FEATHER_SERVER_IP = "127.0.0.1"
"""The IP address of the feather server."""

_FEATHER_SERVER_PORT = 51007
"""The port of the feather server."""

_ROBOT_CONFIG_FILENAME = "robot_conf.py"
"""The name of the robot config filename."""

_USING_COMPILED_BACKEND = False
"""Whether we are using the compiled backend."""


def _set_in_configs(in_configs: bool) -> None:
    """Set whether we are currently constructing configs."""
    global __IN_CONFIGS
    __IN_CONFIGS = in_configs


def _only_modify_in_configs(func: Callable[P, None]) -> Callable[P, None]:
    """Decorator to only allow modification of constants only when we are constructing configs."""
    def wrapper(*args: P.args, **kwargs: P.kwargs) -> None:
        if __IN_CONFIGS:
            return func(*args, **kwargs)
        else:
            raise RuntimeError("Can only modify constants when constructing configs, not during runtime.")
    return wrapper


def get_root_feather_path(allow_nonexistent: bool = False) -> Path:
    """Get the root feather path."""
    if not Path(_ROOT_FEATHER_PATH).exists() and not allow_nonexistent:
        raise RuntimeError(f"Root feather path \"{_ROOT_FEATHER_PATH}\" does not exist.")
    return Path(_ROOT_FEATHER_PATH)


@_only_modify_in_configs
def set_root_feather_path(path: Path) -> None:
    """Set the root feather path."""
    global _ROOT_FEATHER_PATH
    _ROOT_FEATHER_PATH = str(path)


@_only_modify_in_configs
def set_using_compiled_backend(using_compiled_backend: bool) -> None:
    """Set whether we are using the compiled backend."""
    global _USING_COMPILED_BACKEND
    _USING_COMPILED_BACKEND = using_compiled_backend


def get_using_compiled_backend() -> bool:
    """Get whether we are using the compiled backend."""
    return _USING_COMPILED_BACKEND


def get_calibration_state_dir() -> Path:
    """Get the path to the calibration state directory."""
    return get_root_feather_path() / _CALIBRATION_STATES_DIRNAME


def get_system_state_dir() -> Path:
    """Get the path to the system state directory."""
    return get_root_feather_path() / _SYSTEM_STATE_DIRNAME


def get_configs_dir() -> Path:
    """Get the path to the configs directory."""
    return get_root_feather_path() / _CONFIGS_DIRNAME


def get_urdf_dir() -> Path:
    """Get the path to the installed URDF directory."""
    return get_root_feather_path() / _URDF_DIRNAME


def get_logs_dir() -> Path:
    """Get the path to the logs directory."""
    return get_root_feather_path() / _LOGS_DIRNAME


def get_robot_urdf_path() -> Path:
    """Get the path to the installed robot URDF file."""
    return get_urdf_dir() / "urdf" / "robot.urdf"


def get_lock_file_path() -> Path:
    """Get the path to the lock file for the robot instance."""
    return get_system_state_dir() / _LOCK_FILENAME


def get_pid_file_path() -> Path:
    """Get the path to the PID file for the robot instance."""
    return get_system_state_dir() / _PID_FILENAME


def get_robot_config_path() -> Path:
    """Get the path to the robot config file."""
    return get_configs_dir() / _ROBOT_CONFIG_FILENAME


def _build_directories() -> None:
    """Build the directories for the feather system."""
    get_calibration_state_dir().mkdir(parents=True, exist_ok=True)
    get_system_state_dir().mkdir(parents=True, exist_ok=True)
    get_configs_dir().mkdir(parents=True, exist_ok=True)


def get_feather_server_ip() -> str:
    """Get the IP address of the feather server."""
    return _FEATHER_SERVER_IP


def get_feather_server_port() -> int:
    """Get the port of the feather server."""
    return _FEATHER_SERVER_PORT


_HOT_PATH_SAMPLE_RATE = 0.001
"""The sample rate for hot path performance profiling."""
