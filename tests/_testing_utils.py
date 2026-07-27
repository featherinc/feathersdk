import os
from feathersdk.utils import FeatherShellProcess
import pytest
import platform
import threading
from typing import Optional
from feathersdk.configs import PyDBaseModel
from feathersdk.utils.feathertypes import Any, TypeVar, ParamSpec, List
from feathersdk.comms.can_system import enable_can_interface


# Tolerance for comparing actual float values to those reconstructed from sending 16-bit val to motor
ROBSTRIDE_FLOAT_EPS = 1e-3
ROBSTRIDE_UINT16_EPS = 1e-2


P = ParamSpec("P")
R = TypeVar("R")


def is_running_as_sudo() -> bool:
    """Returns True if we are running as sudo, False otherwise."""
    return os.geteuid() == 0


def has_hypervisor_flag() -> bool:
    """Returns True if the system has a hypervisor flag in /proc/cpuinfo, False otherwise.
    
    Should work on most Linux/MacOS VM systems.
    """
    try:
        with open("/proc/cpuinfo", 'r') as f:
            return "hypervisor" in f.read().lower()
    except FileNotFoundError:
        return False


def is_testing_in_vm() -> bool:
    """Returns True if we are testing in a VM, False otherwise."""
    if platform.system().lower() != "linux":
        raise NotImplementedError(f"Haven't implemented testing in VM for non-Linux systems yet: {platform.system()}")
    return os.getenv("TESTING_VM") == "1" or has_hypervisor_flag()


def is_testing_on_jetson() -> bool:
    """Returns True if we are testing on a Jetson Nano, False otherwise."""
    result = FeatherShellProcess(["uname", "-a"]).start().wait(timeout=1.0).get_result().assert_success()
    return "tegra-ubuntu" in result.stdout.decode("utf-8").lower()


def is_vm_or_ci_system() -> bool:
    """Returns True if we are testing on a VM or CI system, False otherwise."""
    return os.getenv("CI") == "true" or is_testing_in_vm()


def is_slow_test_system() -> bool:
    """Returns True if we are testing on a slow system (VM, CI, or Jetson), False otherwise."""
    return is_vm_or_ci_system() or is_testing_on_jetson()


# Time it takes to send a vCAN message and receive the response. Add more wait time in VMs because they're slower vCAN.
PROCESS_RESULTS_HZ = 200.0
RECV_VCAN_MSG_SLEEP = (12.0 if is_slow_test_system() else 2.1) * 1 / PROCESS_RESULTS_HZ

_VCAN_LOCK = threading.Lock()
_VCAN_IDX = 0

def spawn_new_vcans(num_vcans: int, enable: bool = True, timeout: float = 2.0) -> List[str]:
    """Spawns new vCAN interfaces."""
    with _VCAN_LOCK:
        global _VCAN_IDX
        vcans = [f"vcan{_VCAN_IDX + i}" for i in range(num_vcans)]
        _VCAN_IDX += num_vcans

        for vcan in vcans:
            if not vcan.startswith("vcan"):
                raise ValueError("Must use a vCAN interface for this test")
            if enable:
                enable_can_interface(vcan, timeout=timeout)
    return vcans


def assert_approx_eq(
    actual: Any, exp: Any, rel: Optional[float] = None, abs: Optional[float] = None, path: str = "", msg: str = ""
) -> None:
    """Assert that two values are approximately equal, using approximate equality for float values.
    
    Recursively compares values, using pytest.approx() for float comparisons.
    Currently works with nested dataclasses, lists, dicts, floats, and anything else that can be compared with ==.
    
    Args:
        actual: The actual value (can be a dataclass, dict, list, or primitive)
        exp: The expected value (same structure as actual)
        rel: Relative tolerance for float comparisons (passed to pytest.approx)
        abs: Absolute tolerance for float comparisons (passed to pytest.approx)
        path: Current path in the structure (for error messages)
        msg: Additional message to add to the error message
    
    Raises:
        AssertionError: If the values are not approximately equal
    """
    # Handle pydantic models
    if isinstance(actual, PyDBaseModel) and isinstance(exp, PyDBaseModel):
        assert_approx_eq(actual.model_dump(), exp.model_dump(), rel=rel, abs=abs, path=path, msg=msg)
        return
    
    # Handle dictionaries
    if isinstance(actual, dict) and isinstance(exp, dict):
        assert actual.keys() == exp.keys(), f"Keys differ at {path or 'root'}: {actual.keys()} != {exp.keys()}"
        for key in actual.keys():
            assert_approx_eq(actual[key], exp[key], rel=rel, abs=abs, path=f"{path}.{key}" if path else key, msg=msg)
        return
    
    # Handle lists/tuples
    if isinstance(actual, (list, tuple)) and isinstance(exp, (list, tuple)):
        assert len(actual) == len(exp), f"Lengths differ at {path or 'root'}: {len(actual)} != {len(exp)}"
        for i, (a, e) in enumerate(zip(actual, exp)):
            assert_approx_eq(a, e, rel=rel, abs=abs, path=f"{path}[{i}]" if path else f"[{i}]", msg=msg)
        return
    
    # Handle floats with approximate equality
    if isinstance(actual, float) or isinstance(exp, float):
        assert actual == pytest.approx(exp, rel=rel, abs=abs), \
            f"Float values differ at {path or 'root'}: actual {actual} != expected {exp} (rel={rel}, abs={abs}), diff={actual - exp}. Message: {msg}"
        return
    
    # For all other types, use exact equality
    assert actual == exp, f"Values differ at {path or 'root'}: actual {actual!r} != expected {exp!r}. Message: {msg}"


def assert_is_increasing(values: List[float], monotonic: bool = True) -> None:
    """Assert that the values are increasing.
    
    Args:
        values: The values to check.
        monotonic: Whether the values must be strictly increasing (False) or non-decreasing (True).
    """
    if len(values) < 2:
        return True
    
    for i in range(1, len(values)):
        if monotonic:
            assert values[i - 1] <= values[i], f"Values are not non-decreasing at {i}: {values[i - 1]} > {values[i]}"
        else:
            assert values[i - 1] < values[i], f"Values are not increasing at {i}: {values[i - 1]} >= {values[i]}"
