from feathersdk.robot.instance_lock import get_robot_instance_lock, InstanceLockError, release_robot_instance_lock, \
    is_robot_instance_locked
from .._testing_utils import is_slow_test_system, is_running_as_sudo
import os
import pytest
import signal
import pwd
from filelock import FileLock
from feathersdk.utils import get_lock_file_path, exponential_timeout, FeatherSubProcess, format_exc, Path
from ..conftest import MP_CONTEXT_METHOD, _temp_file
from feathersdk.utils.feathertypes import Optional


_MAX_PROCESS_RUN_TIME = 3.0


_SIGTERM_MSG = "SIGTERM"
_INITIALIZED_MSG = "Initialized"
_TIMEOUT_MSG = "Timed out waiting for SIGTERM"


def _drop_privileges():
    """Drop privileges to a non-root user."""
    if not is_running_as_sudo():
        raise RuntimeError("Cannot drop privileges: not running as root")
    
    # Try to find a non-root user
    # TODO: Figure out how to find this user automatically
    users = ["glorifiedstatistics", "feather"]
    for user in users:
        try:
            new_user = pwd.getpwnam(user)
            break
        except KeyError:
            continue
    if new_user is None:
        raise RuntimeError("Failed to find a non-root user")
    os.setgid(new_user.pw_gid)
    os.setuid(new_user.pw_uid)
    
    # Verify we're no longer root
    if is_running_as_sudo():
        raise RuntimeError("Failed to drop privileges: still running as root")


def _read_log(filepath: Path) -> str:
    with open(filepath, "r") as f:
        return f.read()

def _write_log(filepath: Optional[Path], msg: str) -> None:
    if filepath is None:
        return msg
    with open(filepath, "w") as f:
        f.write(msg)


def _instance_lock_thread(allow_term: bool, override: bool, drop_privileges: bool, allow_timeout: bool, filepath: Optional[Path] = None) -> None:
    """Acquired the instance lock and sleeps to mimick a running robot."""
    try:
        caught_sigterm = False

        def _sigterm_handler(*args):
            nonlocal caught_sigterm
            caught_sigterm = True
        signal.signal(signal.SIGTERM, _sigterm_handler)

        if drop_privileges:
            _drop_privileges()
        get_robot_instance_lock(override_lock=override, strict=True)
        
        _write_log(filepath, _INITIALIZED_MSG)
        
        # Now wait until we've gotten an exception
        try:
            exponential_timeout(0.5 if allow_timeout else _MAX_PROCESS_RUN_TIME, await_true=lambda: caught_sigterm and allow_term)
            return _write_log(filepath, _SIGTERM_MSG)
        except TimeoutError:
            if allow_timeout:
                return _write_log(filepath, _TIMEOUT_MSG)
            raise
        
    except Exception:
        return _write_log(filepath, f"Unknown exception in _instance_lock_thread: {format_exc()}")


def _return_has_lock_thread() -> bool:
    return is_robot_instance_locked()


class TestInstanceLock:
    """Releases the instance lock before each test and after all tests."""

    def setup_method(self) -> None:
        release_robot_instance_lock(allow_no_lock=True)

    @classmethod
    def teardown_class(cls) -> None:
        release_robot_instance_lock(allow_no_lock=True)

    def test_get_instance_lock(self) -> None:
        # Get the lock from scratch
        if get_lock_file_path().exists():
            get_lock_file_path().unlink()
        get_robot_instance_lock(override_lock=False)
        assert is_robot_instance_locked()

    def test_get_release_get_instance_lock(self) -> None:
        # Get instance lock when we already have it, testing both strict and non-strict modes
        get_robot_instance_lock(override_lock=False, strict=True)
        assert is_robot_instance_locked()
        with pytest.raises(InstanceLockError, match="We already have the instance lock"):
            get_robot_instance_lock(override_lock=False, strict=True)
        get_robot_instance_lock(override_lock=False, strict=False)
        assert is_robot_instance_locked()

        # We can release and re-acquire the lock
        release_robot_instance_lock()
        assert not is_robot_instance_locked()
        get_robot_instance_lock(override_lock=False, strict=True)
        assert is_robot_instance_locked()

        # Fails to re-release the lock
        release_robot_instance_lock()
        assert not is_robot_instance_locked()
        with pytest.raises(InstanceLockError, match="We do not have the instance lock"):
            release_robot_instance_lock()

    def test_failed_to_acquire_lock(self) -> None:
        with FileLock(get_lock_file_path(), timeout=0.1):
            assert get_lock_file_path().exists()
            with pytest.raises(InstanceLockError, match="Failed to acquire file lock at"):
                get_robot_instance_lock(override_lock=False, strict=True, timeout=0.1)

    def test_other_process_got_lock(self) -> None:
        log_file = _temp_file()
        kwargs = {"allow_term": True, "override": False, "drop_privileges": False, "allow_timeout": False, "filepath": log_file}
        p = FeatherSubProcess(step_target=_instance_lock_thread, kwargs=kwargs, start_method=MP_CONTEXT_METHOD, run_once=True).start()
        exponential_timeout(_MAX_PROCESS_RUN_TIME, await_true=lambda: _read_log(log_file) == _INITIALIZED_MSG, msg=f"Process didn't init")

        # Other process has lock
        assert not is_robot_instance_locked()
        with pytest.raises(InstanceLockError, match="Another instance of the robot is already running"):
            get_robot_instance_lock(override_lock=False, strict=True)
        
        # We can terminate the other process (we should always have permissions since we spawned it), and sends SIGTERM
        assert p.is_alive()
        get_robot_instance_lock(override_lock=True, strict=True)
        exponential_timeout(_MAX_PROCESS_RUN_TIME, await_false=lambda: p.is_alive())
        assert _read_log(log_file) == _SIGTERM_MSG

        # Other process did not sigterm peacefully, so we send SIGKILL
        release_robot_instance_lock()
        kwargs.update({"allow_term": False})
        _write_log(log_file, "")
        p = FeatherSubProcess(step_target=_instance_lock_thread, kwargs=kwargs, start_method=MP_CONTEXT_METHOD, run_once=True).start()
        exponential_timeout(_MAX_PROCESS_RUN_TIME, await_true=lambda: _read_log(log_file) == _INITIALIZED_MSG, msg="Process didn't init")

        get_robot_instance_lock(override_lock=True, strict=True)
        exponential_timeout(_MAX_PROCESS_RUN_TIME, await_false=lambda: p.is_alive())
        assert _read_log(log_file) == _INITIALIZED_MSG  # Message should not have changed since we killed it

    def test_kill_permissions_error(self) -> None:
        if not is_running_as_sudo():
            assert False, "Test must be run as sudo"
        
        # Get the lock as root (current process)
        get_robot_instance_lock(override_lock=False, strict=True)
        assert is_robot_instance_locked()
        log_file = _temp_file()
        
        # Spawn a child process with dropped privileges that tries to override the lock, but should fail
        kwargs = {"allow_term": False, "override": True, "drop_privileges": True, "filepath": log_file, "allow_timeout": False}
        p = FeatherSubProcess(
            step_target=_instance_lock_thread, kwargs=kwargs, start_method=MP_CONTEXT_METHOD, run_once=True
        ).start().wait(_MAX_PROCESS_RUN_TIME)

        result = _read_log(log_file)
        assert InstanceLockError.__name__ in _read_log(log_file) and "No permissions to kill" in _read_log(log_file), \
            "Process should have raised InstanceLockError about no permissions to kill: " + str(_read_log(log_file))
        assert is_robot_instance_locked()

    def test_many_processes_in_thunderdome(self) -> None:
        # Spawn many processes that all try to get the lock, and make sure only 1 gets it
        # NOTE: This test can concievably fail if it takes too long to spawn all the processes, then the first process
        #   that got the lock may exit before the other processes have even started.
        n_procs = 8

        kwargs = {"allow_term": True, "override": False, "drop_privileges": False, "allow_timeout": True, "filepath": None}
        procs = [
            FeatherSubProcess(step_target=_instance_lock_thread, kwargs=kwargs, start_method=MP_CONTEXT_METHOD, run_once=True).start() 
            for _ in range(n_procs)
        ]
        exponential_timeout(_MAX_PROCESS_RUN_TIME, await_true=lambda: all(proc.began_execution() for proc in procs))
        exponential_timeout(_MAX_PROCESS_RUN_TIME, await_true=lambda: all(not proc.is_alive() for proc in procs))
        
        found_good = False
        for result in [proc.get_result() for proc in procs]:
            if result == _TIMEOUT_MSG:
                assert not found_good, "Multiple processes got the lock"
                found_good = True
            else:
                assert InstanceLockError.__name__ in result and "Another instance of the robot is already running" in result, \
                    "Process should have raised InstanceLockError about failed to acquire file lock: " + result

    def test_multiprocessing_process_doesnt_have_lock(self) -> None:
        get_robot_instance_lock(override_lock=False, strict=True)
        assert is_robot_instance_locked()

        proc = FeatherSubProcess(step_target=_return_has_lock_thread, run_once=True, start_method=MP_CONTEXT_METHOD)
        proc.start().wait(_MAX_PROCESS_RUN_TIME)
        proc.reraise_error(allow_no_error=True)
        assert proc.get_result() is False
