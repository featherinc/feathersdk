import os
import psutil
import signal
from filelock import FileLock, Timeout as _FLTimeoutError
import time
from feathersdk.utils import timediff, currtime, get_lock_file_path, get_pid_file_path, Path, suppress
from feathersdk.utils.feathertypes import Tuple
from feathersdk.logging import info, debug, warning
from feathersdk.utils.system import register_reset_system_function


_FILE_LOCK_MODE = 0o666
"""File mode for file lock. Need to explicitly set global r/w in case we're running as root, and non-root is checking"""

__LOCK_ACQUIRED = False

# Makes sure that if you fork this process, the lock is reset
def __reset_system_instance_lock(forked: bool) -> None:
    global __LOCK_ACQUIRED
    __LOCK_ACQUIRED = False
register_reset_system_function(__reset_system_instance_lock)


class InstanceLockError(Exception):
    """Base class for all instance lock errors."""
    pass


def _get_lock_and_pid_paths() -> Tuple[Path, Path]:
    """Get the lock and pid paths, makes directories as needed"""
    lock_path, pid_path = get_lock_file_path(), get_pid_file_path()
    lock_path.parent.mkdir(parents=True, exist_ok=True)
    
    # Make sure lock directory is writable by all. We have to use os.chmod() instead of mkdir(mode=0o777) because the
    # kernel applies the umask at creation time which can prevent setting 0o777.
    with suppress(OSError):
        os.chmod(lock_path.parent, 0o777)

    return lock_path, pid_path


def get_robot_instance_lock(
    override_lock: bool = False, 
    strict: bool = True, 
    timeout: float = 1.0,
    sigterm_timeout: float = 2.0,
) -> None:
    """Get the lock for the robot instance.

    Ensures that only one instance of the robot is running at a time. Does this by creating a file lock in the
    /feathersys/user_config directory. Lock file is named ".robot_instance.lock", and obtaining the lock allows a
    process to interact with the PID_FILE_PATH file which contains the PID of the running instance.

    If the pid file exists but the process is not running, the pid file will be removed and we will write our own PID
    to it. If the process is still running, we will raise an error (unless override_lock is True, in which case we will 
    kill the previous instance then write our own PID to the pid file).

    NOTE: You will require correct permissions to kill the previous instance. Either sudo, or the current user must
    have permissions to kill the previous instance.

    Args:
        override_lock: If True, will override the lock, killing the previous instance and allowing a new one to run. If
            False, will raise an error if the previous instance is still running.
        strict: If True, will raise an error if we attempt to acquire the lock while we already have it. Otherwise,
            doing so would succeed quietly.
        timeout: The timeout in seconds to wait for the file lock to be acquired.
        sigterm_timeout: The timeout in seconds to wait for the previous instance to exit after sending a SIGTERM.
    """
    lock_path, pid_path = _get_lock_and_pid_paths()
    
    global __LOCK_ACQUIRED
    if __LOCK_ACQUIRED:
        if strict:
            raise InstanceLockError("We already have the instance lock")
        else:
            debug("Attempted to acquire instance lock that we already have. Returning early")
            return

    # In case we ever decide to change what we write to the PID file, this is a helper function to do so
    def _write_pid_file() -> None:
        global __LOCK_ACQUIRED
        with open(pid_path, 'w') as f:
            f.write(str(os.getpid()))
        __LOCK_ACQUIRED = True
        info("Successfully acquired robot instance lock")

    # Attempt to gain the lock by creating the lock file with current PID
    try:
        with FileLock(lock_path, timeout=timeout, mode=_FILE_LOCK_MODE):
            if not pid_path.exists():
                debug(f"No PID file {pid_path} found, writing our own PID")
                _write_pid_file()
                return
            
            # Otherwise, read the PID to see if that process is still running
            pid = _parse_pid_from_pid_file()
            
            # If the process is not running, remove the PID file and replace it with our own. Doesn't need special perms
            if not _is_process_running(pid):
                pid_path.unlink()
                debug(f"Removed PID file {pid_path} because previous instance {pid} is not running")
                _write_pid_file()
                return
            
            # If the process is us, raise an error
            if pid == os.getpid():
                if strict:
                    raise InstanceLockError("We already have the instance lock")
                __LOCK_ACQUIRED = True
                warning("somehow __LOCK_ACQUIRED was false but we own the lock!")
                return
            
            # Check if we have permissions to kill the previous instance
            try:
                os.kill(pid, 0)
                can_kill = True
            except (OSError, PermissionError):
                can_kill = False
            
            # The process is still running. If override_lock is False, raise an error
            if not override_lock:
                cannot_kill_msg = "" if can_kill else "\nNOTE: This process wouldn't have had permissions to kill " \
                    "the previous instance. You'd have to either kill it manually or run this process as sudo."
                msg = f"Another instance of the robot is already running. Use override_lock=True to override the " \
                      f"lock and kill the previous instance, or run `sudo kill -9 {pid}` to kill the " \
                      f"previous instance. Override lock was \"{override_lock}\".{cannot_kill_msg}"
                raise InstanceLockError(msg)
            
            # If we can't kill the previous instance, raise an error
            if not can_kill:
                raise InstanceLockError(f"No permissions to kill the previous instance {pid}")
            
            # We can kill the previous instance. Attempt to send a SIGTERM
            os.kill(pid, signal.SIGTERM)
            debug(f"Sent SIGTERM to previous instance {pid}, waiting up to {sigterm_timeout} seconds to exit")

            init_time = currtime()
            while timediff(init_time) < sigterm_timeout:
                if not _is_process_running(pid):
                    debug(f"Previous instance {pid} has exited")
                    break
                time.sleep(0.01)
            else:
                # Sigterm timed out, send SIGKILL
                debug(f"Previous instance {pid} did not exit within {sigterm_timeout} seconds, sending SIGKILL")
                os.kill(pid, signal.SIGKILL)
                # Wait a bit for the process to become a zombie, then check
                time.sleep(0.1)
            
            # Make sure previous instance is actually dead (not just a zombie)
            if _is_process_running(pid):
                # Process is still running (not a zombie), which shouldn't happen after SIGKILL
                raise RuntimeError(f"Previous instance {pid} is somehow still alive after sigkill")
            else:
                debug(f"Previous instance {pid} has been terminated")
            
            # Write our own PID to the pid file
            _write_pid_file()
    
    except _FLTimeoutError:
        raise InstanceLockError(f"Failed to acquire file lock at: `{lock_path}`")


def release_robot_instance_lock(allow_no_lock: bool = False, timeout: float = 1.0) -> None:
    """Release the robot instance lock

    Args:
        allow_no_lock: If True, will not raise an error if we don't have the lock.
        timeout: The timeout in seconds to wait for the file lock to be acquired.
    """
    global __LOCK_ACQUIRED
    if not __LOCK_ACQUIRED:
        if allow_no_lock:
            return
        raise InstanceLockError("We do not have the instance lock")

    lock_path, pid_path = _get_lock_and_pid_paths()
    
    with FileLock(lock_path, timeout=timeout, mode=_FILE_LOCK_MODE):
        # Make sure we have the lock
        if not pid_path.exists() or _parse_pid_from_pid_file() != os.getpid():
            raise InstanceLockError("We do not have the instance lock")
        
        # We have it, remove the PID file
        pid_path.unlink()
        __LOCK_ACQUIRED = False
        info("Successfully released robot instance lock")


def is_robot_instance_locked() -> bool:
    """Check if the robot instance lock is held by the current process"""
    return __LOCK_ACQUIRED


def _is_process_running(pid: int) -> bool:
    """Check if a process is actually running (not a zombie)."""
    if not psutil.pid_exists(pid):
        return False
    
    try:
        # Check if process is a zombie - zombies are considered "dead" for our purposes
        if psutil.Process(pid).status() == psutil.STATUS_ZOMBIE:
            return False
        return True
    except psutil.NoSuchProcess:  # Process doesn't exist, shouldn't ever happen since we check pid_exists first
        return False
    except psutil.AccessDenied:  # Can't access process info, but it exists - assume it's running
        return True


def _parse_pid_from_pid_file() -> int:
    """Get the PID of the running robot instance. Assumes file exists and we have the file lock"""
    with open(get_pid_file_path(), 'r') as f:
        file_str = f.read()
    try:
        return int(file_str.strip())
    except ValueError as exc:
        raise InstanceLockError(f"Failed to parse PID from PID file: {get_pid_file_path()}") from exc


def check_still_own_lock() -> bool:
    """Check if the current process still owns the lock"""
    try:
        return __LOCK_ACQUIRED and _parse_pid_from_pid_file() == os.getpid()
    except Exception:
        return False
