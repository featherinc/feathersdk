import os
import contextlib
import threading
import subprocess
import multiprocessing as mp
import signal
import getpass
from queue import Empty as MpQueueEmptyError
from multiprocessing import Queue as MpQueue
from threading import Event as ThreadEvent
from multiprocessing.synchronize import Event as MpEvent
from multiprocessing.context import BaseContext
from multiprocessing import get_context as MpContext

from .time import exponential_timeout, currtime, s2ns
from feathersdk.configs import PyDFrozenBaseModel
from .feathertypes import *
from .exceptions import make_exception_pickleable, try_log_exc, suppress, format_exc
from .base_classes import Steppable, Abortable


_ABORT_ALL_TERMINATE_TIMEOUT: float = 5.0
"""The timeout in seconds to wait for all executables to terminate when aborting all."""

_ABORT_ALL_KILL_TIMEOUT: float = 2.0
"""The timeout in seconds to wait for all executables to kill when aborting all."""


def set_abort_all_timeouts(terminate_timeout: float, kill_timeout: float) -> None:
    """Set the timeout in seconds to wait for all executables to terminate and kill when aborting all."""
    global _ABORT_ALL_TERMINATE_TIMEOUT, _ABORT_ALL_KILL_TIMEOUT
    _ABORT_ALL_TERMINATE_TIMEOUT = terminate_timeout
    _ABORT_ALL_KILL_TIMEOUT = kill_timeout


__RESET_SYSTEM_FUNCTIONS: list[Callable[[bool], None]] = []

def register_reset_system_function(func: Callable[[bool], None]) -> None:
    """Register a function to be called when trying to fully reset the system, such as after a fork/spawn. Callbacks 
       will be called in insertion order."""
    if func not in __RESET_SYSTEM_FUNCTIONS:
        __RESET_SYSTEM_FUNCTIONS.append(func)

def _reset_system(forked: bool) -> None:
    """Function to be called when trying to fully reset the system, such as after a fork/spawn."""
    for func in __RESET_SYSTEM_FUNCTIONS:
        func(forked)

def __reset_on_fork() -> None:
    _reset_system(forked=True)

def __before_fork_warnings() -> None:
    """Warnings to be called before a fork in child process."""
    from feathersdk.logging import warning
    msg = "Forking is not supported in FeatherThreads. You should use `spawn` instead. There may be deadlocks!"
    warning(msg)


os.register_at_fork(before=__before_fork_warnings, after_in_child=__reset_on_fork)


@make_exception_pickleable
class FeatherThreadLockTimeoutError(Exception):
    """Raised when a thread lock times out."""
    def __init__(self, lock_name: str, timeout: float):
        self.lock_name = lock_name
        self.timeout = timeout
        super().__init__(f"Failed to acquire lock \"{lock_name}\" within {timeout} seconds")


class FeatherThreadLock:
    """Custom Reentrant Lock. 
    
    Can only be used as a context manager, or as a function decorator using `@self.with_lock`. Can be called multiple
    times in a row, but must be released the same number of times before the lock is released. Will raise an error if
    we were unable to acquire the lock within the timeout.
    
    Parameters
    ----------
    name: ``str``
        The name of the lock.
    timeout: ``float``
        The timeout in seconds to wait for the lock to be acquired.
    """
    def __init__(self, name: str, timeout: float = 2.0):
        self._lock = threading.RLock()
        self.name = name
        self.timeout = timeout
    
    def __enter__(self) -> Self:
        if not self._lock.acquire(blocking=True, timeout=self.timeout):
            raise FeatherThreadLockTimeoutError(self.name, self.timeout)
        return self
    
    def __exit__(self, *args: Any, **kwargs: Any) -> bool:
        self._lock.release()
        return False  # Don't suppress exceptions
    
    def __getstate__(self) -> dict[str, Any]:
        return {
            "name": self.name,
            "timeout": self.timeout,
        }
    
    def __setstate__(self, state: dict[str, Any]) -> None:
        self._lock = threading.RLock()
        self.name = state["name"]
        self.timeout = state["timeout"]
    
    def with_lock(self, func: Callable[P, R]) -> Callable[P, R]:
        """Decorator to run a function with the lock."""
        def wrapper(*args: P.args, **kwargs: P.kwargs) -> R:
            with self:
                return func(*args, **kwargs)
        return wrapper


class FeatherThreadEvent(ThreadEvent):
    """Custom threading.Event, mainly for pickling."""
    def __getstate__(self) -> dict[str, Any]:
        return {"_event_is_set": self.is_set()}
    
    def __setstate__(self, state: dict[str, Any]) -> None:
        self.__init__()
        if state["_event_is_set"]:
            self.set()


_EXISTING_EXECUTABLES: dict[str, '_FeatherExecutable'] = {}
_EXISTING_EXECUTABLES_LOCK: FeatherThreadLock = FeatherThreadLock("_EXISTING_EXECUTABLES")
_EXECUTABLES_ABORT: bool = False

_NO_RESULT: SentinelType = SENTINEL
"""Sentinel value to indicate that the target function has not yet returned a value."""

_DEFAULT_EXEC_TIMEOUT_SECONDS: float = 10.0
"""The default timeout in seconds to wait for an executable to complete when calling `wait()`."""


TExecutable = TypeVar('TExecutable')
"""Type variable for the actual running executable object."""

_DISABLE_EXECUTABLE_START: bool = False
"""Whether to disable the start of executables. This is useful when initializing client robots that start threads."""


@contextlib.contextmanager
def disable_executable_start() -> Generator[None, None, None]:
    """Context manager to disable start of executables. Useful when initializing client robots that start threads."""
    global _DISABLE_EXECUTABLE_START
    _DISABLE_EXECUTABLE_START = True
    yield
    _DISABLE_EXECUTABLE_START = False


@make_exception_pickleable
class FeatherExecutableError(Exception):
    """Raised when an executable object raises an error."""
    def __init__(self, *, err_msg: str = ""):
        super().__init__(err_msg)


class _FeatherExecutable(Abortable, Generic[TExecutable, R]):
    """Base class for all executable objects.

    Parameters
    ----------
    name: ``Union[str, None]``
        The name of the executable. If None, a unique name will be generated. Only one exectuable can have a given name
        at a time.
    writable: ``bool``
        Whether the executable can have data written to it. If False, any calls to `send_data()` will raise an error.
    on_abort: ``Optional[Callable[[], Any]]``
        Optional function to call in child process/thread when the executable is aborted.
    log_error: ``bool``
        Whether to log an error that was raised by the executable. By default, errors are logged.
    """

    @_EXISTING_EXECUTABLES_LOCK.with_lock
    def __init__(
        self, 
        name: Union[str, None], 
        writable: bool = False, 
        on_abort: Optional[Callable[[], Any]] = None,
        log_error: bool = True,
    ) -> None:
        if _EXECUTABLES_ABORT:
            raise RuntimeError(f"Cannot create a `{self.__class__.__name__}` after the executables have been aborted")
        
        super().__init__()
        
        self.name = f"{self.__class__.__name__}-{int(s2ns(currtime()))}" if name is None else name
        
        self._started: bool = False
        self._result: Union[R, SentinelType] = _NO_RESULT
        self._on_abort = on_abort
        self._start_time: Optional[float] = None
        self._writable = writable
        self._terminated = FeatherThreadEvent()
        self._killed = False
        self._executable: Optional[TExecutable] = None
        self._error: Optional[str] = None
        self._pid: Optional[int] = None
        self._pgid: Optional[int] = None
        self._thread_id: Optional[int] = None
        self._log_error = log_error

    def __getstate__(self) -> dict[str, Any]:
        return {k: v for k, v in self.__dict__.copy().items() if k != "_executable"}

    def __setstate__(self, state: dict[str, Any]) -> None:
        for k, v in state.items():
            setattr(self, k, v)
        self._executable = None
    
    def start(self) -> Self:
        """Start the executable. Can only be called once per executable object. Returns self."""
        if _DISABLE_EXECUTABLE_START:
            return self
        if _EXECUTABLES_ABORT:
            raise RuntimeError(f"Cannot start a `{self.__class__.__name__}` after the executables have been aborted")
        if self._terminated.is_set():
            raise RuntimeError(f"Cannot start a `{self.__class__.__name__}` that has been terminated")
        if self._killed:
            raise RuntimeError(f"Cannot start a `{self.__class__.__name__}` that has been killed")
        if self._started:
            raise RuntimeError(f"Cannot start a `{self.__class__.__name__}` that has already been started")
        
        # Make sure this executable hasn't been started already
        if self.name in _EXISTING_EXECUTABLES:
            raise ValueError(f"{self.__class__.__name__} name \"{self.name}\" already running")
        
        self._started = True
        _EXISTING_EXECUTABLES[self.name] = self

        self._executable = self._start_impl()
        self._pid, self._thread_id = self._get_ids_impl()
        self._pgid = os.getpgid(self._pid)
        self._start_time = currtime()
        return self

    @abstractmethod
    def _start_impl(self) -> TExecutable:
        """Impl to only start and return the executable object. Everything else handled by `start()`."""
        ...
    
    def _set_error(self, err: str) -> None:
        """Set the error that was raised by the executable."""
        self._error = err
        if self._log_error:
            from feathersdk.logging.log import error
            error(f"Executable \"{self.name}\" raised an error: \n{err}")
    
    @abstractmethod
    def _get_ids_impl(self) -> Tuple[int, Optional[int]]:
        """Impl to only get the pid/thread_id of the executable."""
        ...
    
    def get_pid(self) -> int:
        """Get the pid of the executable."""
        if not self.is_started():
            raise RuntimeError("Executable has not been started")
        return self._pid
    
    def get_pgid(self) -> int:
        """Get the pgid of the executable."""
        if not self.is_started():
            raise RuntimeError("Executable has not been started")
        return self._pgid
    
    def get_thread_id(self) -> Optional[int]:
        """Get the thread id of the executable."""
        if not self.is_started():
            raise RuntimeError("Executable has not been started")
        return self._thread_id
    
    def is_started(self) -> bool:
        """Check if the executable has been started."""
        return self._started
    
    def began_execution(self) -> bool:
        """Check if the executable has begun executing.
        
        This will return True if the executable has been started, and it has been fully set up and started the main
        loop of the executable. It may take a short time after calling start() before this returns True to set up
        the executable.
        """
        return self._began_execution_impl()
    
    @abstractmethod
    def _began_execution_impl(self) -> bool:
        """Impl to only check if the executable is running. Everything else handled by `is_running()`."""
        ...
    
    def is_alive(self) -> bool:
        """Check if the executable has been started and has not ended. 
        
        It may still be running for some time after you've called terminate().
        """
        return self.is_started() and self._is_alive_impl()
    
    @abstractmethod
    def _is_alive_impl(self) -> bool:
        """Impl to only check if the executable is still running. Everything else handled by `is_alive()`."""
        ...
    
    def terminate(self, block: bool = False, timeout: float = 0.3) -> bool:
        """Attempt to peacefully terminate the executable. Does nothing if the executable has already ended.

        This will set a flag in the executable that it has been terminated, and should shut down and call the on_abort
        function gracefully. It will likely still run for some time after you've called terminate(), depending on how
        long the main loop of this executable takes to run.
        
        Args:
            block: whether to block until the executable has terminated (or timed out) before returning.
            timeout: the timeout in seconds to wait for the executable to terminate.
        
        Returns:
            bool: True if executable is dead (even if it ended before we could terminate), False otherwise.
        """
        completed = self.is_started() and not self.is_alive()
        if not self._terminated.is_set() and not self._killed and not completed:
            self._terminated.set()  # Must be set before calling _terminate_impl()
            if self.is_alive():
                self._terminate_impl()
        
        if self.is_alive() and block:
            with suppress(TimeoutError):
                exponential_timeout(timeout=timeout, await_false=self.is_alive)
        
        self._check_remove_from_existing()
        return not self.is_alive()

    def is_terminated(self) -> bool:
        """Check if the executable has been terminated."""
        return self._terminated.is_set()
    
    @abstractmethod
    def _terminate_impl(self) -> None:
        """Impl to only call terminate() on executable. Everything else handled by `terminate()`."""
        ...
    
    def kill(self) -> None:
        """Forcefully kill the executable. Does nothing if the executable has already ended."""
        completed = self.is_started() and not self.is_alive()
        if not self._killed and not completed:
            self._killed = True  # Must be set before calling _kill_impl()
            if self.is_alive():
                self._kill_impl()
        
        with suppress(TimeoutError):
            exponential_timeout(timeout=0.3, await_false=self.is_alive)
        self._check_remove_from_existing()
    
    def is_killed(self) -> bool:
        """Check if the executable has been killed."""
        return self._killed
    
    @abstractmethod
    def _kill_impl(self) -> None:
        """Impl to only call kill() on executable. Everything else handled by `kill()`."""
        ...
    
    def _abort_impl(self) -> None:
        """Handle abort logic for the process."""
        self.terminate(block=True)
        self.kill()
    
    def result_ready(self) -> bool:
        """Check if the executable result is ready."""
        self._check_remove_from_existing()
        return self.is_started() and not self._terminated.is_set() and not self._killed and not self.is_alive()
    
    def get_result(self, default: Union[R, SentinelType] = SENTINEL) -> R:
        """Get the result of the executable."""
        if not self.is_started():
            raise RuntimeError("Executable has not been started")
        if self._terminated.is_set() or self._killed:
            raise RuntimeError("Executable has been terminated or killed")
        
        if self.raised_error():
            self.reraise_error()
        
        if not self.result_ready():
            if default is not SENTINEL:
                return default
            raise RuntimeError("Result is not ready")
        
        if self._result is _NO_RESULT:
            self._result = self._get_result_impl()
            if self._result is _NO_RESULT:
                raise ValueError(f"{self.__class__.__name__}._get_result_impl() \"{self.name}\" returned _NO_RESULT")
        
        return self._result
    
    @abstractmethod
    def _get_result_impl(self) -> R:
        """Impl to only pull the finished result from the executable. Everything else handled by `get_result()`."""
        ...
    
    def raised_error(self) -> bool:
        """Check if the executable raised an error."""
        self._check_remove_from_existing()
        return self._error is not None
    
    def get_error(self) -> str:
        """Get the error that was raised by the executable."""
        if self._error is None:
            raise RuntimeError("No error was raised by the executable")
        return self._error
    
    def reraise_error(self, allow_no_error: bool = False) -> None:
        """Reraise the error that was raised by the executable.

        Args:
            allow_no_error: By default, if you call this function and there is no error, it will raise a RuntimeError.
                If you set this to True, it will not raise an error in this case.
        
        Raises:
            RuntimeError: If no error was raised by the executable.
            FeatherExecutableError: If an error was raised by the executable. Contains the error traceback.
        """
        if not self.raised_error():
            if allow_no_error:
                return
            raise RuntimeError("No error was raised by the executable")
        self._check_remove_from_existing()
        raise FeatherExecutableError(err_msg=self._error)
    
    def wait(self, timeout: Optional[float] = None) -> Self:
        """Wait for the executable to complete. Returns Self, which you can chain get_result() to get the result.

        Will wait until a max of `timeout` seconds then raise a TimeoutError if the executable does not complete within 
        the timeout.

        Args:
            timeout: The timeout in seconds to wait for the executable to complete. If None, will wait indefinitely.
        
        Raises:
            TimeoutError: If the executable does not complete within the timeout.
            RuntimeError: If the executable has not been started, or has been terminated or killed.
        
        Returns:
            Self: The executable object.
        """
        if not self.is_started():
            raise RuntimeError("Process has not been started")
        if self._terminated.is_set() or self._killed:
            raise RuntimeError("Executable has been terminated or killed")
        
        with suppress(TimeoutError):
            self._wait_impl(timeout=timeout)
            if not self.is_alive():
                return self
        
        raise TimeoutError(f"Executable \"{self.name}\" timed out. {timeout=:.3f} seconds")
    
    @abstractmethod
    def _wait_impl(self, timeout: float) -> None:
        """Impl to only wait the given timeout for executable to complete, and return peacefully if it doesn't complete.
           Everything else handled by `wait()`."""
        ...
    
    def send_data(self, data: Optional[bytes], close: bool = False) -> None:
        """Send data to the executable. Only valid if `writable` is True.
        
        Args:
            data: the data to send to the executable, or None to not send any data (in case you want to just close).
            close: whether to close the stdin of the executable after sending the data.
        """
        if not self.is_started():
            raise RuntimeError("Executable has not been started")
        if not self._writable:
            raise RuntimeError("Executable is not writable")
        self._send_data_impl(data, close=close)
        if close:
            self._writable = False

    @abstractmethod
    def _send_data_impl(self, data: Optional[bytes], close: bool = False) -> None:
        """Impl to only send data to the assumed writable executable. Everything else handled by `send_data()`."""
        ...
    
    def _check_remove_from_existing(self) -> None:
        """Check if the executable is still alive and remove it from the existing executables if it is not."""
        if not self.is_started() and not self._terminated.is_set() and not self._killed:
            return
        if not self.is_alive():
            self._writable = False
            if self.name in _EXISTING_EXECUTABLES:
                _EXISTING_EXECUTABLES.pop(self.name)
    
    @classmethod
    @_EXISTING_EXECUTABLES_LOCK.with_lock
    def abort_all_and_join(cls, _only_cont: Optional[str] = None) -> None:
        """Abort all existing threads and join them. First terminates, then waits, then kills any remaining.

        Must be called from the main thread only.

        Args:
            _only_cont: ONLY FOR TESTING!! Optional string to filter the executables to abort. Only executables with 
                names containing this string will be aborted. We still set _EXECUTABLES_ABORT to True when using 
                `_only_cont`. You can call this function multiple times to abort more executables.
        """
        if threading.current_thread() is not threading.main_thread():
            raise RuntimeError(
                f"{cls.__name__}.abort_all_and_join() must be called from the main thread "
                f"(current thread: {threading.current_thread().name!r})."
            )

        global _EXECUTABLES_ABORT
        _EXECUTABLES_ABORT = True

        _excs = lambda: [e for e in _EXISTING_EXECUTABLES.values() if _only_cont is None or _only_cont in e.name]

        for executable in _excs():
            with try_log_exc(f"Error aborting executable \"{executable.name}\""):
                if executable.is_started():
                    executable.terminate(block=False)
        
        def _ensure_dead() -> bool:  # Returns True/False normally, None if there was an error (still falsy)
            with try_log_exc(f"Error checking if executables are alive"):
                return all(not executable.is_alive() for executable in _excs())
        
        with suppress(TimeoutError):
            exponential_timeout(timeout=_ABORT_ALL_TERMINATE_TIMEOUT, await_true=_ensure_dead)
            return
        
        for executable in _excs():
            with try_log_exc(f"Error killing executable \"{executable.name}\""):
                if not isinstance(executable, FeatherThread):  # Threads can't be killed
                    executable.kill()
        
        with suppress(TimeoutError):
            exponential_timeout(timeout=_ABORT_ALL_KILL_TIMEOUT, await_true=_ensure_dead)
            return
        
        # Check if there are any remaining executables, and raise an error with info about them if so.
        remaining = [executable for executable in _excs() if executable.is_alive()]
        rem_names = [executable.name for executable in remaining]
        if len(remaining) > 0:
            err_str = []
            for executable in remaining:
                if executable.raised_error():
                    err_str.append(f"{executable.name}: {executable._error}")
            err_str = "\n\t".join(err_str)
            raise RuntimeError(f"Failed aborting remaining executables, remaining: {rem_names}. \n\tErrors: {err_str}")
    
    def __str__(self) -> str:
        return f"{self.__class__.__name__}[{self.name}]"
    
    def __repr__(self) -> str:
        return self.__str__()


class FeatherThread(_FeatherExecutable[threading.Thread, R], Steppable, Generic[R]):
    """A custom steppable thread class.
    
    Parameters
    ----------
    step_target: ``Callable[..., None]``
        The target function to run once every step of the thread. This function will be called continuously until the
        thread is aborted, or a StopIteration is raised within the function.
    args: ``tuple``
        The arguments to pass to the target function.
    kwargs: ``Optional[dict]``
        The keyword arguments to pass to the target function.
    run_once: ``bool``
        Whether to run the target function only once. If True, the thread will run the target function only once and 
        then exit. If False, the thread will run the target function continuously until the thread is aborted, or a 
        StopIteration is raised within the function.
    daemon: ``bool``
        Whether the thread is a daemon thread. By default, threads are daemon threads. Daemon threads will be stopped
        when the main program exits, and will not block the program from exiting.
    name: ``Union[str, None]``
        The name of the executable. If None, a unique name will be generated. Only one exectuable can have a given name
        at a time.
    on_abort: ``Optional[Callable[[], Any]]``
        Optional function to call in child process/thread when the executable is aborted.
    log_error: ``bool``
        Whether to log an error that was raised by the executable. By default, errors are logged.
    operating_frequency: ``float``
        The frequency at which the thread should be stepped.
    sleep_between_steps: ``Optional[bool]``
        Whether to sleep between steps to maintain the operating frequency. If not passed, whether to sleep is 
        determined by how fast the `operating_frequency` is (a large frequency will mean no sleep). NOTE: process is 
        notified on termination, it will be immediately terminated, no matter the operating frequency, even if 
        `sleep_between_steps` is True.
    """

    def __init__(
        self, 
        step_target: Callable[..., None], 
        args: Tuple[Any, ...] = (), 
        kwargs: Optional[Dict[str, Any]] = None,
        run_once: bool = False,
        daemon: bool = True,
        *,
        name: Union[str, None] = None,
        on_abort: Optional[Callable[[], Any]] = None,
        log_error: bool = True,
        operating_frequency: float = 1000.0,
        sleep_between_steps: Optional[bool] = None,
    ) -> None:

        self._step_target = step_target
        self._args = args
        self._kwargs = kwargs if kwargs is not None else {}
        self._run_once = run_once
        self._daemon = daemon
        self._began_execution = False

        Steppable.__init__(self, operating_frequency=operating_frequency, sleep_between_steps=sleep_between_steps)
        _FeatherExecutable.__init__(self, name=name, writable=False, on_abort=on_abort, log_error=log_error)
    
    def _step_impl(self) -> None:
        """Run the step target function and save the result. If run_once is True, raise StopIteration to exit."""
        self._began_execution = True
        self._result = self._step_target(*self._args, **self._kwargs)
        if self._run_once:
            raise StopIteration
    
    def _sleep(self, duration: float) -> None:
        """Overriding Steppable._sleep to use threading.Event.wait() instead of time.sleep()."""
        self._terminated.wait(timeout=duration)
    
    def _thread_target(self) -> None:
        """Target function for the thread."""
        with try_log_exc(f"Error in thread \"{self.name}\""):
            while True:
                if self._terminated.is_set():
                    if self._on_abort is not None:
                        self._on_abort()
                    break

                try:
                    self.step()
                except StopIteration:
                    break
                except Exception:
                    self._set_error(format_exc())
                    raise
    
    def _start_impl(self) -> threading.Thread:
        """Only need to start the thread and return it."""
        thread = threading.Thread(target=self._thread_target, daemon=self._daemon, name=self.name)
        thread.start()
        return thread
    
    def _began_execution_impl(self) -> bool:
        """Check if the thread is running."""
        return self._began_execution
    
    def _get_ids_impl(self) -> Tuple[int, int]:
        """Only need to return the pid/thread_id of the thread."""
        return os.getpid(), self._executable.ident
    
    def _is_alive_impl(self) -> bool:
        """Only need to check if the thread is still alive."""
        return self._executable.is_alive()
    
    def _terminate_impl(self) -> None:
        """Don't need to do anything."""
        pass
    
    def _kill_impl(self) -> None:
        """We can't kill a thread, so just raise an error."""
        raise RuntimeError("Cannot kill a python thread")
    
    def _get_result_impl(self) -> R:
        """Only need to return the result of the thread."""
        return self._result
    
    def _wait_impl(self, timeout: float) -> None:
        """Only need to join the thread."""
        self._executable.join(timeout=timeout)
    
    def is_current_thread(self) -> bool:
        """Check if the current thread is the one running within this executable."""
        return self._executable is not None and self._executable.ident is not None and \
            threading.current_thread().ident == self._executable.ident
    
    def _send_data_impl(self, data: Optional[bytes], close: bool = False) -> None:
        """Not Implemented"""
        raise NotImplementedError("Haven't implemented sending data to a python thread yet: you can do it yourself.")


class CompletedShellProcess(PyDFrozenBaseModel):
    """A class to represent a completed shell process."""
    command: str
    """The command that was run."""
    returncode: int
    """The return code of the process."""
    stdout: bytes
    """The stdout of the process."""
    stderr: bytes
    """The stderr of the process."""

    def assert_success(self) -> Self:
        """Assert the process completed successfully (returned exit code 0). Raises ValueError if not. Returns self."""
        if self.returncode != 0:
            raise ValueError(f"Process \"{self.command}\" exited with non-zero exit code {self.returncode}. " \
                             f"\n\tstdout: {self.stdout[:1000]}\n\tstderr: {self.stderr[:1000]}")
        return self


class FeatherShellProcess(_FeatherExecutable[subprocess.Popen, CompletedShellProcess]):
    """A class to run a shell command in a subprocess.

    On system abort, all existing shell processes will be terminated.

    NOTE: calling `terminate()` on a shell process will send a SIGINT signal to the process.

    ``wait()`` uses ``Popen.communicate()`` so stdout/stderr are drained while the process runs, avoiding pipe
    deadlocks when the child writes more than the OS pipe buffer (e.g. large ``gzip -dc`` output).
    
    Parameters
    ----------
    command: ``Union[str, list[str]]``
        The command to run in the subprocess. Only pass a string if you are using the shell to run the command.
    cwd: ``Optional[str]``
        The working directory to run the command in. Leave as None to use the current working directory.
    shell: ``bool``
        Whether the command is executed directly, or run as if we are a user typing it into a shell. Executing directly
        is safer as it doesn't exectute any shell commands. But, if you want to use shell features, like piping, 
        redirection, etc., you should set this to True (but, you are now vulnerable to shell injection attacks if you
        don't properly sanitize the input).
    requires_sudo: ``bool``
        Whether the command requires sudo to run. If True, will check that we are sudo and request sudo priveliges
        if we are not.
    name: ``Union[str, None]``
        The name of the executable. If None, a unique name will be generated. Only one exectuable can have a given name
        at a time.
    writable: ``bool``
        Whether the executable can have data written to it. If False, any calls to `send_data()` will raise an error.
    """

    def __init__(
        self, 
        command: Union[str, list[str]],
        cwd: Optional[str] = None,
        shell: bool = False,
        requires_sudo: bool = False,
        *,
        name: Union[str, None] = None,
        writable: bool = True,
    ) -> None:

        self._command = command
        self._cwd = cwd
        self._shell = shell
        self._stdout, self._stderr, self._stdin = subprocess.PIPE, subprocess.PIPE, subprocess.PIPE
        self._communicated_output: Optional[Tuple[bytes, bytes]] = None
        self._requires_sudo = requires_sudo

        if isinstance(command, str) and not self._shell:
            raise ValueError("Cannot use a string command without the shell. Use a list of strings instead.")
        elif self._shell and not isinstance(command, str):
            raise ValueError("Must pass a string command when using the shell.")

        _FeatherExecutable.__init__(self, name=name, writable=writable, on_abort=None)
    
    def __getstate__(self) -> dict[str, Any]:
        """Exclude std comms"""
        state = self.__dict__.copy()
        for attr in ["_stdout", "_stderr", "_stdin"]:
            state[attr] = None
        return state
    
    def _start_impl(self) -> subprocess.Popen:
        sudo_pass = None
        cmd = self._command

        if self._requires_sudo and os.geteuid() != 0:
            sudo_pass = getpass.getpass("Enter sudo password: ")
            cmd = ("sudo -S" + cmd) if isinstance(cmd, str) else (["sudo", "-S"] + cmd)
        
        # We start_new_session since we need to create a new process group that we can use to kill all processes within
        ret = subprocess.Popen(self._command, stdout=self._stdout, stderr=self._stderr, stdin=self._stdin, 
                               cwd=self._cwd, shell=self._shell, text=False, start_new_session=True)
        
        if sudo_pass is not None:
            ret.stdin.write((sudo_pass + "\n").encode("utf-8"))
            ret.stdin.flush()
        return ret
    
    def _get_ids_impl(self) -> Tuple[int, Optional[int]]:
        """Only need to return the pid/thread_id of the thread. Don't know the thread id for a shell process."""
        return self._executable.pid, None
    
    def _began_execution_impl(self) -> bool:
        """Check if the process has begun executing."""
        return self.is_started()  # For now, assume the process has begun executing immediately after starting
    
    def _is_alive_impl(self) -> bool:
        """Only need to check if the process is still running."""
        return self._executable.poll() is None
    
    def _terminate_impl(self) -> None:
        """Only need to call terminate() on process."""
        self._executable.send_signal(signal.SIGINT)
    
    def _kill_impl(self) -> None:
        """Only need to call kill() on process. Doing a normal self._executable.kill() doesn't work because it only 
           kills the main shell process if shell=True, and the children running processes can be reparented to root."""
        os.killpg(os.getpgid(self._executable.pid), signal.SIGKILL)
    
    def _abort_impl(self) -> None:
        """Call parent abort after closing the process's stdin."""
        self._executable.stdin.close()
        super()._abort_impl()
    
    def _result_ready_impl(self) -> bool:
        """Check if the process result is ready."""
        return self._executable.poll() is not None
    
    def _get_result_impl(self) -> CompletedShellProcess:
        """Only need to read the stdout, stderr, and return code of the process."""
        if self._communicated_output is not None:
            stdout, stderr = self._communicated_output
        else:
            stdout = self._executable.stdout.read() if self._executable.stdout is not None else b""
            stderr = self._executable.stderr.read() if self._executable.stderr is not None else b""
        
        return CompletedShellProcess(
            command=self._command if isinstance(self._command, str) else " ".join(self._command), 
            returncode=self._executable.returncode, 
            stdout=stdout, 
            stderr=stderr,
        )
    
    def _wait_impl(self, timeout: Optional[float]) -> None:
        """Drain stdout/stderr via communicate() so the child cannot block on a full pipe while we only wait()."""
        try:
            out, err = self._executable.communicate(timeout=timeout)
            self._communicated_output = (out if out is not None else b"", err if err is not None else b"")
        except subprocess.TimeoutExpired:
            pass
    
    def _send_data_impl(self, data: Optional[bytes], close: bool = False) -> None:
        """Send data to the process's stdin."""
        if data is not None:
            self._executable.stdin.write(data)
            self._executable.stdin.flush()
        if close:
            #self._executable.stdin.close()  # Not closing stdin right now since it messes up communicate()
            pass


class _FeatherSubProcessCommunication(Generic[R]):
    """A class to manage the queues for the feather subprocess."""
    result: MpQueue
    """The queue to send the result of the subprocess to."""
    error: MpQueue
    """The queue to send the error of the subprocess to."""
    terminate: MpEvent
    """The event to signal to the subprocess to terminate."""
    began_execution: MpEvent
    """The event to signal to the main process that the subprocess is running."""
    tx: MpQueue
    """TODO: The queue to send data to the subprocess's stdin."""
    rx: MpQueue
    """TODO: The queue to receive data from the subprocess's stdout."""

    def __init__(self, ctx: BaseContext) -> None:
        self.result = ctx.Queue(maxsize=100)
        self.error = ctx.Queue(maxsize=100)
        self.terminate = ctx.Event()
        self.began_execution = ctx.Event()
        self.tx = ctx.Queue(maxsize=100)
        self.rx = ctx.Queue(maxsize=100)


def _clear_queue(q: MpQueue) -> MpQueue:
    """Drain all pending items from a multiprocessing queue.

    Do not use ``Queue.empty()`` here: it is unreliable across processes and can leave a full ``maxsize=1`` queue
    appearing empty in the child, so a following ``put()`` blocks forever in ``_sem.acquire``.
    """
    while True:
        try:
            q.get_nowait()
        except MpQueueEmptyError:
            break
    return q


def _feather_subprocess_func(subprocess: 'FeatherSubProcess[R]') -> None:
    """Top-level entry for `multiprocessing.Process` (must be picklable when using ``spawn``)."""
    with try_log_exc(f"Error in subprocess \"{subprocess.name}\""):
        _reset_system(forked=False)
        subprocess._comm.began_execution.set()

        while True:
            try:
                if subprocess._comm.terminate.is_set():
                    if subprocess._on_abort is not None:
                        subprocess._on_abort()
                    break

                try:
                    subprocess.step()
                except StopIteration:
                    break
                except Exception:
                    _clear_queue(subprocess._comm.error).put(format_exc())
                    break
            except KeyboardInterrupt:  # KeyboardInterrupts are sent to child processes too
                if subprocess._on_abort is not None:
                    subprocess._on_abort()
                break


class FeatherSubProcess(_FeatherExecutable[mp.Process, R], Steppable, Generic[R]):
    """A custom steppable multiprocessing process class.

    NOTE: KeyboardInterrupts are sent to child processes too. If we detect a KeyboardInterrupt, we will call the 
    `on_abort` function if it is set, and not re-raise that error.
    
    Parameters
    ----------
    step_target: ``Callable[..., None]``
        The target function to run once every step of the process. This function will be called continuously until the
        process is aborted, or a StopIteration is raised within the function.
    args: ``tuple``
        The arguments to pass to the target function.
    kwargs: ``Optional[dict]``
        The keyword arguments to pass to the target function.
    run_once: ``bool``
        Whether to run the target function only once. If True, the process will run the target function only once and 
        then exit. If False, the process will run the target function continuously until the process is aborted, or a 
        StopIteration is raised within the function.
    start_method: ``Literal['spawn']``
        The method to start the process. By default, the process will be started using `spawn`. A spawned process will
        create an entirely new process from scratch, while a forked process will create a direct copy of the current
        process's memory. 
        
        NOTE: we currently don't support `fork` since it leads to too many bugs and issues with so many threads.
    daemon: ``bool``
        Whether the process is a daemon process. By default, processes are daemon processes. Daemon processes will be 
        stopped when the main program exits, and will not block the program from exiting.
    name: ``Union[str, None]``
        The name of the executable. If None, a unique name will be generated. Only one exectuable can have a given name
        at a time.
    on_abort: ``Optional[Callable[[], Any]]``
        Optional function to call in child process/thread when the executable is aborted.
    log_error: ``bool``
        Whether to log an error that was raised by the executable. By default, errors are logged.
    operating_frequency: ``float``
        The frequency at which the process should be stepped.
    sleep_between_steps: ``Optional[bool]``
        Whether to sleep between steps to maintain the operating frequency. If not passed, whether to sleep is 
        determined by how fast the `operating_frequency` is (a large frequency will mean no sleep). NOTE: process is 
        notified on termination, it will be immediately terminated, no matter the operating frequency, even if 
        `sleep_between_steps` is True.
    """

    def __init__(
        self, 
        step_target: Callable[..., None], 
        args: Tuple[Any, ...] = (), 
        kwargs: Optional[Dict[str, Any]] = None,
        run_once: bool = False,
        start_method: Literal['spawn'] = 'spawn',
        daemon: bool = True,
        *,
        name: Union[str, None] = None,
        on_abort: Optional[Callable[[], Any]] = None,
        log_error: bool = True,
        operating_frequency: float = 1000.0,
        sleep_between_steps: Optional[bool] = None,
    ) -> None:

        self._step_target = step_target
        self._args = args
        self._kwargs = kwargs if kwargs is not None else {}
        self._run_once = run_once
        self._daemon = daemon
        self._ctx = MpContext(start_method)
        self._comm = _FeatherSubProcessCommunication(self._ctx)

        Steppable.__init__(self, operating_frequency=operating_frequency, sleep_between_steps=sleep_between_steps)
        _FeatherExecutable.__init__(self, name=name, writable=False, on_abort=on_abort, log_error=log_error)
    
    def _step_impl(self) -> None:
        """Run the step target function and save the result. If run_once is True, raise StopIteration to exit."""
        _clear_queue(self._comm.result).put(self._step_target(*self._args, **self._kwargs))
        if self._run_once:
            raise StopIteration
    
    def _sleep(self, duration: float) -> None:
        """Overriding Steppable._sleep to use threading.Event.wait() instead of time.sleep()."""
        self._terminated.wait(timeout=duration)
    
    def _start_impl(self) -> mp.Process:
        """Only need to start the thread and return it."""
        proc = self._ctx.Process(target=_feather_subprocess_func, args=(self,), daemon=self._daemon)
        proc.start()
        return proc
    
    def _get_ids_impl(self) -> Tuple[int, Optional[int]]:
        """Only need to return the pid/thread_id of the process."""
        return self._executable.pid, None
    
    def _is_alive_impl(self) -> bool:
        """Check if the process is still alive. Also drain any results/errors (avoid ``Queue.empty()``; it is unreliable)."""
        with suppress(MpQueueEmptyError):
            while True:
                self._result = self._comm.result.get_nowait()
        with suppress(MpQueueEmptyError):
            while True:
                self._set_error(self._comm.error.get_nowait())
        return self._executable.is_alive()
    
    def _terminate_impl(self) -> None:
        """Only need to signal the subprocess to terminate."""
        self._comm.terminate.set()
    
    def _began_execution_impl(self) -> bool:
        """Check if the subprocess has begun executing."""
        return self._comm.began_execution.is_set()
    
    def _kill_impl(self) -> None:
        """Only need to call kill() on process."""
        self._executable.kill()
    
    def _get_result_impl(self) -> R:
        """Only need to return the result of the thread."""
        self._is_alive_impl()  # Get the result as needed
        return self._result
    
    def _wait_impl(self, timeout: float) -> None:
        """Only need to join the thread."""
        self._executable.join(timeout=timeout)
    
    def _send_data_impl(self, data: Optional[bytes], close: bool = False) -> None:
        """Not Implemented"""
        raise NotImplementedError("Haven't implemented sending data to a python subprocess yet.")


def __on_fork_featherthreads(forked: bool) -> None:
    """Clears existing threads and shell processes."""
    global _EXECUTABLES_ABORT
    _EXECUTABLES_ABORT = False
    _EXISTING_EXECUTABLES.clear()

register_reset_system_function(__on_fork_featherthreads)
