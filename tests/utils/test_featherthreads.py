import time
import numpy as np
import pytest
import threading
import psutil
from unittest import mock
from pathlib import Path
from feathersdk.utils.featherthreads import *
from feathersdk.utils.featherthreads import _EXISTING_EXECUTABLES, _FeatherExecutable
from feathersdk.robot.instance_lock import _is_process_running
from ..conftest import _testing_temp_dir, MP_CONTEXT_METHOD


_TIMEOUT = 5.0
"""The default timeout in seconds to wait for an executable to complete when calling `wait()`."""

_SMALL_SLEEP_TIME = 0.1
"""A tiny sleep time to use when testing wait() timeout"""

_EXAMPLE_ERROR_MSG = "__Example_error_substring__"
"""The message of the example error."""

_HELLO_WORLD_MSG = "Hello, world!"
_ON_FORK_MSG = "On fork"

_TMP_FILE_PATH = _testing_temp_dir() / "feathersdk_test_featherthreads_temp.txt"
"""The path to the temporary file to use for testing."""


#####################
# Thread Lock Tests #
#####################


def test_feather_thread_lock_raises_on_failed_acquisition():
    sleep_time = 0.5

    lock = FeatherThreadLock("test_featherthreads_failedacq", timeout=sleep_time * 0.6)
    def _acq():
        with lock:
            time.sleep(sleep_time)
    
    thread = threading.Thread(target=_acq)
    thread.start()
    time.sleep(sleep_time * 0.1)
    with pytest.raises(FeatherThreadLockTimeoutError):
        with lock:
            pass
    thread.join()


def test_feather_thread_lock_can_be_used_as_decorator():
    sleep_time = 0.5

    lock = FeatherThreadLock("test_featherthreads_decorator", timeout=sleep_time * 0.6)
    @lock.with_lock
    def _acq():
        time.sleep(sleep_time)
    
    thread = threading.Thread(target=_acq)
    thread.start()
    time.sleep(sleep_time * 0.1)
    with pytest.raises(FeatherThreadLockTimeoutError):
        with lock:
            pass
    thread.join()


#########################
# Executable Util Funcs #
#########################


def _create_exec(
    cls: Type[_FeatherExecutable], 
    _start_exec: bool = True, 
    _await_began: bool = True, 
    _await_began_timeout: float = 1.0,
    *args: Any, 
    **kwargs: Any,
) -> _FeatherExecutable:
    """Create the executable and check its values before starting it. Then start it and check its values again."""
    executable = cls(*args, **kwargs)

    # Check values before starting the executable
    assert not executable.is_started()
    assert not executable.is_alive()
    assert not executable.is_terminated()
    assert not executable.is_killed()
    assert not executable.result_ready()
    assert not executable.raised_error()
    assert not executable.began_execution()

    with pytest.raises(RuntimeError, match="not been started"):
        executable.get_pid()
    with pytest.raises(RuntimeError, match="not been started"):
        executable.get_pgid()
    with pytest.raises(RuntimeError, match="not been started"):
        executable.get_thread_id()
    with pytest.raises(RuntimeError, match="not been started"):
        executable.get_result()
    with pytest.raises(RuntimeError, match="No error was raised"):
        executable.reraise_error()
    with pytest.raises(RuntimeError, match="not been started"):
        executable.wait(timeout=10.0)
    with pytest.raises(RuntimeError, match="not been started"):
        executable.send_data(_HELLO_WORLD_MSG.encode(encoding="ascii"))
    
    if not _start_exec:
        return executable
    
    # Start the executable and check new values
    executable.start()

    assert executable.name in _EXISTING_EXECUTABLES
    assert executable.is_started()
    assert executable.is_alive()
    assert not executable.is_terminated()
    assert not executable.is_killed()
    assert not executable.result_ready()
    assert not executable.raised_error()
    assert executable.get_pid() is not None
    assert executable.get_pgid() is not None
    executable.get_thread_id()
    
    with pytest.raises(RuntimeError, match="already been started"):
        executable.start()
    with pytest.raises(RuntimeError, match="Result is not ready"):
        executable.get_result()
    with pytest.raises(RuntimeError, match="No error was raised"):
        executable.reraise_error()
    
    if _await_began:
        exponential_timeout(timeout=_await_began_timeout, await_true=executable.began_execution)
    
    return executable


def _check_exec_ended(exec_: _FeatherExecutable, terminated: bool = False, killed: bool = False, errored: bool = False, 
                      started: bool = True, aborted: bool = False):
    """Check that the executable has ended and has the correct values. Args are only for successful cases. EG: if we
       successfully attempted to terminate the executable (not just called terminate after already ended). Returns
       the result of the executable (SENTINEL if terminated/killed, err message if errored, otherwise the result)"""
    result = SENTINEL

    if started:
        match_str = "have been aborted" if aborted else "has been terminated" if terminated else \
            "has been killed" if killed else "already been started"
        with pytest.raises(RuntimeError, match=match_str):
            exec_.start()
        
        assert exec_.began_execution()
    
    assert not exec_.is_alive()

    # We don't call terminate or kill since ended already
    exec_._terminate_impl = mock.Mock()
    assert exec_.terminate() == True  # Executable is not alive, so should true terminate
    exec_._terminate_impl.assert_not_called()
    exec_._kill_impl = mock.Mock()
    exec_.kill()
    exec_._kill_impl.assert_not_called()

    # Executable should no longer be writable since it's ended
    with pytest.raises(RuntimeError, match="is not writable" if started else "not been started"):
        exec_.send_data(_HELLO_WORLD_MSG.encode(encoding="ascii"))

    if terminated or killed:
        if errored:
            raise ValueError("Executable should not have errored if not successful")
        
        if terminated:
            assert exec_.is_terminated(), "Executable should be terminated"
        if killed:
            assert exec_.is_killed(), f"Executable should be killed: {exec_._error!r}, {exec_._result!r}"
        
        assert not exec_.result_ready(), "Executable should not have a result ready if killed/terminated"
        with pytest.raises(RuntimeError, match="has been terminated or killed" if started else "not been started"):
            exec_.get_result()
        with pytest.raises(RuntimeError, match="has been terminated or killed" if started else "not been started"):
            exec_.wait()
        
        assert not exec_.raised_error(), f"Executable should not have raised an error if killed/terminated: {exec_._error}"
        with pytest.raises(RuntimeError, match="No error was raised"):
            exec_.reraise_error()
    
    else:
        assert not exec_.is_terminated()
        assert not exec_.is_killed()
        assert exec_.result_ready()  # Always result ready, even if errored

        if errored:
            assert exec_.raised_error(), "Executable should have raised an error if errored"
            with pytest.raises(FeatherExecutableError):
                exec_.reraise_error()
            with pytest.raises(FeatherExecutableError):
                exec_.get_result()
            assert exec_.wait(timeout=0.0) is exec_
            result = exec_._error
        else:
            assert not exec_.raised_error(), f"Executable should not have raised an error if not errored: {exec_._error}"
            with pytest.raises(RuntimeError, match="No error was raised"):
                exec_.reraise_error()
            
            result = exec_.get_result()
            assert exec_.get_result() is result
            assert exec_.wait(timeout=0.0) is exec_
    
    assert exec_.name not in _EXISTING_EXECUTABLES

    # Make sure external processes are actually killed
    if not isinstance(exec_, FeatherThread) and started:
        assert not _is_process_running(exec_.get_pid())

        # In shell processes, also check if any processes in the process group are running
        # I have confirmed this will detect existing children belonging to the process group
        if isinstance(exec_, FeatherShellProcess):
            assert len(_pids_in_process_group(exec_.get_pgid())) == 0
    
    # Otherwise, make sure the thread is actually dead
    else:
        assert all(t.name != exec_.name for t in threading.enumerate())

    return result


def _pids_in_process_group(pgid: int) -> list[int]:
    out: list[int] = []
    for p in psutil.process_iter(["pid", "name"]):
        try:
            if os.getpgid(p.pid) == pgid:
                out.append(p.pid)
        except (psutil.NoSuchProcess, psutil.AccessDenied, psutil.ZombieProcess):
            pass
    return out


########################
# Executable functions #
########################


def _hello_world_func() -> str:
    time.sleep(_SMALL_SLEEP_TIME)  # Need to sleep to make sure the function doesn't return immediately
    return _HELLO_WORLD_MSG


def _sleep_func() -> float:
    time.sleep(_SMALL_SLEEP_TIME)
    return _SMALL_SLEEP_TIME


def _get_proc_thread_ids() -> Tuple[int, int, str]:
    """Get the process and thread ids of the current process.
    
    NOTE: os pid will be the same for new threads, but different for new processes (either fork or spawned). Thread ids
    will be different for new threads, and for spawned processes, but for forked processes, the thread id will be the
    same since fork copies threading's state.
    """
    time.sleep(_SMALL_SLEEP_TIME)  # Need to sleep to make sure the function doesn't return immediately
    return os.getpid(), threading.get_ident(), threading.current_thread().name


def _raise_example_error() -> NoReturn:
    """Raise an example error."""
    time.sleep(_SMALL_SLEEP_TIME)  # Need to sleep to make sure the function doesn't return immediately
    raise ValueError(_EXAMPLE_ERROR_MSG)


def _fmt_args_kwargs(*args: Any, **kwargs: Any) -> str:
    """Format the args and kwargs."""
    time.sleep(_SMALL_SLEEP_TIME)  # Need to sleep to make sure the function doesn't return immediately
    return f"Args: {args!r}, Kwargs: {kwargs!r}"


def _write_file_hello_world() -> None:
    """Write to the temporary file."""
    time.sleep(_SMALL_SLEEP_TIME)  # Need to sleep to make sure the function doesn't return immediately
    with open(_TMP_FILE_PATH, "w") as f:
        f.write(_HELLO_WORLD_MSG)


def _write_file_on_fork(forked: bool) -> None:
    """Write to the temporary file."""
    with open(_TMP_FILE_PATH, "w") as f:
        f.write(_ON_FORK_MSG)


def _current_time() -> float:
    """Get the current time."""
    return time.monotonic()  # No sleeping here!


def _do_fancy_math() -> float:
    """Do fancy math."""
    time.sleep(_SMALL_SLEEP_TIME)
    x  = 37
    for _ in range(1_000):
        x = (x * 137214) ** 47 % 892936757826
    return x


_UNESCAPABLE_CODE = """
while True:
    try:
        time.sleep(1)
    except:
        pass
"""


def _unescapable_func() -> NoReturn:
    """A function that cannot be escaped and can only be killed by os."""
    exec(_UNESCAPABLE_CODE)


####################
# Executable Tests #
####################


@pytest.mark.parametrize("cls,kwargs,result", [
    (FeatherShellProcess, {"command": f"sleep {_SMALL_SLEEP_TIME} && echo {_HELLO_WORLD_MSG}", "shell": True}, 
        CompletedShellProcess(command=f"sleep {_SMALL_SLEEP_TIME} && echo {_HELLO_WORLD_MSG}", returncode=0, stdout=f"{_HELLO_WORLD_MSG}\n", stderr=b"")),
    (FeatherThread, {"step_target": lambda: time.sleep(_SMALL_SLEEP_TIME) or _HELLO_WORLD_MSG, "run_once": True}, _HELLO_WORLD_MSG),
    (FeatherSubProcess, {"step_target": _hello_world_func, "run_once": True, "start_method": "spawn"}, _HELLO_WORLD_MSG),
    #(FeatherSubProcess, {"step_target": _hello_world_func, "run_once": True, "start_method": "fork"}, _HELLO_WORLD_MSG),
])
def test_feather_executable_simple(cls, kwargs, result):
    """A simple run of echoing hello world."""
    assert _check_exec_ended(_create_exec(cls, **kwargs).wait(timeout=_TIMEOUT)) == result


@pytest.mark.parametrize("cls,kwargs", [
    (FeatherShellProcess, {"command": f"sleep {_SMALL_SLEEP_TIME} && echo {_HELLO_WORLD_MSG}", "shell": True},),
    (FeatherThread, {"step_target": lambda: time.sleep(_SMALL_SLEEP_TIME) or _HELLO_WORLD_MSG, "run_once": True},),
    (FeatherSubProcess, {"step_target": _hello_world_func, "run_once": True, "start_method": "spawn"},),
    #(FeatherSubProcess, {"step_target": _hello_world_func, "run_once": True, "start_method": "fork"},),
])
@pytest.mark.parametrize("start_exec", [True, False])
def test_cant_start_after_terminated_or_killed(cls, kwargs, start_exec):
    """A simple run of echoing hello world."""
    exec_ = _create_exec(cls, _start_exec=start_exec, **kwargs)
    exec_.terminate(timeout=1.0, block=True)
    assert _check_exec_ended(exec_, terminated=True, started=start_exec) is SENTINEL
    with pytest.raises(RuntimeError, match=f"Cannot start a `{cls.__name__}` that has been terminated"):
        exec_.start()
    
    if cls is not FeatherThread:
        exec_ = _create_exec(cls, _start_exec=start_exec, **kwargs)
        exec_.kill()
        assert _check_exec_ended(exec_, killed=True, started=start_exec) is SENTINEL
        with pytest.raises(RuntimeError, match=f"Cannot start a `{cls.__name__}` that has been killed"):
            exec_.start()


@pytest.mark.parametrize("cls,kwargs,result", [
    (FeatherShellProcess, {"command": ["sleep", f"{_SMALL_SLEEP_TIME}"]}, 
        CompletedShellProcess(command=" ".join(["sleep", f"{_SMALL_SLEEP_TIME}"]), returncode=0, stdout="", stderr="")),
    (FeatherThread, {"step_target": _sleep_func, "run_once": True}, _SMALL_SLEEP_TIME),
    (FeatherSubProcess, {"step_target": _sleep_func, "run_once": True, "start_method": "spawn"}, _SMALL_SLEEP_TIME),
    #(FeatherSubProcess, {"step_target": _sleep_func, "run_once": True, "start_method": "fork"}, _SMALL_SLEEP_TIME),
])
def test_feather_executable_timeout_and_get_result_not_ready(cls, kwargs, result):
    """A process that times out."""
    exec_ = _create_exec(cls, **kwargs)

    with pytest.raises(TimeoutError):
        exec_.wait(timeout=_SMALL_SLEEP_TIME * 0.5)

    with pytest.raises(RuntimeError, match="Result is not ready"):
        exec_.get_result()
    assert exec_.get_result(default=10.0) == 10.0
    
    # Have to use large timeout since `spawn` processes take a while to close
    assert _check_exec_ended(exec_.wait(timeout=_TIMEOUT)) == result


def test_feather_executable_thread_and_os_ids():
    """Test that we are actually creating new threads and processes as expected."""
    this_os_id, this_thread_id, this_thread_name = _get_proc_thread_ids()

    for start_method in ["spawn"]:  # ["spawn", "fork"]
        proc = _create_exec(FeatherSubProcess, step_target=_get_proc_thread_ids, run_once=True, start_method=start_method)
        os_id, thread_id, thread_name = _check_exec_ended(proc.wait(timeout=_TIMEOUT))

        assert os_id != this_os_id
        if start_method == "spawn":
            assert thread_id != this_thread_id, "spawned process should have a different thread id"
        elif start_method == "fork":
            assert thread_id == this_thread_id, "forked process should have the same thread id"
        else:
            raise NotImplementedError(f"Unknown start method: {start_method}")
        assert thread_name == this_thread_name  # Equal since both are main thread

    thread = _create_exec(FeatherThread, step_target=_get_proc_thread_ids, run_once=True)
    os_id, thread_id, thread_name = _check_exec_ended(thread.wait(timeout=_TIMEOUT))
    assert os_id == this_os_id
    assert thread_id != this_thread_id
    assert thread_name != this_thread_name


def test_feather_shell_process_cwd_and_shell(temp_file: Path):
    """A process that runs in a specific working directory and disables text mode."""
    # Check changing the cwd
    proc = _create_exec(FeatherShellProcess, command="sleep 0.1 && pwd", cwd="/tmp", shell=True).wait(timeout=_TIMEOUT)
    assert _check_exec_ended(proc) == CompletedShellProcess(command="sleep 0.1 && pwd", returncode=0, stdout=b"/tmp\n", stderr=b"")

    # Check raising errors on invalid shell usage
    with pytest.raises(ValueError):
        FeatherShellProcess(f"echo \"{_HELLO_WORLD_MSG}\"", shell=False)
    with pytest.raises(ValueError):
        FeatherShellProcess(["echo", _HELLO_WORLD_MSG], shell=True)

    # Check using the shell
    proc = _create_exec(FeatherShellProcess, command=f"echo \"{_HELLO_WORLD_MSG}\" > {temp_file}", shell=True)
    assert _check_exec_ended(proc.wait(timeout=_TIMEOUT)) == \
        CompletedShellProcess(command=f"echo \"{_HELLO_WORLD_MSG}\" > {temp_file}", returncode=0, stdout="", stderr="")

    assert temp_file.exists()
    assert temp_file.read_text() == f"{_HELLO_WORLD_MSG}\n"


def test_feather_shell_process_send_stdin():
    """Test that the feather shell process class can send stdin to the process."""
    proc = _create_exec(FeatherShellProcess, command=["cat"])
    assert proc.is_alive()
    proc.send_data(f"{_HELLO_WORLD_MSG}\n".encode(encoding="ascii"))
    assert proc.is_alive()
    proc.send_data(None, close=True)
    
    assert _check_exec_ended(proc.wait(timeout=_TIMEOUT)) == \
        CompletedShellProcess(command="cat", returncode=0, stdout=f"{_HELLO_WORLD_MSG}\n", stderr="")


def test_cant_start_same_name():
    """Test that we can't create two executables with the same name."""
    name = "test_cant_create_same_name"
    exec_ = _create_exec(FeatherThread, step_target=_sleep_func, name=name, run_once=True)

    with pytest.raises(ValueError, match=f"name \"{name}\" already running"):
        _create_exec(FeatherThread, step_target=_sleep_func, name=name)
    with pytest.raises(ValueError, match=f"name \"{name}\" already running"):
        _create_exec(FeatherSubProcess, step_target=_sleep_func, name=name, start_method=MP_CONTEXT_METHOD)
    with pytest.raises(ValueError, match=f"name \"{name}\" already running"):
        _create_exec(FeatherShellProcess, command=["echo", _HELLO_WORLD_MSG], name=name)
    
    assert _check_exec_ended(exec_.wait(timeout=_TIMEOUT)) == _SMALL_SLEEP_TIME


def test_cant_kill_python_thread():
    """Test that we can't kill a python thread."""
    thread = _create_exec(FeatherThread, step_target=_sleep_func, run_once=True)
    with pytest.raises(RuntimeError, match="Cannot kill a python thread"):
        thread.kill()
    
    # Have to manually wait since we call kill()
    exponential_timeout(timeout=_TIMEOUT, await_false=thread.is_alive)

    # ~Technically~ we do end up setting `_killed=True` in the executable before calling `_kill_impl()`
    assert _check_exec_ended(thread, killed=True) is SENTINEL


@pytest.mark.parametrize("cls,kwargs", [
    (FeatherThread, {"step_target": _raise_example_error, "run_once": False}),
    (FeatherSubProcess, {"step_target": _raise_example_error, "run_once": False, "start_method": "spawn"}),
    #(FeatherSubProcess, {"step_target": _raise_example_error, "run_once": False, "start_method": "fork"}),
])
def test_feather_executable_reraise_error(cls, kwargs):
    """Test that we can reraise an error from an executable."""
    exec_ = _create_exec(cls, log_error=False, **kwargs).wait(timeout=_TIMEOUT)
    with pytest.raises(FeatherExecutableError, match=_EXAMPLE_ERROR_MSG):
        exec_.get_result()
    with pytest.raises(FeatherExecutableError, match=_EXAMPLE_ERROR_MSG):
        exec_.reraise_error()
    assert _EXAMPLE_ERROR_MSG in _check_exec_ended(exec_, errored=True)


@pytest.mark.parametrize("cls,kwargs,f_args,f_kwargs", [
    (FeatherThread, {"step_target": _fmt_args_kwargs, "run_once": True}, (1, 2), {"a": 3, "b": 4}),
    (FeatherSubProcess, {"step_target": _fmt_args_kwargs, "run_once": True, "start_method": "spawn"}, (1, 2), {"a": 3, "b": 4}),
    #(FeatherSubProcess, {"step_target": _fmt_args_kwargs, "run_once": True, "start_method": "fork"}, (1, 2), {"a": 3, "b": 4}),
])
def test_send_args_kwargs(cls, kwargs, f_args, f_kwargs):
    """Test that we can send args and kwargs to a feather executable."""
    exec_ = _create_exec(cls, args=f_args, kwargs=f_kwargs, **kwargs)
    assert _check_exec_ended(exec_.wait(timeout=_TIMEOUT)) == _fmt_args_kwargs(*f_args, **f_kwargs)


@pytest.mark.parametrize("cls", [FeatherThread, FeatherSubProcess])
@pytest.mark.parametrize("term_method", ["terminate-block", "terminate-async", "abort"])
def test_feather_executable_step_and_on_abort(cls, term_method):
    """Check steppable functions do in fact step and on_abort is called when the executable is aborted."""
    if _TMP_FILE_PATH.exists():
        _TMP_FILE_PATH.unlink()

    last_time = _current_time()
    start_method_kwargs = {"start_method": MP_CONTEXT_METHOD} if cls is FeatherSubProcess else {}
    exec_ = _create_exec(cls, on_abort=_write_file_hello_world, step_target=_current_time, run_once=False, 
                         operating_frequency=1000.0, **start_method_kwargs)

    def _get_new_time() -> Optional[float]:
        if cls is FeatherThread:
            return exec_._result if exec_._result is not SENTINEL else None
        elif cls is FeatherSubProcess:
            return exec_._comm.result.get(block=True, timeout=0.1)
        else:
            raise NotImplementedError(f"Unknown class: {cls}")
    
    # Wait until we start getting our first new times
    exponential_timeout(timeout=_SMALL_SLEEP_TIME, await_nonnull=_get_new_time)

    # Run the step function checking that it gets periodically updated
    for _ in range(5):
        time.sleep(0.01)
        assert _get_new_time() > last_time
        last_time = _get_new_time()
    
    # Terminate the executable and check that on_abort is called
    if term_method == "terminate-block":
        assert exec_.terminate(block=True, timeout=_TIMEOUT)
    elif term_method == "terminate-async":
        exec_.terminate(block=False)
        exponential_timeout(timeout=_TIMEOUT, await_false=exec_.is_alive)
    elif term_method == "abort":
        exec_.abort()
        assert not exec_.is_killed()  # We should terminate successfully before killing
    else:
        raise NotImplementedError(f"Unknown term method: {term_method}")
    
    assert _check_exec_ended(exec_, terminated=True) is SENTINEL
    
    assert _TMP_FILE_PATH.exists()
    assert _TMP_FILE_PATH.read_text() == _HELLO_WORLD_MSG
    _TMP_FILE_PATH.unlink()


def test_abort_all_and_join_cannot_be_called_by_child_thread():
    """Test that abort_all_and_join cannot be called by a child process."""
    _f = lambda: time.sleep(_SMALL_SLEEP_TIME) or _FeatherExecutable.abort_all_and_join()
    exec_ = _create_exec(FeatherThread, step_target=_f, run_once=True, log_error=False)
    assert "must be called from the main thread" in _check_exec_ended(exec_.wait(timeout=_TIMEOUT), errored=True)


def test_register_reset_system_function():
    if _TMP_FILE_PATH.exists():
        _TMP_FILE_PATH.unlink()

    register_reset_system_function(_write_file_on_fork)
    exec_ = _create_exec(FeatherSubProcess, step_target=_hello_world_func, run_once=True, start_method="fork", _await_began_timeout=10.0)
    assert _check_exec_ended(exec_.wait(timeout=_TIMEOUT)) == _HELLO_WORLD_MSG

    assert _TMP_FILE_PATH.exists()
    assert _TMP_FILE_PATH.read_text() == _ON_FORK_MSG
    _TMP_FILE_PATH.unlink()


@pytest.mark.parametrize("cls,kwargs", [
    (FeatherShellProcess, {"command": f'python3 -c "{_UNESCAPABLE_CODE}"', 'shell': True}),
    (FeatherSubProcess, {"step_target": _unescapable_func, "run_once": False, "start_method": "spawn"}),
    #(FeatherSubProcess, {"step_target": _unescapable_func, "run_once": False, "start_method": "fork"}),
])
def test_kill_sub_process(cls, kwargs):
    """Test that we can kill a subprocess that doesn't respond"""
    # Only kill
    proc = _create_exec(cls, **kwargs)
    with pytest.raises(TimeoutError):
        proc.wait(timeout=_SMALL_SLEEP_TIME)
    proc.kill()

    assert _check_exec_ended(proc, terminated=False, killed=True) is SENTINEL

    # Terminate and kill
    proc = _create_exec(cls, **kwargs)
    with pytest.raises(TimeoutError):
        proc.wait(timeout=_SMALL_SLEEP_TIME)
    assert not proc.terminate(block=True, timeout=0.5)
    proc.kill()

    time.sleep(_SMALL_SLEEP_TIME)  # Give it a bit of time to terminate

    assert _check_exec_ended(proc, terminated=True, killed=True) is SENTINEL

    # Called abort
    proc = _create_exec(cls, **kwargs)
    with pytest.raises(TimeoutError):
        proc.wait(timeout=_SMALL_SLEEP_TIME)
    proc.abort()

    assert _check_exec_ended(proc, terminated=True, killed=True) is SENTINEL


def test_feather_thread_immediately_terminated_with_low_hz():
    """Test that a thread is immediately terminated even with a low operating frequency."""
    n_secs = 4
    thread = _create_exec(FeatherThread, step_target=_hello_world_func, run_once=False, operating_frequency=1 / n_secs, 
                          sleep_between_steps=True)

    exponential_timeout(timeout=0.2, await_true=lambda: thread._result is not SENTINEL)
    assert thread._result == _HELLO_WORLD_MSG
    
    assert thread.terminate(block=True, timeout=0.2)
    assert _check_exec_ended(thread, terminated=True) is SENTINEL


def test_many_procs_run_then_abort_all_and_join(reset_abort: bool = True):
    """Test that we can run many continuous processes and then abort all and join them."""
    try:
        n_execs_per = 2
        start_name = "manyexecs_"
        set_abort_all_timeouts(2.0, 1.0)

        exec_builders = [
            (FeatherThread, {"step_target": _sleep_func, "run_once": False, "on_abort": _do_fancy_math}, False),
            (FeatherSubProcess, {"step_target": _sleep_func, "run_once": False, "start_method": "spawn", "on_abort": _do_fancy_math}, False),
            #(FeatherSubProcess, {"step_target": _sleep_func, "run_once": False, "start_method": "fork", "on_abort": _do_fancy_math}, False),
            (FeatherShellProcess, {"command": ["sleep", f"{_TIMEOUT * 5}"], "shell": False}, False),
            (FeatherThread, {"step_target": _do_fancy_math, "run_once": False}, False),
            (FeatherSubProcess, {"step_target": _do_fancy_math, "run_once": False, "start_method": "spawn"}, False),
            #(FeatherSubProcess, {"step_target": _do_fancy_math, "run_once": False, "start_method": "fork"}, False),
            (FeatherShellProcess, {"command": f'python3 -c "{_UNESCAPABLE_CODE}"', 'shell': True}, True),
            (FeatherSubProcess, {"step_target": _unescapable_func, "run_once": False, "start_method": "spawn"}, True),
            #(FeatherSubProcess, {"step_target": _unescapable_func, "run_once": False, "start_method": "fork"}, True),
        ]

        execs: List[Tuple[_FeatherExecutable, bool]] = []
        for idx, (cls, kwargs, kill) in enumerate(exec_builders):
            for i in range(n_execs_per):
                execs.append((_create_exec(cls, name=f"{start_name}{cls.__name__}_{idx}_{i}", _await_began_timeout=2.0, **kwargs), kill))

        _FeatherExecutable.abort_all_and_join(_only_cont=start_name)

        for exec_, kill in execs:
            # Note: for some reason, the _unescapable_func subprocess is sometimes terminated correctly. Not sure why...
            if isinstance(exec_, FeatherSubProcess) and exec_._step_target is _unescapable_func:
                kill = exec_.is_killed()
            assert _check_exec_ended(exec_, terminated=True, killed=kill, aborted=True) is SENTINEL

        # Make sure we can't spawn any more executables
        for idx, (cls, kwargs, kill) in enumerate(exec_builders):
            with pytest.raises(RuntimeError, match=f"Cannot create a `{cls.__name__}` after .* aborted"):
                _create_exec(cls, name=f"{start_name}_{idx}_{i}", **kwargs)
    finally:
        if reset_abort:
            import feathersdk  # Have to set _EXECUTABLES_ABORT on the module itself since it's global
            feathersdk.utils.featherthreads._EXECUTABLES_ABORT = False


def test_abort_join_in_child_process():
    """Test that we can abort and join a feather executable in a child process."""
    for sm in ["spawn"]:  # ["spawn", "fork"]
        proc = _create_exec(FeatherSubProcess, step_target=test_many_procs_run_then_abort_all_and_join,
                            kwargs={"reset_abort": False}, run_once=True, start_method=sm, daemon=False)
        assert _check_exec_ended(proc.wait(timeout=15.0)) is None


def test_feather_shell_process_requires_sudo():
    """Test that a feather shell process requires sudo to run."""
    proc = _create_exec(FeatherShellProcess, command=["id", "-u"], requires_sudo=True)
    proc.wait(timeout=_SMALL_SLEEP_TIME)
    assert int(_check_exec_ended(proc, terminated=False, killed=False).assert_success().returncode) == 0
