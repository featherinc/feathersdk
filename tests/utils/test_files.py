from feathersdk.utils import thread_safe_file_writer, currtime, FeatherThread, FeatherSubProcess, timediff, \
    exponential_timeout
from pathlib import Path
import string
import random
import time
from ..conftest import MP_CONTEXT_METHOD


def test_thread_safe_file_writer(temp_file: Path):
    # Test writing text and writing bytes
    with thread_safe_file_writer(temp_file, "w") as f:
        f.write("test")
    assert temp_file.exists()
    assert temp_file.read_text() == "test"

    with thread_safe_file_writer(temp_file, "wb") as f:
        f.write(b"test")
    assert temp_file.exists()
    assert temp_file.read_bytes() == b"test"

    # Test changing permissions
    for perms in [0o777, 0o666, 0o644]:
        with thread_safe_file_writer(temp_file, "w", perms=perms) as f:
            f.write("test")
        assert temp_file.exists()
        assert temp_file.read_text() == "test"
        assert temp_file.stat().st_mode & 0o777 == perms


def _read_thread(temp_file: Path, exec_time: float, long_string: str) -> str:
    n_reads = 0

    start_time = currtime()
    while timediff(start_time) < exec_time:
        file_text = temp_file.read_text()
        assert file_text.count(":") == 1, f"File text: {file_text}"

        write_time, text = file_text.split(":", 1)
        assert float(write_time) < currtime()
        assert text == long_string
        n_reads += 1
    
    assert n_reads >= exec_time * 10  # At least 10 reads per second


def _write_thread(temp_file: Path, exec_time: float, long_string: str) -> None:
    n_writes = 0

    start_time = currtime()
    while timediff(start_time) < exec_time:
        with thread_safe_file_writer(temp_file, "w") as f:
            f.write(f"{currtime()}:{long_string}")
            n_writes += 1
    
    assert n_writes >= exec_time * 10  # At least 10 writes per second


def test_thread_safe_file_writer_many_threads(temp_file: Path):
    exec_time = 1.0  # Number of seconds to run for
    n_threads = 5  # Number of read/write threads/processes (4x total)

    random.seed(1234567)
    long_string = "".join(random.choices(string.ascii_letters + string.digits, k=100000))
    
    args = (temp_file, exec_time, long_string)

    write_threads = [FeatherThread(step_target=_write_thread, args=args, run_once=True).start() for _ in range(n_threads)]
    write_procs = [FeatherSubProcess(step_target=_write_thread, args=args, run_once=True, start_method=MP_CONTEXT_METHOD).start() for _ in range(n_threads)]
    time.sleep(0.3)  # Wait for the write threads to start writing
    read_threads = [FeatherThread(step_target=_read_thread, args=args, run_once=True).start() for _ in range(n_threads)]
    read_procs = [FeatherSubProcess(step_target=_read_thread, args=args, run_once=True, start_method=MP_CONTEXT_METHOD).start() for _ in range(n_threads)]
    
    all_execs = read_threads + write_threads + read_procs + write_procs
    exponential_timeout(timeout=exec_time * 4, await_false=lambda: any(exec_.is_alive() for exec_ in all_execs))

    for exec_ in all_execs:
        if exec_.raised_error():
            exec_.reraise_error()
