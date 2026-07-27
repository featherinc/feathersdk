import logging
import pytest
import shutil
import io
import string
import random
import os
from feathersdk.utils import currtime, timediff, KB, MB, GB, FeatherShellProcess
from feathersdk.logging import *
from feathersdk.logging.log import _get_message_stack_loc
from feathersdk.logging.init import _ROOT_FRAME_NAME, _GL_STATE, _GlobalLoggingState, _LOGGING_LOGS_DIR_NAME, \
    _MONITORING_DIR_NAME
from feathersdk.logging.frame_node import LoggingFrameNode
from feathersdk.logging.loggers import FileLoggingSizeChecker, FileLogger, LOG_FILE_EXTENSION, NEEDS_COMPRESSION_EXTENSION
from ..conftest import init_testing_logging


def test_logger_levels_match_logging_module():
    """Test that the logger levels we use have the same values as `logging` levels."""
    assert DEBUG == logging.DEBUG
    assert INFO == logging.INFO
    assert WARNING == logging.WARNING
    assert ERROR == logging.ERROR
    assert CRITICAL == logging.CRITICAL


def test_fmt_time_delta():
    assert fmt_time_delta(0.0, decimal_digits=9) == "00_00:00:00.000000000"
    assert fmt_time_delta(1.0, decimal_digits=9) == "00_00:00:01.000000000"
    assert fmt_time_delta(1.5555555, decimal_digits=9) == "00_00:00:01.555555500"
    assert fmt_time_delta(-1.0, decimal_digits=9) == "-00_00:00:01.000000000"
    assert fmt_time_delta(-1.5555555, decimal_digits=9) == "-00_00:00:01.555555500"
    assert fmt_time_delta(1364740.933821553, decimal_digits=9) == "15_19:05:40.933821553"

    assert fmt_time_delta(0.0, decimal_digits=5) == "00_00:00:00.00000"
    assert fmt_time_delta(1.0, decimal_digits=5) == "00_00:00:01.00000"
    assert fmt_time_delta(1.5555555, decimal_digits=5) == "00_00:00:01.55555"
    assert fmt_time_delta(-1.0, decimal_digits=5) == "-00_00:00:01.00000"
    assert fmt_time_delta(-1.5555555, decimal_digits=5) == "-00_00:00:01.55555"
    assert fmt_time_delta(1364740.933821553, decimal_digits=5) == "15_19:05:40.93382"


def test_disable_logging_highest_level():
    for level in LoggingLevel:
        if level is not DISABLE_LOGGING:
            assert level < DISABLE_LOGGING


def test_get_msg_stack_loc_pre_311():
    assert _get_message_stack_loc(1) == "tests.logging.test_logger.test_get_msg_stack_loc_pre_311"


class _MsgStackLocTestClass:
    def test_method(self):
        return _get_message_stack_loc(1)
    def test_method_up_2(self):
        return _get_message_stack_loc(2)
    def test_nested_method(self):
        def nested_method():
            return _get_message_stack_loc(1)
        return nested_method()
    
    @classmethod
    def test_class_method(cls):
        return _get_message_stack_loc(1)
    @staticmethod
    def test_static_method():
        return _get_message_stack_loc(1)
    
    class _NestedClass:
        def test_nested_class_method(self):
            return _get_message_stack_loc(1)
        def test_nested_class_method_up_2(self):
            return _get_message_stack_loc(2)
        def test_nested_nested_method(self):
            def nested_method():
                return _get_message_stack_loc(1)
            return nested_method()


def test_get_msg_stack_loc_post_311():
    if sys.version_info < (3, 11):
        return

    test_lambda = lambda: _get_message_stack_loc(1)
    test_lambda2 = lambda: _get_message_stack_loc(1)
    
    assert _get_message_stack_loc(1) == "tests.logging.test_logger.test_get_msg_stack_loc_post_311"
    
    assert _MsgStackLocTestClass().test_method() == "tests.logging.test_logger._MsgStackLocTestClass.test_method"
    assert _MsgStackLocTestClass().test_method_up_2() == "tests.logging.test_logger.test_get_msg_stack_loc_post_311"
    assert _MsgStackLocTestClass().test_nested_method() == "tests.logging.test_logger._MsgStackLocTestClass.test_nested_method.<locals>.nested_method"
    assert _MsgStackLocTestClass().test_class_method() == "tests.logging.test_logger._MsgStackLocTestClass.test_class_method"
    assert _MsgStackLocTestClass().test_static_method() == "tests.logging.test_logger._MsgStackLocTestClass.test_static_method"
    assert _MsgStackLocTestClass.test_class_method() == "tests.logging.test_logger._MsgStackLocTestClass.test_class_method"
    assert _MsgStackLocTestClass.test_static_method() == "tests.logging.test_logger._MsgStackLocTestClass.test_static_method"
    assert _MsgStackLocTestClass()._NestedClass().test_nested_class_method() == "tests.logging.test_logger._MsgStackLocTestClass._NestedClass.test_nested_class_method"
    assert _MsgStackLocTestClass()._NestedClass().test_nested_class_method_up_2() == "tests.logging.test_logger.test_get_msg_stack_loc_post_311"
    assert _MsgStackLocTestClass()._NestedClass().test_nested_nested_method() == "tests.logging.test_logger._MsgStackLocTestClass._NestedClass.test_nested_nested_method.<locals>.nested_method"
    assert test_lambda() == "tests.logging.test_logger.test_get_msg_stack_loc_post_311.<locals>.<lambda>"
    assert test_lambda2() == "tests.logging.test_logger.test_get_msg_stack_loc_post_311.<locals>.<lambda>"


PARENT_LOG_DIR = Path("/tmp/test_logger")
LOG_STD_OUT_IO = io.StringIO()


def root_logging_node(
    disable_file_logging: bool = False, 
    disable_console_logging: bool = False,
    large_logging_rate: float = 1000.0,
    max_log_file_size: int = 1 * GB,
    max_log_directory_size: int = 100 * GB,
) -> LoggingFrameNode:
    """Initializes logging, clearing any existing log files and fake stdout, and returns the root node."""
    # Clear existing log files and fake stdout
    if os.path.exists(PARENT_LOG_DIR):
        shutil.rmtree(PARENT_LOG_DIR)
    LOG_STD_OUT_IO.truncate(0)
    LOG_STD_OUT_IO.seek(0)

    root_cfg = LoggingConfig(
        file_level=TRACE,
        console_level=TRACE,
        debug_tags=DISABLE_TAGS,
        max_rate=large_logging_rate,
        leniency=1.0,
        disable_file_logging=disable_file_logging,
        disable_console_logging=disable_console_logging,
        log_parent_dir=PARENT_LOG_DIR,
        console_out=LOG_STD_OUT_IO,
        overload_log_cooldown=4.0,
        logging_file_size_check_every=30.0,
        max_log_file_size=max_log_file_size,
        max_log_directory_size=max_log_directory_size,
        log_message_multiline=False,
        custom_levels={
            "a": FrameLoggingConfig(  # Slightly higher filter
                file_level=DEBUG,
                console_level=DEBUG,
                debug_tags=DISABLE_TAGS,
                max_rate=large_logging_rate,
                leniency=1.0,
            ),
            "b": FrameLoggingConfig(  # much higher filter
                file_level=ERROR,
                console_level=ERROR,
                debug_tags=DISABLE_TAGS,
                max_rate=large_logging_rate,
                leniency=1.0,
            ),
            "b.1": FrameLoggingConfig(  # lower filter underneath high filter
                file_level=INFO,
                console_level=INFO,
                debug_tags=DISABLE_TAGS,
                max_rate=large_logging_rate,
                leniency=1.0,
            ),
            "b.1.A": FrameLoggingConfig(  # Should inheret None's from parent
                file_level=None,
                console_level=CRITICAL,
                debug_tags=None,
                max_rate=None,
                leniency=None,
            ),
            "b.1.A.child_a": FrameLoggingConfig(  # Should inheret parent/grandparent's values
                file_level=None,
                console_level=None,
                debug_tags=None,
                max_rate=None,
                leniency=None,
            ),
            "c": FrameLoggingConfig(  # Very low max rate (2/sec), and different console/file levels
                file_level=INFO,
                console_level=DEBUG,
                debug_tags=DISABLE_TAGS,
                max_rate=100.0,
                leniency=1.0,
            ),
            "c.1": FrameLoggingConfig(  # High rate child of low rate parent
                file_level=TRACE,
                console_level=TRACE,
                debug_tags=DISABLE_TAGS,
                max_rate=large_logging_rate,
                leniency=1.0,
            ),
            "d": FrameLoggingConfig(  # Debug tags filter
                file_level=TRACE,
                console_level=TRACE,
                debug_tags=set(["testing"]),
                max_rate=large_logging_rate,
                leniency=1.0,
            ),
            "d.1": FrameLoggingConfig(  # Parent has debug tags
                file_level=TRACE,
                console_level=TRACE,
                debug_tags=DISABLE_TAGS,
                max_rate=large_logging_rate,
                leniency=1.0,
            ),
        },
    )

    init_logging(root_cfg)

    def _check_node(
        node: LoggingFrameNode, 
        name: str,
        qual_name: str,
        parent_qual_name: Optional[str],
        children_names: list[str],
        config: FrameLoggingConfig,
    ):
        assert node.frame_name == name
        assert node.qual_name == qual_name
        if parent_qual_name is None:
            assert node.parent is None
        else:
            assert node.parent.qual_name == parent_qual_name
        assert list(node.children.keys()) == children_names
        assert node.throttler is not None and node.throttler.max_rate == config.max_rate and node.throttler.leniency == config.leniency

        assert node.config.model_dump_json(indent=2) == config.model_dump_json(indent=2)
    
    # When you disable both logging, children nodes do not get made
    root_children = ['a', 'b', 'c', 'd', 'feathersdk'] if not disable_file_logging or not disable_console_logging else ['a', 'b', 'c', 'd']

    # Check all nodes were created correctly
    _check_node(_GL_STATE().root, _ROOT_FRAME_NAME, _ROOT_FRAME_NAME, None, root_children, root_cfg)
    _check_node(_GL_STATE().frame_nodes['a'], 'a', 'a', _ROOT_FRAME_NAME, [], root_cfg.custom_levels['a'])
    _check_node(_GL_STATE().frame_nodes['b'], 'b', 'b', _ROOT_FRAME_NAME, ['1'], root_cfg.custom_levels['b'])
    _check_node(_GL_STATE().frame_nodes['c'], 'c', 'c', _ROOT_FRAME_NAME, ['1'], root_cfg.custom_levels['c'])

    _check_node(_GL_STATE().frame_nodes['b.1'], '1', 'b.1', 'b', ['A'], root_cfg.custom_levels['b.1'])
    _check_node(_GL_STATE().frame_nodes['c.1'], '1', 'c.1', 'c', [], root_cfg.custom_levels['c.1'])

    _check_node(_GL_STATE().frame_nodes['b.1.A'], 'A', 'b.1.A', 'b.1', ['child_a'], FrameLoggingConfig(
        file_level=INFO,
        console_level=CRITICAL,
        debug_tags=DISABLE_TAGS,
        max_rate=large_logging_rate,
        leniency=1.0,
    ))
    _check_node(_GL_STATE().frame_nodes['b.1.A.child_a'], 'child_a', 'b.1.A.child_a', 'b.1.A', [], FrameLoggingConfig(
        file_level=INFO,
        console_level=CRITICAL,
        debug_tags=DISABLE_TAGS,
        max_rate=large_logging_rate,
        leniency=1.0,
    ))

    _check_node(_GL_STATE().frame_nodes['d'], 'd', 'd', _ROOT_FRAME_NAME, ['1'], root_cfg.custom_levels['d'])
    _check_node(_GL_STATE().frame_nodes['d.1'], '1', 'd.1', 'd', [], root_cfg.custom_levels['d.1'])

    return _GL_STATE().root


def _split_log_lines_by_message(log_str: str) -> list[str]:
    """Takes in full raw string and returns a list of strings, each being a full log message."""
    import re
    names = '|'.join(level.name for level in LoggingLevel if level != DISABLE_LOGGING)
    splits = re.split(r'((?:^|\n)\[\d{2}_\d{2}:\d{2}:\d{2}\.\d{6}\] +(?:%s))' % names, log_str)

    ret_lines, i = [], 0
    while i < len(splits):
        if splits[i] == '':
            i += 1
            continue
        ret_lines.append(splits[i].lstrip('\n') + splits[i+1])
        i += 2
    return ret_lines


def get_logging_file_lines(flush: bool = True) -> list[str]:
    if flush:
        flush_logs()
    logs_dir = _GL_STATE().logs_dir
    files = [os.path.join(logs_dir, f) for f in os.listdir(logs_dir) if f.endswith('.log')]
    assert len(files) == 1, f"Found ({len(files)}) log files, expected 1 in path `{logs_dir}`: {files}"
    with open(files[0], 'r') as f:
        return _split_log_lines_by_message(f.read())


def get_fake_stdout_lines(flush: bool = True) -> list[str]:
    if flush:
        flush_logs()
    return _split_log_lines_by_message(LOG_STD_OUT_IO.getvalue())


def get_both_logging_lines(assert_equal: bool = True) -> tuple[list[str], list[str]]:
    file_lines, stdout_lines = get_logging_file_lines(), get_fake_stdout_lines()
    if assert_equal:
        assert file_lines == stdout_lines
    return file_lines, stdout_lines


def test_logging_reset():
    root_node = root_logging_node()
    reset_logging()
    assert not _GL_STATE().initialized
    assert _GL_STATE().loggers == {}
    assert _GL_STATE().frame_nodes == {}
    assert _GL_STATE() == _GlobalLoggingState()

    with pytest.raises(LoggingNotInitializedError):
        log(TRACE, "test message", assert_initialized=True)


def _assert_basic_init(lines: list[str]):
    assert len(lines) >= 2
    assert "NOTICE" in lines[0]
    assert "Logging initialized" in lines[0] or "Logging re-initialized" in lines[0]
    assert "Config:" in lines[0]
    assert "Logging initialized" in lines[1] or "Logging re-initialized" in lines[1]


def test_create_testing_root_node():
    root_node = root_logging_node()
    file_lines, stdout_lines = get_both_logging_lines(assert_equal=True)
    _assert_basic_init(file_lines)

    # Check all the directories are created correctly
    assert PARENT_LOG_DIR.exists() and PARENT_LOG_DIR.resolve() == _GL_STATE().config.log_parent_dir
    assert Path(_GL_STATE().logs_dir).exists()
    assert Path(_GL_STATE().monitoring_dir).exists()

    parent_dir_items = list(PARENT_LOG_DIR.iterdir())
    assert len(parent_dir_items) == 1
    assert parent_dir_items[0].is_dir() and parent_dir_items[0].resolve() == _GL_STATE().main_log_dir.resolve()

    for dir_name in [_LOGGING_LOGS_DIR_NAME, _MONITORING_DIR_NAME]:
        dir_path = _GL_STATE().main_log_dir / dir_name
        assert dir_path.exists()
    
    assert _GL_STATE().log_file_path is not None and _GL_STATE().log_file_path.exists()


def test_disable_file_logging():
    root_node = root_logging_node(disable_file_logging=True)
    assert len(os.listdir(_GL_STATE().logs_dir)) == 0
    _assert_basic_init(get_fake_stdout_lines())


def test_disable_console_logging():
    root_node = root_logging_node(disable_console_logging=True)
    assert len(LOG_STD_OUT_IO.getvalue()) == 0
    _assert_basic_init(get_logging_file_lines())


def test_disable_both_logging():
    root_node = root_logging_node(disable_file_logging=True, disable_console_logging=True)
    assert len(os.listdir(_GL_STATE().logs_dir)) == 0
    assert len(LOG_STD_OUT_IO.getvalue()) == 0
    assert log(TRACE, "test message") == False


def test_assert_initialized():
    root_node = root_logging_node()
    assert log(TRACE, "test message", assert_initialized=True)
    reset_logging()
    with pytest.raises(LoggingNotInitializedError):
        log(TRACE, "test message", assert_initialized=True)
    log(TRACE, "test message")  # We want the default assert_initialized to be False


def test_logging_levels():
    root_node = root_logging_node()
    test_msg_str = "__TEST_MESSAGE_LOGGING__%s__"

    expected_file, expected_console = [], []
    unexpected_file, unexpected_console = [], []

    def _local_log(msg: str, pass_file: list[LoggingLevel], pass_console: list[LoggingLevel], location: str,
                   log_with: Union[LoggingLevel, Callable[[str], bool]]):
        if level == DISABLE_LOGGING:
            return
    
        result = log(log_with, msg, _logged_from=location) if isinstance(log_with, LoggingLevel) else log_with(msg, _logged_from=location)
        (expected_file if level in pass_file else unexpected_file).append(msg)
        (expected_console if level in pass_console else unexpected_console).append(msg)

        if level in pass_file or level in pass_console:
            assert result, f"Expected to log message {msg} at \"{location}\", but got False"
        else:
            assert not result, f"Expected to not log message {msg} at \"{location}\", but got True."

    # Log each level once with log and with associated logging function in all nodes, keeping track of expected lines
    for round_idx, (location, pass_file, pass_console) in enumerate([
        ("", [TRACE, DEBUG, INFO, WARNING, ERROR, CRITICAL, NOTICE], [TRACE, DEBUG, INFO, WARNING, ERROR, CRITICAL, NOTICE]),
        ("a", [DEBUG, INFO, WARNING, ERROR, CRITICAL, NOTICE], [DEBUG, INFO, WARNING, ERROR, CRITICAL, NOTICE]),
        ("b", [ERROR, CRITICAL, NOTICE], [ERROR, CRITICAL, NOTICE]),
        ("c", [INFO, WARNING, ERROR, CRITICAL, NOTICE], [DEBUG, INFO, WARNING, ERROR, CRITICAL, NOTICE]),
        ("c.1", [INFO, WARNING, ERROR, CRITICAL, NOTICE], [DEBUG, INFO, WARNING, ERROR, CRITICAL, NOTICE]),
        ("b.1", [ERROR, CRITICAL, NOTICE], [ERROR, CRITICAL, NOTICE]),
        ("b.1.A", [ERROR, CRITICAL, NOTICE], [CRITICAL, NOTICE]),
        ("b.1.A.child_a", [ERROR, CRITICAL, NOTICE], [CRITICAL, NOTICE]),
        ("d", [], []),  # No loggers due to debug tags
        ("d.1", [], []),  # No loggers due to debug tags
    ]):
        for level in LoggingLevel:
            msg = test_msg_str % f"{round_idx}-{location}-{level.name}"
            _local_log(msg, pass_file, pass_console, location, log_with=level)
        for func in [trace, debug, info, warning, error, critical, notice]:
            msg = test_msg_str % f"{round_idx}-{location}-{func.__name__}"
            _local_log(msg, pass_file, pass_console, location, log_with=func)
    
    file_lines, stdout_lines = get_both_logging_lines(assert_equal=False)

    def _check_only_one_line_contains(name: str, lines: list[str], expected: str) -> int:
        idx = -1
        for i, line in enumerate(lines):
            if expected in line:
                if idx != -1:
                    raise AssertionError(f"Found multiple {name} lines containing \"{expected}\"")
                idx = i
        if idx == -1:
            raise AssertionError(f"Did not find any {name} lines containing \"{expected}\"")
        return idx

    for name, lines, expected_lines in [
        ("file", file_lines, expected_file),
        ("console", stdout_lines, expected_console),
    ]:
        last_idx = 0
        for expected in expected_lines:
            idx = _check_only_one_line_contains(name, lines, expected)
            assert idx > last_idx, f"Found {name}-{expected} line at index {idx} before {last_idx}"
            last_idx = idx
    
    for name, lines, unexpected_lines in [
        ("file", file_lines, unexpected_file),
        ("console", stdout_lines, unexpected_console),
    ]:
        for unexpected in unexpected_lines:
            for line in lines:
                if unexpected in line:
                    raise AssertionError(f"Found unexpected {name} line: {unexpected} in {line}")


@pytest.mark.parametrize('loc', ['c', 'c.1'])  # Need to reset between runs
def test_rate_limiting(loc: str):
    root_node = root_logging_node()

    max_num_messages = 102
    for i in range(max_num_messages):
        result = log(CRITICAL, f"test message {i}", _logged_from=loc)
        if not result:
            assert i > 98, f"Expected to log message {i} at {loc}, but got False"
            break
    else:
        assert False, f"Expected failure before {max_num_messages} messages"


@pytest.mark.parametrize('loc', ['d', 'd.1'])
def test_debug_tags(loc: str):
    root_node = root_logging_node()

    assert not log(NOTICE, "test message", _logged_from=loc)
    assert not notice("test message", _logged_from=loc, debug_tags=["bad_tag_value_here"])
    assert info("test message", _logged_from=loc, debug_tags=["testing"])


@pytest.mark.parametrize('propagate', [True, False])
def test_update_logging_frame_config(propagate: bool):
    root_node = root_logging_node()

    new_config = FrameLoggingConfig(
        file_level=None,
        console_level=DEBUG,
        debug_tags=DISABLE_TAGS,
        max_rate=1000.0,
        leniency=1.0,
    )
    update_logging_frame_config("b.1", new_config, propagate=propagate)

    expected_b1 = FrameLoggingConfig(
        file_level=INFO,
        console_level=DEBUG,
        debug_tags=DISABLE_TAGS,
        max_rate=1000.0,
        leniency=1.0,
    )

    if propagate:
        expected_b1A = expected_b1
        expected_b1Achild_a = expected_b1
    else:
        expected_b1A = FrameLoggingConfig(
            file_level=INFO,
            console_level=CRITICAL,
            debug_tags=DISABLE_TAGS,
            max_rate=1000.0,
            leniency=1.0,
        )
        expected_b1Achild_a = expected_b1A

    assert _GL_STATE().frame_nodes['b.1'].config.model_dump_json(indent=2) == expected_b1.model_dump_json(indent=2)
    assert _GL_STATE().frame_nodes['b.1.A'].config.model_dump_json(indent=2) == expected_b1A.model_dump_json(indent=2)
    assert _GL_STATE().frame_nodes['b.1.A.child_a'].config.model_dump_json(indent=2) == expected_b1Achild_a.model_dump_json(indent=2)


@pytest.mark.parametrize('include_flush', [True, False])
def test_log_speed(include_flush: bool):
    num_messages = 10000
    max_time = 0.6 if include_flush else 0.4
    root_node = root_logging_node(large_logging_rate=num_messages * 10)

    args = ['a', 'b', 123412412, [213, 545, None], None, (..., object(), 5), {'a': bytes([1, 2, 3])}]
    exp_str = f"MANY_ARG_TEST_MESSAGE %d {' '.join(str(arg) for arg in args)}"

    start_time = currtime()
    for i in range(num_messages):
        log(CRITICAL, f"MANY_ARG_TEST_MESSAGE {i}", *args, _logged_from="b.1.A.child_a")
    if include_flush:
        flush_logs()
    total_time = timediff(start_time)

    if include_flush:
        file_lines, _ = get_both_logging_lines(assert_equal=True)
        assert len(file_lines) >= num_messages
        for i in range(num_messages):
            assert (exp_str % i) in file_lines[-num_messages + i]
    
    assert total_time < max_time, f"Time taken: {total_time} > {max_time=} for {include_flush=}, {num_messages=}"


def test_log_many_arg_types():
    root_node = root_logging_node()

    args = ['a', 'b', 123412412, [213, 545, None], None, (..., object(), 5), {'a': bytes([1, 2, 3])}]
    exp_str = f"MANY_ARG_TEST_MESSAGE {' '.join(str(arg) for arg in args)}"
    log(CRITICAL, f"MANY_ARG_TEST_MESSAGE", *args, _logged_from="b.1.A.child_a")

    file_lines, _ = get_both_logging_lines(assert_equal=True)
    assert exp_str in file_lines[-1]


def test_file_logging_size_checker():
    small_num_logs = 10
    many_num_logs = 500
    max_log_size = 10 * KB
    max_dir_size = int(2.2 * MB)
    root_node = root_logging_node(max_log_file_size=max_log_size, max_log_directory_size=max_dir_size, large_logging_rate=10000.0)

    # Initialize an empty size checker and log file
    file_path = _GL_STATE().log_file_path
    file_logger: FileLogger = _GL_STATE().loggers['file']
    size_checker: FileLoggingSizeChecker = file_logger.filesize_checker

    assert file_path.stat().st_size < 5000  # Initial notice messages will have been logged
    assert size_checker.compression_process is None
    assert size_checker.compressed_file_idx == 0

    # Calling step impl should not do anything as not large enough
    for i in range(13):
        size_checker._step_impl()

    assert file_path.stat().st_size < 5000  # Initial notice messages will have been logged
    assert size_checker.compression_process is None
    assert size_checker.compressed_file_idx == 0

    # Writing a bunch of messages and flushing increases st size
    for i in range(small_num_logs):
        log(CRITICAL, f"test message {i}", _logged_from="b")
    flush_logs()

    assert 0 < file_path.stat().st_size < max_log_size  # Should be ~4200 bytes, but might change if we change log fmt
    assert size_checker.compression_process is None
    assert size_checker.compressed_file_idx == 0

    # Not over limit means no compression yet
    size_checker._step_impl()
    assert size_checker.compression_process is None
    assert size_checker.compressed_file_idx == 0

    # Over limit means compression starts
    for i in range(many_num_logs):
        log(CRITICAL, f"test message {i}", _logged_from="b")
    flush_logs()
    size_checker._step_impl()

    curr_stdout_small = '\n'.join(get_fake_stdout_lines())
    assert isinstance(size_checker.compression_process, FeatherShellProcess)  # Might be race condition, but I doubt it
    assert size_checker.compressed_file_idx == 1
    assert size_checker.compressing_file.stat().st_size == len(curr_stdout_small)

    # Wait for compression process to complete, then check it succeeded
    assert size_checker.compression_process.wait() is not None
    assert size_checker.compression_process.get_result().returncode == 0
    assert size_checker.post_compression_file.exists()
    assert (len(curr_stdout_small) // 16) < size_checker.post_compression_file.stat().st_size < len(curr_stdout_small)

    # Check that we can unzip the compressed file and it's equal to the original stdout
    unzip_cmd = f"gzip -dkc {size_checker.post_compression_file}"
    unzip_process = FeatherShellProcess(unzip_cmd, shell=True).start()
    assert unzip_process.wait() is not None
    assert unzip_process.get_result().returncode == 0
    assert unzip_process.get_result().stdout.decode('utf-8') == curr_stdout_small

    size_checker._step_impl()
    assert size_checker.compression_process is None
    assert size_checker.compressed_file_idx == 1
    assert not size_checker.compressing_file.exists()

    # Make sure there are exactly two log files now, one ending in our file extension, and the other ending in .000.gz
    assert len(list(_GL_STATE().logs_dir.iterdir())) == 2, list(_GL_STATE().logs_dir.iterdir())
    assert all(f.is_file() for f in _GL_STATE().logs_dir.iterdir())
    assert set(str(f).partition('.')[2] for f in _GL_STATE().logs_dir.iterdir()) == {f"{LOG_FILE_EXTENSION}", f"000.gz"}

    # Perform a second compression, and make sure there are now 3 log files.
    for i in range(many_num_logs):
        log(CRITICAL, f"test message {i}", _logged_from="b")
    flush_logs()
    size_checker._step_impl()
    assert size_checker.compression_process.wait() is not None
    size_checker._step_impl()

    assert len(list(_GL_STATE().logs_dir.iterdir())) == 3, list(_GL_STATE().logs_dir.iterdir())
    assert all(f.is_file() for f in _GL_STATE().logs_dir.iterdir())
    assert set(str(f).partition('.')[2] for f in _GL_STATE().logs_dir.iterdir()) == {f"{LOG_FILE_EXTENSION}", f"000.gz", f"001.gz"}

    # Do a bunch of compressions until the folder is over the max size
    random.seed(1234567)
    def _random_str() -> str:
        return ''.join(random.choices(string.ascii_letters + string.digits, k=1 * KB))
    def _get_folder_size() -> int:  # Don't include the '.needs_compression' file in the size since it gets deleted
        return sum(fi.stat().st_size for fi in _GL_STATE().logs_dir.iterdir() if fi.suffix != f".{NEEDS_COMPRESSION_EXTENSION}")

    for f_idx in range(25):  # Stop from looping forever
        for i in range(many_num_logs):
            log(CRITICAL, _random_str(), _logged_from="b")
        
        # Manually flush the logs to not trigger checks
        with open(file_logger.file_path, "a") as f:
            while len(file_logger.buffer) > 0:
                f.write(file_logger.buffer.pop(0))

        if _get_folder_size() > max_dir_size:
            break
        
        # Not large enough, do a compression
        assert (f_idx == 0 and size_checker.compression_process is None) or size_checker.compression_process.result_ready()
        size_checker._step_impl()
        assert size_checker.compression_process.wait() is not None
    else:
        raise RuntimeError(f"Failed folder over size `{max_dir_size}`, {_get_folder_size()=}")
    
    assert f_idx > 3, f"Expected to loop at least 3 times, got {f_idx}"

    # Make sure all the files are present
    nxtra = 2  # Number of extra compressed files made above
    exp_extsns = {f"{LOG_FILE_EXTENSION}", f"{NEEDS_COMPRESSION_EXTENSION}"}.union({f"{i:03d}.gz" for i in range(f_idx + nxtra)})
    assert set(str(f).partition('.')[2] for f in _GL_STATE().logs_dir.iterdir()) == exp_extsns
    
    # Make sure unzipping + concatenating all logging files gives us the original stdout
    result = ""
    for f in sorted([f for f in _GL_STATE().logs_dir.iterdir() if str(f).endswith('.gz')]):
        try:
            unzip_process = FeatherShellProcess(f"gzip -dkc {f.resolve()}", shell=True).start()
            result += unzip_process.wait(timeout=20.0).get_result().stdout.decode('utf-8')
        except Exception as e:
            raise RuntimeError(f"Error unzipping {f}: {e}\n{unzip_process.get_result().stderr}") from e
        finally:
            unzip_process.abort()
    with open(_GL_STATE().log_file_path, 'r') as f:  # Don't need the '.needs_compression' file
        result += f.read()
    
    curr_stdout_large = '\n'.join(get_fake_stdout_lines())
    assert result == curr_stdout_large

    # Make sure the earliest compressed file (and only that one) is deleted. Also does one last compression
    # NOTE: the first num_extra_files log files are pretty small and should be removed too
    # NOTE: this may be a bit flaky depending on time values thus affecting compression rates. Might have to fix later.
    size_checker._step_impl()
    assert size_checker.compression_process.wait() is not None
    assert set(str(f).partition('.')[2] for f in _GL_STATE().logs_dir.iterdir()) == \
        exp_extsns.difference({f"{i:03d}.gz" for i in range(nxtra + 1)}).union({f"{f_idx+nxtra:03d}.gz"})


def test_logging_override():
    root_node = root_logging_node()

    with logging_override(console_level=ERROR, file_level=ERROR):
        assert _GL_STATE().root.config.console_level == ERROR
        assert _GL_STATE().root.config.file_level == ERROR
        log(DEBUG, "test message debug", _logged_from="a")
        log(ERROR, "test message error", _logged_from="a")
    log(DEBUG, "test message de2bug", _logged_from="a")
    flush_logs()

    file_lines, _ = get_both_logging_lines(assert_equal=True)
    assert not any("test message debug" in line for line in file_lines), file_lines
    assert any("test message error" in line for line in file_lines), file_lines
    assert any("test message de2bug" in line for line in file_lines), file_lines

    root_node = root_logging_node()

    @logging_override(console_level=ERROR, file_level=ERROR)
    def _test_function():
        assert _GL_STATE().root.config.console_level == ERROR
        assert _GL_STATE().root.config.file_level == ERROR
        log(DEBUG, "test message debug", _logged_from="a")
        log(ERROR, "test message error", _logged_from="a")
    log(DEBUG, "test message de2bug", _logged_from="a")
    flush_logs()

    _test_function()
    file_lines, _ = get_both_logging_lines(assert_equal=True)
    assert not any("test message debug" in line for line in file_lines), file_lines
    assert any("test message error" in line for line in file_lines), file_lines
    assert any("test message de2bug" in line for line in file_lines), file_lines

    # Attempt to make it twice
    with pytest.raises(RuntimeError, match="Cannot enter the same logging override context manager multiple times."):
        override = logging_override(console_level=ERROR, file_level=ERROR)
        with override:
            with override:
                pass


def teardown_module():
    if os.path.exists(PARENT_LOG_DIR):
        shutil.rmtree(PARENT_LOG_DIR)
    LOG_STD_OUT_IO.truncate(0)
    LOG_STD_OUT_IO.seek(0)
    reset_logging()
    init_testing_logging(log_init_info=False)
