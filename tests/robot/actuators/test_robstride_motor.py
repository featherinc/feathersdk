"""Unit tests for the RobstrideMotor class."""
from unittest.mock import patch
from itertools import combinations
from feathersdk.utils.feathertypes import Callable
from feathersdk.robot.actuators.robstride import RobstrideVersion, RobstrideMotorError, get_robstride_version, \
    RobstrideMotorConfig, RobstrideMotor


def __test_parse_bits(mapping: dict[int, RobstrideMotorError], func: Callable[[int], int]):
    """Test that parse_bits correctly parses the error bits."""
    # Parse all combinations of error bits in the mapping
    for r in range(len(mapping) + 1):
        for err_bits in combinations(mapping, r):
            assert func(sum(err_bits)) == RobstrideMotorError.errors_to_packed_int([mapping[b] for b in err_bits])
    
    # Values outside of the range show warning
    max_bit = max(mapping.keys()).bit_length()
    unused_bits = [2**i for i in range(1, max_bit + 5) if 2**i not in mapping.keys()]
    for test_val in unused_bits + [sum(mapping.keys()) + 1, 2**10, -3]:
        with patch("feathersdk.robot.actuators.robstride.params.warning") as mock_warning:
            func(test_val)
            mock_warning.assert_called_once()


def test_parse_motor_feedback_errors():
    """Test that parse_motor_feedback_errors correctly parses the error bits."""
    __test_parse_bits(RobstrideMotorError._motor_error_bits(), RobstrideMotorError.parse_motor_feedback_errors)


def test_parse_fault_feedback_errors():
    """Test that parse_fault_feedback_errors correctly parses the error bits."""
    __test_parse_bits(RobstrideMotorError._fault_error_bits(), RobstrideMotorError.parse_fault_feedback_errors)


def test_errors_to_int():
    """Test that errors_to_int correctly converts a list of errors to an integer."""
    for r in range(len(RobstrideMotorError) + 1):
        for errs in combinations(RobstrideMotorError, r):
            assert RobstrideMotorError.errors_to_packed_int(errs) == sum(1 << e.value for e in errs)


def test_parse_version():
    assert get_robstride_version("RS01") == RobstrideVersion.RS01
    assert get_robstride_version("rs04") == RobstrideVersion.RS04
    assert get_robstride_version(0) == RobstrideVersion.RS00
    assert get_robstride_version(5) == RobstrideVersion.RS05

    for v in RobstrideVersion:
        assert get_robstride_version(v) == v


def test_create_robstride_motor():
    """Test that the RobstrideMotor can be created."""
    config = RobstrideMotorConfig._test_default(name="test_motor", id=17)
    motor = RobstrideMotor(config, system=None)
    assert motor.config.id == 17
    assert motor.config.name == "test_motor"
    assert motor.config.endpoint == ""
