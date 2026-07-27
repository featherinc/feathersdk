"""Test the virtual Robstride motor simulator."""
import pytest
from feathersdk.robot.actuators.sim.virtual_robstride import *
from feathersdk.robot.actuators.robstride import RobstrideVersion, RobstrideParam, RobstrideOperationCommand, \
    RobstrideMotorMsg, RobstrideMotor, RobstrideCalibrationConfig, RobstrideCalibrationState, RobstrideFeedbackMessageBounds
from feathersdk.robot.actuators.robstride.robstride_motor import RobstrideMotor, RobstrideMotorConfig
from feathersdk.robot.actuators.robstride.params import ROBSTRIDE_DIRECTION_PARAMS, ROBSTRIDE_LOCATION_PARAMS
from feathersdk.robot.actuators.robstride.message_handler import _handle_feedback_message
import time
from feathersdk.comms import get_comms_manager
from ...._testing_utils import RECV_VCAN_MSG_SLEEP, assert_approx_eq, ROBSTRIDE_FLOAT_EPS, ROBSTRIDE_UINT16_EPS
from ....conftest import remove_all_vcan_interfaces, spawn_new_vcans
from feathersdk.robot.actuator_systems import ActuatorSystem, ActuatorSystemConfig
from unittest.mock import patch
from ...actuator_systems.virtual_actuator_system import VirtualActuatorSystem
from feathersdk.utils import tau
from feathersdk.utils.feathertypes import Any, Optional, Generator, Tuple, Literal


class SimpleRobstrideSystemConfig(ActuatorSystemConfig):
    pass

class SimpleRobstrideSystem(ActuatorSystem[SimpleRobstrideSystemConfig]):
    """A simple Robstride system for testing."""
    def __init__(self, config: SimpleRobstrideSystemConfig, vcan_iface: str):
        super().__init__(config)
        for version in RobstrideVersion:
            name = f"m_{version.value}"
            
            motor_config = RobstrideMotorConfig._test_default(
                id=version.value, 
                name=name, 
                version=version, 
                endpoint=vcan_iface,
                angle_range=NumericRange(-tau, tau),
                max_angle_dx=tau,
                max_velocity=6.0,
                max_torque=RobstrideFeedbackMessageBounds.TORQUE_MAP[version].max * 0.6,
                # Note: dividing by moment of inertia. This limits the actual moving acceleration without having to
                # use max_torque or calibration torque_threshold
                max_acceleration=RobstrideFeedbackMessageBounds.TORQUE_MAP[version].max * 0.6 / 0.2,
                compliance_mode_torque_threshold=14.0,
                compliance_mode_max_velocity=10.0,
                calibration_config=RobstrideCalibrationConfig(
                    speed=3.0,
                    torque_threshold=RobstrideFeedbackMessageBounds.TORQUE_MAP[version].max * 0.7,
                    fast_find_speed_mult=1.0,
                    num_tries=1,
                ),
                message_block_timeout=1.0,
            )
            reverse_config = motor_config.model_copy(update={"direction": -1, "name": f"m_{version.value}_rev", "id": version.value + 10})
            for mconf in [motor_config, reverse_config]:
                setattr(self, mconf.name, RobstrideMotor(mconf, self))
                getattr(self, mconf.name)._orig_conf = getattr(self, mconf.name).config.model_copy()

    def _abort_impl(self) -> None:
        pass
    def _initialize(self) -> None:
        pass
    def recalibrate(self) -> None:
        pass


_VIRTUAL_SYSTEM: Optional[VirtualActuatorSystem] = None
"""The virtual actuator system for testing. Will be auto-reset after each test."""


def setup_module() -> None:
    global _VIRTUAL_SYSTEM
    if _VIRTUAL_SYSTEM is not None:
        raise ValueError("Virtual setup already created. Close the previous setup first.")
    
    vcan_iface = spawn_new_vcans(1)[0]
    system = SimpleRobstrideSystem(SimpleRobstrideSystemConfig._test_default(), vcan_iface)
    _VIRTUAL_SYSTEM = VirtualActuatorSystem(system)


def teardown_module() -> None:
    _VIRTUAL_SYSTEM.close()
    get_comms_manager().reset()
    remove_all_vcan_interfaces()


def _reset_state() -> None:
    """Resets the state of the virtual actuator system to the default state."""
    _VIRTUAL_SYSTEM.stop_time_stepping()
    _VIRTUAL_SYSTEM.set_state({
        n: VirtualRobstrideState.default(a.config.version) for n, a in _VIRTUAL_SYSTEM.system.actuators_by_name.items()
    })
    _VIRTUAL_SYSTEM.ping()
    for name, (state, actuator) in _VIRTUAL_SYSTEM.get_full_state().items():
        actuator.config = actuator._orig_conf.model_copy()
        if isinstance(actuator, RobstrideMotor):
            actuator.calibration_state = RobstrideCalibrationState(calibrated=True, calibrated_angle_range=NumericRange(-tau, tau), homing_offset=0.0)


@pytest.fixture(autouse=True)
def _reset_state_before_each_test() -> None:
    _reset_state()


def _get_motor_version(version: RobstrideVersion, reverse: bool = False) -> Tuple[RobstrideVersion, str, RobstrideMotor]:
    motor_name = f"m_{version.value}" + ("_rev" if reverse else "")
    motor = _VIRTUAL_SYSTEM.system.actuators_by_name[motor_name]
    assert isinstance(motor, RobstrideMotor)
    return version, motor_name, motor


def _iter_motor_versions(subset: Literal["normal", "reverse", "all"] = "all") -> Generator[Tuple[RobstrideVersion, str, RobstrideMotor], None, None]:
    """Go through each version and yield the version, motor name, and motor."""
    reverses = [False] if subset == "normal" else [True] if subset == "reverse" else [False, True]
    for version in RobstrideVersion:
        for reverse in reverses:
            yield _get_motor_version(version, reverse)


def test_init_and_step() -> None:
    for name, (state, actuator) in _VIRTUAL_SYSTEM.get_full_state().items():
        exp_state = VirtualRobstrideState.default(actuator.config.version)
        exp_state.last_active_reporting_time = state.last_active_reporting_time
        assert state == exp_state, f"Failed state check for {name}"


def test_read_write_params() -> None:
    eps = ROBSTRIDE_FLOAT_EPS
    
    for version, motor_name, motor in _iter_motor_versions(subset="normal"):
        def _get_changed_val(param: RobstrideParam) -> Any:
            if param == RPS.limit_torque:
                return motor.config.max_torque - 0.1
            if param == RPS.acc_rad:
                return motor.config.max_acceleration - 0.1
            if param == RPS.zero_sta:
                return 1
            if param.range[version].max == 1.0:
                return param.default[version] + 0.5
            return param.default[version] + 1

        # Sending all params
        for param in [p for p in RPS if p.writable]:
            try:
                motor.write_param(param, _get_changed_val(param))
            except Exception as e:
                print(f"Failed to write param {param.name} to {_get_changed_val(param)}: {e}", flush=True)
                raise e
        time.sleep(RECV_VCAN_MSG_SLEEP * 2)
        for param in [p for p in RPS if p.writable]:
            val = _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0].telemetry.get_latest_value(param)
            assert_approx_eq(val, _get_changed_val(param), rel=eps, abs=eps, msg=param.name)

        # Receiving all params
        for param in [p for p in RPS if p.readable]:
            motor.read_param(param)
        time.sleep(RECV_VCAN_MSG_SLEEP * 2)
        for param in [p for p in RPS if p.readable]:
            if param.writable:
                assert_approx_eq(motor.get_param(param), _get_changed_val(param), rel=eps, abs=eps, msg=param.name)
            else:
                assert_approx_eq(motor.get_param(param), param.default[version], rel=eps, abs=eps, msg=param.name)

def test_send_op_command() -> None:
    for version, motor_name, motor in _iter_motor_versions(subset="normal"):
        x = 0.2 * version.value
        op_vals = {"torque": x + 1.2, "angle": x + 1.3, "velocity": x + 1.4, "kp": x + 1.5, "kd": x + 1.6}
        motor.operation_command(**op_vals)
        time.sleep(RECV_VCAN_MSG_SLEEP)

        new_ops = {"max_torque": op_vals["torque"], "target_angle": op_vals["angle"], 
            "max_velocity": op_vals["velocity"], "op_kp": op_vals["kp"], "op_kd": op_vals["kd"]}
        exp_state = VirtualRobstrideState.default(version, **new_ops)
        state = _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0]
        exp_state.last_active_reporting_time = state.last_active_reporting_time
        exp_state.last_host_id = state.last_host_id

        # Some robstride versions have 5000 max kp instead of 500
        eps = ROBSTRIDE_UINT16_EPS if RobstrideOperationCommand.KP_BOUNDS_MAP[version].max <= 600.0 else (ROBSTRIDE_UINT16_EPS * 2.0)
        assert_approx_eq(state, exp_state, rel=eps, abs=eps, msg=f"version {version}")

def test_enable_disable() -> None:
    for _, motor_name, motor in _iter_motor_versions(subset="normal"):
        motor.enable(block=True)
        state = _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0]
        assert state.telemetry.get_latest_value(RPS.mode) == RobstrideMotorMode.Run

        motor.disable(block=True)
        state = _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0]
        assert state.telemetry.get_latest_value(RPS.mode) == RobstrideMotorMode.Reset

def test_get_firmware_version() -> None:
    for version, motor_name, motor in _iter_motor_versions(subset="normal"):
        assert motor._admin.read_current_firmware_version() == default_firmware_version(version)

def test_motor_feedback_frame() -> None:
    for version, motor_name, motor in _iter_motor_versions(subset="normal"):
        state_updates = {
            "errors": set([
                RobstrideMotorError.GridlockOverload,
                RobstrideMotorError.MagneticEncoding,
                RobstrideMotorError.OverTemperature,
                RobstrideMotorError.UnderVoltage,
            ]),
        }
        telemetry_updates = {
            RPS.mode: RobstrideMotorMode.Run,
            RPS.mech_pos: 1.0,
            RPS.mech_vel: 2.0,
            RPS.torque: 3.0,
            RPS.temp: 4.0,
        }
        state = VirtualRobstrideState.default(version, **state_updates)
        _VIRTUAL_SYSTEM.set_state({motor_name: state})
        _VIRTUAL_SYSTEM.update_telemetry(motor_name, telemetry_updates)
        
        motor.trigger_feedback_frame(block=True)

        eps = ROBSTRIDE_FLOAT_EPS
        assert motor.get_param(RPS.mode) == telemetry_updates[RPS.mode]
        assert_approx_eq(motor.get_param(RPS.mech_pos), telemetry_updates[RPS.mech_pos], rel=eps, abs=eps)
        assert_approx_eq(motor.get_param(RPS.mech_vel), telemetry_updates[RPS.mech_vel], rel=eps, abs=eps)
        assert_approx_eq(motor.get_param(RPS.torque), telemetry_updates[RPS.torque], rel=eps, abs=eps)
        assert_approx_eq(motor.get_param(RPS.temp), telemetry_updates[RPS.temp], rel=eps, abs=eps)

        for error in RobstrideMotorError:
            if error in state.errors:
                assert error in RobstrideMotorError.packed_int_to_errors(motor.get_param(RPS.errors))
            else:
                assert error not in RobstrideMotorError.packed_int_to_errors(motor.get_param(RPS.errors))
        assert motor.get_param(RPS.mode) == RobstrideMotorMode.Run  # Because we enabled the motor

def test_send_broadcast_frame() -> None:
    for version, motor_name, motor in _iter_motor_versions(subset="normal"):
        assert motor.get_param(RPS.device_id, default=None) is None
        motor.get_device_id(block=True)
        assert motor.get_param(RPS.device_id) == int.from_bytes(default_broadcast_id(version, motor.config.id), "big")

def test_fault_feedback_frame_and_disable_removes_faults() -> None:
    for version, motor_name, motor in _iter_motor_versions(subset="normal"):
        state = VirtualRobstrideState.default(version, errors=set(list(RobstrideMotorError)))
        _VIRTUAL_SYSTEM.set_state({motor_name: state})
        _VIRTUAL_SYSTEM.step_time(0.001, block=True)
        time.sleep(RECV_VCAN_MSG_SLEEP)

        for error in RobstrideMotorError:
            if error in RobstrideMotorError._fault_error_bits().values():
                assert error in RobstrideMotorError.packed_int_to_errors(motor.get_param(RPS.errors))
            else:
                assert error not in RobstrideMotorError.packed_int_to_errors(motor.get_param(RPS.errors))
        
        # Doing more steps doesn't resent fault feedback
        motor._update_param(RPS.errors, 0)
        for _ in range(5):
            _VIRTUAL_SYSTEM.step_time(0.001)
        _VIRTUAL_SYSTEM.ping()
        
        assert motor.get_param(RPS.errors) == 0

        # We can see the errors on a triggering of feedback frame
        motor.trigger_feedback_frame(block=True)

        state = _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0]
        for error in RobstrideMotorError:
            if error in RobstrideMotorError._motor_error_bits().values():
                assert error in RobstrideMotorError.packed_int_to_errors(motor.get_param(RPS.errors))
            else:
                assert error not in RobstrideMotorError.packed_int_to_errors(motor.get_param(RPS.errors))
        
        # Disabling the motor removes the faults
        motor.disable(clear_faults=True, block=True)
        state = _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0]
        assert state.errors == set()

@pytest.mark.parametrize("version", RobstrideVersion)
def test_set_active_reporting(version: RobstrideVersion) -> None:
    n_steps = 5

    # Mock function to capture arguments
    mock_calls = []
    def mock_fb_handler(motor, data, e_byte, msg_op, timestamp):
        if msg_op in [RobstrideMotorMsg.SetMotorActiveReporting, RobstrideMotorMsg.MotorFeedback]:
            mock_calls.append({'motor': motor, 'data': data, 'e_byte': e_byte, 'msg_op': msg_op, 'timestamp': timestamp})
        _handle_feedback_message(motor, data, e_byte, msg_op, timestamp)

    with patch('feathersdk.robot.actuators.robstride.message_handler._handle_feedback_message', mock_fb_handler):
        version, motor_name, motor = _get_motor_version(version, reverse=False)

        # Turn on active reporting
        motor.set_active_reporting(True, scan_time_ms=10, block=True)
        state = _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0]
        assert state.active_reporting
        assert len(mock_calls) == 2  # We both write epscan_time and then set active reporting, both send feedback
    
        for i in range(n_steps):
            time.sleep(0.015)
            _VIRTUAL_SYSTEM.step_time(0.001, block=True)
            time.sleep(RECV_VCAN_MSG_SLEEP)
            assert len(mock_calls) == i + 3  # Include the set_active_reporting call
    
        # Turn off active reporting
        motor.set_active_reporting(False, block=True)
        state = _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0]
        assert not state.active_reporting
        
        time.sleep(0.015)
        for _ in range(n_steps):
            _VIRTUAL_SYSTEM.step_time(0.001, block=False)
        _VIRTUAL_SYSTEM.ping()
    
        assert len(mock_calls) == n_steps + 4  # Include both the set_active_reporting calls (2x frames per)

        # Active reporting with a longer scan time
        scan_time_ms = RECV_VCAN_MSG_SLEEP * 5 * 1000
        mock_calls.clear()

        motor.set_active_reporting(True, scan_time_ms=scan_time_ms, block=True)

        _VIRTUAL_SYSTEM.step_time(0.001, block=True)
        assert len(mock_calls) == 2
        time.sleep(scan_time_ms * 0.001 / 10)
        _VIRTUAL_SYSTEM.step_time(0.001, block=True)
        time.sleep(RECV_VCAN_MSG_SLEEP)
        assert len(mock_calls) == 2

        time.sleep(scan_time_ms * 0.001)
        _VIRTUAL_SYSTEM.step_time(0.001, block=True)
        time.sleep(RECV_VCAN_MSG_SLEEP)
        assert len(mock_calls) == 3

def test_zero_position() -> None:
    for _, motor_name, motor in _iter_motor_versions(subset="normal"):
        _VIRTUAL_SYSTEM.update_telemetry(motor_name, {RPS.mech_pos: 1.0})
        assert _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0].telemetry.get_latest_value(RPS.mech_pos) == 1.0
        motor.zero_position(block=True)
        assert _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0].telemetry.get_latest_value(RPS.mech_pos) == 0.0


def test_motor_sends_broadcast_on_startup() -> None:
    for version, _, motor in _iter_motor_versions(subset="normal"):
        motor._update_param(RPS.device_id, 0)
    
    _VIRTUAL_SYSTEM.step_time(0.001, block=True)
    time.sleep(RECV_VCAN_MSG_SLEEP)

    for version, _, motor in _iter_motor_versions(subset="normal"):
        expected = int.from_bytes(default_broadcast_id(version, motor.config.id), "big")
        assert motor.get_param(RPS.device_id) == expected


def test_write_all_param_defaults() -> None:
    for version, motor_name, motor in _iter_motor_versions(subset="normal"):
        custom_value = 3
        for param in RPS:
            motor._update_param(param, custom_value)
        _VIRTUAL_SYSTEM.update_telemetry(motor_name, {p: custom_value for p in RPS if p.writable})

        old_torque = motor.config.max_torque
        old_acceleration = motor.config.max_acceleration
        try:
            object.__setattr__(motor.config, "max_torque", 100.0)
            object.__setattr__(motor.config, "max_acceleration", 100.0)
            motor._admin.write_all_param_defaults()
        finally:
            object.__setattr__(motor.config, "max_torque", old_torque)
            object.__setattr__(motor.config, "max_acceleration", old_acceleration)

        state = _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0]
        for param in [p for p in RPS if p.writable]:
            assert_approx_eq(param.default[version], state.telemetry.get_latest_value(param), msg=param.name)


def test_get_limits() -> None:
    for version, _, motor in _iter_motor_versions(subset="normal"):
        limits = motor._admin.get_limits()
        for key, value in limits.items():
            param = RPS.get_param_from_name(key)
            assert_approx_eq(value[0], param.range[version].min)
            assert_approx_eq(value[1], param.range[version].max)
            motor.read_param(param)

        time.sleep(RECV_VCAN_MSG_SLEEP * 2)

        for key, value in limits.items():
            assert_approx_eq(motor.get_param(param), param.default[version], msg=f"param: {key}")


def test_reverse_direction() -> None:
    """Test a robstride motor with direction=-1"""
    # Make sure we didn't change these values, and if so, make sure we don't need to update this test
    assert ROBSTRIDE_DIRECTION_PARAMS == set([RPS.torque, RPS.mech_pos, RPS.mech_vel, RPS.spd_ref, RPS.loc_ref])

    eps = ROBSTRIDE_UINT16_EPS

    # For each of these tests, the motor should read/write the negative value of the param that the user would se
    for version, motor_name, motor in _iter_motor_versions(subset="reverse"):
        assert motor.config.direction == -1

        for mult in [1.0, -1.0]:  # Try sending both positive and negative values
            for param in ROBSTRIDE_DIRECTION_PARAMS:
                if param.writable:
                    motor.write_param(param, mult * 0.7, block=True)
                    motor_val = _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0].telemetry.get_latest_value(param)
                    assert_approx_eq(motor_val, -mult * 0.7, rel=eps, abs=eps, msg=param.name)
                    assert_approx_eq(motor.read_param(param, block=True), mult * 0.7, rel=eps, abs=eps)
                else:
                    # Check the params needed trigger_feedback_frame()
                    _VIRTUAL_SYSTEM.update_telemetry(motor_name, {param: mult * 1.4}, block=True)
                    motor.trigger_feedback_frame(block=True)
                    assert_approx_eq(motor.get_param(param), -mult * 1.4, rel=eps, abs=eps, msg=param.name)


def test_homing_offset() -> None:
    # Make sure we didn't change these values, and if so, make sure we don't need to update this test
    assert ROBSTRIDE_LOCATION_PARAMS == set([RPS.mech_pos, RPS.loc_ref])

    for reverse in [False, True]:  # Try with both forward and reverse directions
        for version, motor_name, motor in _iter_motor_versions(subset="reverse" if reverse else "normal"):
            assert motor.config.direction == (-1 if reverse else 1)

            for offset in [0.0, 3.2, -1.8]:
                object.__setattr__(motor.calibration_state, "homing_offset", offset)

                # Check the params that can be written. Our offset is made to be subtracted from user values
                for param in ROBSTRIDE_LOCATION_PARAMS:
                    m = -1 if reverse and param in ROBSTRIDE_DIRECTION_PARAMS else 1

                    if param.writable:
                        motor.write_param(param, 0.7, block=True)
                        expected_val = m * (0.7 + offset)
                        motor_val = _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0].telemetry.get_latest_value(param)
                        assert_approx_eq(motor_val, expected_val, rel=ROBSTRIDE_FLOAT_EPS, abs=ROBSTRIDE_FLOAT_EPS, msg=param.name)
                        assert_approx_eq(motor.read_param(param, block=True), 0.7, rel=ROBSTRIDE_FLOAT_EPS, abs=ROBSTRIDE_FLOAT_EPS, msg=param.name)
                    else:
                        _VIRTUAL_SYSTEM.update_telemetry(motor_name, {param: m * (0.7 + offset)}, block=True)
                        motor.trigger_feedback_frame(block=True)
                        assert_approx_eq(motor.get_param(param), 0.7, rel=ROBSTRIDE_FLOAT_EPS, abs=ROBSTRIDE_FLOAT_EPS, msg=param.name)


#NOTE: These tests take a long time. I've run them on all versions and they've passed. Gonna leave it as just 1 for now
#@pytest.mark.parametrize("version", RobstrideVersion)
@pytest.mark.parametrize("version", [RobstrideVersion.RS04])
@pytest.mark.parametrize("reverse", [False, True])
def test_calibrate_motor_no_offset(version: RobstrideVersion, reverse: bool) -> None:
    version, motor_name, motor = _get_motor_version(version, reverse=reverse)

    object.__setattr__(motor.config, "requires_calibration", True)
    _VIRTUAL_SYSTEM.set_state({motor_name: VirtualRobstrideState.default(version, hard_stop_range=motor.config.angle_range)})
    _VIRTUAL_SYSTEM.start_time_stepping()
    motor.write_param(RPS.loc_kp, 6.0, block=True)
    
    motor._calibrate(allow_load=False)
    
    assert motor.get_param(RPS.mode) == RobstrideMotorMode.Reset  # Motor should be disabled after calibration
    assert motor.calibration_state.calibrated
    # Assumes we start at mech_pos=0.0
    assert_approx_eq(motor.calibration_state.homing_offset, 0.0, rel=ROBSTRIDE_FLOAT_EPS, abs=ROBSTRIDE_FLOAT_EPS)
    assert motor.calibration_state.calibration_time is not None


#NOTE: These tests take a long time. I've run them on all versions and they've passed. Gonna leave it as just 1 for now
#@pytest.mark.parametrize("version", RobstrideVersion)
@pytest.mark.parametrize("version", [RobstrideVersion.RS02])
@pytest.mark.parametrize("reverse", [False, True])
def test_calibrate_motor_with_offset(version: RobstrideVersion, reverse: bool) -> None:
    version, motor_name, motor = _get_motor_version(version, reverse=reverse)
    for offset in [3.2, -1.8]:
        motor.calibration_state = RobstrideCalibrationState(calibrated=True, calibrated_angle_range=NumericRange(-tau, tau), homing_offset=0.0)
        object.__setattr__(motor.config, "requires_calibration", True)

        new_hard_stop_range = motor.config.angle_range + offset
        _VIRTUAL_SYSTEM.stop_time_stepping()
        _VIRTUAL_SYSTEM.update_telemetry(motor_name, {RPS.mech_pos: offset})
        _VIRTUAL_SYSTEM.set_state({motor_name: VirtualRobstrideState.default(version, hard_stop_range=new_hard_stop_range)})
        _VIRTUAL_SYSTEM.start_time_stepping()
        motor._calibrate(allow_load=False)
        
        m = -1 if reverse else 1
        assert motor.get_param(RPS.mode) == RobstrideMotorMode.Reset  # Motor should be disabled after calibration
        assert motor.calibration_state.calibrated
        assert_approx_eq(motor.calibration_state.homing_offset, m * offset, rel=ROBSTRIDE_FLOAT_EPS, abs=ROBSTRIDE_FLOAT_EPS)
        assert motor.calibration_state.calibration_time is not None

        tol = motor.config.calibration_config.homing_tolerance_rads
        assert 0 < tol <= 1e-2
        assert_approx_eq(motor.read_param(RPS.mech_pos, block=True), 0.0, abs=tol)
        motor_mech_pos = _VIRTUAL_SYSTEM.get_motor_state(motor_name, timeout=0.1)[0].telemetry.get_latest_value(RPS.mech_pos)
        assert_approx_eq(motor_mech_pos, offset, abs=tol)
