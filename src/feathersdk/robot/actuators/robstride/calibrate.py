import time
from feathersdk.configs import PyDBaseModel, PyDField, TEST_DEFAULT, pyd_model_validator
from feathersdk.utils import currtime, tau, pi, try_log_exc, timediff, format_exc, deg2rad, assert_in_range, range_span
from feathersdk.utils.feathertypes import TYPE_CHECKING
from feathersdk.quill_defs.python_qdefs.robstride_qdef import RobRunMode, ROB_PARAMS
from feathersdk.utils.feathertypes import Self, Tuple, Literal
from feathersdk.logging import debug, error, info


if TYPE_CHECKING:
    from feathersdk.robot.actuators.robstride.robstride_motor import RobstrideMotor


class RobstrideCalibrationError(Exception):
    """Raised when a calibration error occurs."""


class RobstrideCalibrationState(PyDBaseModel):
    """The calibration state of a robstride motor."""
    calibrated: bool = PyDField(default=True)
    """Whether the motor is calibrated."""
    calibrated_angle_range: Tuple[float, float] = PyDField(default=(-tau, tau))
    """The true calibrated angle range (min_angle, max_angle) of the motor. Accounts for slight variations in hard stop
       distances."""
    homing_offset: float = PyDField(ge=-4 * pi, le=4 * pi, default=0)
    """The offset to add to our position commands when sending to the motor. IE: if the motor is physically at 
       `homing_offset` radians, then we consider it to be at 0 radians."""
    calibration_time: float = PyDField(init=False, default_factory=currtime)
    """The system time when the calibration was performed."""


class RobstrideCalibrationConfig(PyDBaseModel):
    """Config for finding the limits of a actuator."""
    speed: float = PyDField(ge=0.05, le=pi, json_schema_extra={TEST_DEFAULT: 0.1})
    """The speed in radians per second to move the actuators while exploring the limits."""
    torque_threshold: float = PyDField(ge=1.0, le=100.0, json_schema_extra={TEST_DEFAULT: 4.5})
    """We assume the limit is reached when the torque is greater than this value."""
    num_tries: int = PyDField(ge=1, le=10, default=2)
    """Number of times to attempt calibration if the range is not valid."""
    torque_limit_timeout: float = PyDField(gt=0.0, le=60.0, default=30.0)
    """The timeout in seconds to wait for the motor to reach the torque limit."""
    step_time: float = PyDField(ge=0.005, le=0.050, default=0.020)
    """Every this much time in seconds, we read the torque and angle and check if the limit is reached."""
    fast_find_speed_mult: float = PyDField(ge=1.0, le=5.0, default=1.0)
    """After finding the first limit, we can move faster for most of the expected distance until other limit to speed up
       calibration. We start at `speed * fast_find_speed_mult` then decrease to `speed` by 80% of expected distance"""
    abs_range_tolerance: float = PyDField(ge=0, le=deg2rad(7), default=deg2rad(4))
    """Max absolute difference between the expected range and the found range to be considered valid."""
    homing_tolerance_rads: float = PyDField(ge=0, le=2 * pi, default=0.01)
    """Tolerance for the motor to be considered homed. Radians above and below to allow"""
    operating_frequency: float = PyDField(ge=0.0, le=300.0, default=100.0)
    """How often to check motor state while calibrating in Hz."""
    manual_offset: float = PyDField(ge=-tau, le=tau, default=0)
    """A manual offset to add to the homing position in radians. This can be used if the hard stops asymmetric enough
       that we need to manually shift the offset to be in the desired position."""
    freeze_on_failed_calibration: bool = PyDField(default=False)
    """Whether to freeze the motor in the current position if the calibration fails. Otherwise disable."""

    @pyd_model_validator(mode='after')
    def validate_max_target_distance_and_fast_speed_mult(self) -> Self:
        msg = f"Check {self.__class__.__name__} docs for correct values!"
        assert_in_range(self.fast_find_speed_mult * self.speed, (self.speed, pi), 
                        obj_name="fast_find_speed_mult * speed", msg=f"{msg}. Max speed is {pi} rad/s")
        return self


def _move_to_limit(motor: 'RobstrideMotor', cconf: RobstrideCalibrationConfig, direction: Literal[-1, 1]) -> float:
    """Move the motor all the way to one direction until reaching torque limit.
    
    Args:
        motor: the motor to calibrate.
        direction: the direction to move the motor in. 1 for clockwise, -1 for counterclockwise.
    """
    try:
        angle_span = motor.config.angle_range[1] - motor.config.angle_range[0]
        max_distance = angle_span * 1.1  # Add extra room in case physical range is larger
        start_pos = motor.read_param_await(ROB_PARAMS.FB_POSITION)

        # Start moving in the correct direction
        # NOTE: be weary of changing the order of these commands! Can't set target position until after run mode, EG.
        motor.set_limit_torque(motor.config.max_torque * 0.8, block=True, check=True)
        motor.set_run_mode(RobRunMode.POSITION_PP, block=True, check=True)
        motor.enable(block=True)
        motor.set_target_position(start_pos + direction * max_distance, block=True, check=True)
        motor.set_target_velocity(cconf.speed, block=True, check=True)

        debug(f"Calibrate motor [{motor.config.name}]: starting move to limit `{direction}` from position {start_pos}")

        # Wait for us to reach the torque limit
        start_time = currtime()
        while True:
            if timediff(start_time) > cconf.torque_limit_timeout:
                raise RobstrideCalibrationError(f"Failed to reach torque limit for motor \"{motor.config.name}\" after "
                                                f"{cconf.torque_limit_timeout} seconds.")
            
            motor.trigger_feedback_frame(block=True)
            debug(f"Calibrate motor [{motor.config.name}]: torque: "
                  f"{motor.telemetry.get_latest_value(ROB_PARAMS.FB_TORQUE)} Nm")
            
            # Check if we've reached the torque limit. Make sure we've moved at least a small amount of time so we don't
            # instantly stop from previous torque limit. Wait for a short time to settle our position, then move
            # slightly away from the torque limit smoothly.
            latest_torque = motor.telemetry[ROB_PARAMS.FB_TORQUE, -1]
            if abs(latest_torque) >= cconf.torque_threshold and timediff(start_time) > 0.1:
                time.sleep(0.1)
                curr_pos = motor.read_param_await(ROB_PARAMS.FB_POSITION)
                new_target = curr_pos - direction * 0.1 * angle_span

                debug(f"Calibrate motor [{motor.config.name}]: reached torque lim at {curr_pos}, moving to un-torque: {new_target}")

                motor.set_target_position(new_target, block=True, check=True)
                motor.set_target_velocity(cconf.speed, block=True, check=True)
                motor.await_param(ROB_PARAMS.FB_POSITION, new_target, cconf.homing_tolerance_rads, check_errors=True,
                                  torque_limit=None, timeout=cconf.torque_limit_timeout)
                break
            
            # Sleep a little bit to not overload the CAN bus
            time.sleep(1.0 / cconf.operating_frequency)
    except:
        debug(f"Calibrate motor [{motor.config.name}]: had exception: {format_exc()}")
        motor.disable(block=True)
        raise
    
    return curr_pos


def _calibrate_and_home(motor: 'RobstrideMotor', cconf: RobstrideCalibrationConfig) -> Tuple[float, float, float]:
    """Calibrate the motor and move to home position."""
    # Move to right to find limit. Move quickly left 80% of the way, then slowly left to find other limit
    right_pos = _move_to_limit(motor, cconf, direction=1)

    angle_span = range_span(motor.config.angle_range)
    fast_find_pos = right_pos - angle_span * 0.7
    debug(f"Calibrate motor [{motor.config.name}]: moving to fast find position - {fast_find_pos}")
    motor.set_target_position(fast_find_pos, block=True, check=True)
    motor.set_target_velocity(cconf.speed * cconf.fast_find_speed_mult, block=True, check=True)
    motor.await_param(ROB_PARAMS.FB_POSITION, fast_find_pos, cconf.homing_tolerance_rads, check_errors=True,
                      torque_limit=cconf.torque_threshold * 1.3, timeout=cconf.torque_limit_timeout)
    
    left_pos = _move_to_limit(motor, cconf, direction=-1)

    # Check the range is valid
    found_range = (left_pos, right_pos)
    found_span = range_span(found_range)
    tol_range = (angle_span - cconf.abs_range_tolerance, angle_span + cconf.abs_range_tolerance)
    debug(f"Calibrate motor [{motor.config.name}]: tolerance range: {tol_range}, config angle span: "
          f"{angle_span}, found range: {found_range} (span: {found_span})")
    assert_in_range(found_span, tol_range, obj_name="found range", msg=f"Range outside tolerance: {found_range}")

    # Calculate new homing offset
    homing_offset = (left_pos - motor.config.angle_range[0]) + cconf.manual_offset
    return left_pos, right_pos, homing_offset


def calibrate_robstride_motor(motor: 'RobstrideMotor', home: bool = True) -> None:
    """Calibrate a robstride motor."""
    cconf = motor.config.calibration_config
    info(f"Beginning calibration of motor [{motor.config.name}]")
    debug(f"[{motor.config.name}]: calibration config - {cconf}")

    # Initialize the motor to a known state
    motor._in_calibration = True
    motor.set_skip_write_param_checks(True)
    try:
        motor._write_default_params()
        motor.calibration_state = RobstrideCalibrationState(calibrated=False, homing_offset=0.0)

        curr_pos = motor.read_param(ROB_PARAMS.FB_POSITION, block=True)
        debug(f"Calibrate motor [{motor.config.name}]: wrote default params. Current position: {curr_pos}")

        # Attempt to calibrate the motor
        try:
            for try_idx in range(cconf.num_tries):
                err = f"Failed calibrate motor \"{motor.config.name}\" on try {try_idx + 1}"
                with try_log_exc(msg=err, log_level="error"):
                    left_pos, right_pos, homing_offset = _calibrate_and_home(motor, cconf)

                    # Alter the original angle range to have the same total range as the found range.
                    found_span = range_span((left_pos, right_pos))
                    side_diff = (found_span - range_span(motor.config.angle_range)) / 2

                    # Update the calibration state with new data. Moves the allowed angle range to account for slightly
                    # larger/smaller range due to differences in hard stops, as well as the shift by the homing offset.
                    motor._set_calibration_state(RobstrideCalibrationState(
                        calibrated=True, 
                        calibrated_angle_range=(
                            motor.config.angle_range[0] - side_diff, 
                            motor.config.angle_range[1] + side_diff
                        ),
                        homing_offset=homing_offset,
                    ))

                    if home:
                        debug(f"Calibrate motor [{motor.config.name}]: moving to home position 0")
                        motor.set_target_velocity(cconf.speed * cconf.fast_find_speed_mult, block=True, check=True)
                        motor.set_target_position(0, block=True, check=True)
                        motor.await_param(ROB_PARAMS.FB_POSITION, 0, cconf.homing_tolerance_rads, check_errors=True,
                                          torque_limit=None, timeout=cconf.torque_limit_timeout)
                    break
            else:
                raise RobstrideCalibrationError(f"Failed to calibrate motor \"{motor.config.name}\" after "
                                                f"{cconf.num_tries} tries.")
        except:
            if cconf.freeze_on_failed_calibration:
                motor.set_run_mode(RobRunMode.POSITION_PP, block=True, check=True)
                motor.enable(block=True)
                motor.set_target_position(motor.read_param_await(ROB_PARAMS.FB_POSITION), block=True, check=True)

                error(f"Failed to calibrate motor [{motor.config.name}]. Waiting in current position:\n {format_exc()}")
                try:
                    time.sleep(1000000000.0)
                except KeyboardInterrupt:
                    pass
            
            raise
            
        # Finish the calibration and put motor back into a disabled state (only when we home the motor though)
        if home:
            motor.disable(block=True)
        debug(f"Calibrate motor [{motor.config.name}]: finished calibration")
    finally:
        motor._in_calibration = False
        motor.set_skip_write_param_checks(False)
