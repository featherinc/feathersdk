import time
from feathersdk.configs import PyDFrozenBaseModel, PyDField, pyd_model_validator, testdef
from feathersdk.utils import NumericRange, currtime, tau, pi, try_log_exc, timediff, format_exc, deg2rad
from feathersdk.utils.feathertypes import TYPE_CHECKING
from .params import RobstrideRunMode
from feathersdk.utils.feathertypes import Self, Tuple, Literal
from feathersdk.logging import debug, error


if TYPE_CHECKING:
    from feathersdk.robot.actuators.robstride.robstride_motor import RobstrideMotor


class RobstrideCalibrationError(Exception):
    """Raised when a calibration error occurs."""


class RobstrideCalibrationState(PyDFrozenBaseModel):
    """The calibration state of a robstride motor."""
    calibrated: bool = PyDField(default=True)
    """Whether the motor is calibrated."""
    calibrated_angle_range: NumericRange = PyDField(default=NumericRange(-tau, tau))
    """The true calibrated angle range of the motor. Accounts for slight variations in hard stop distances."""
    homing_offset: float = PyDField(ge=-4 * pi, le=4 * pi, default=0)
    """The offset to add to our position commands when sending to the motor. IE: if the motor is physically at 
       `homing_offset` radians, then we consider it to be at 0 radians."""
    calibration_time: float = PyDField(init=False, default_factory=currtime)
    """The system time when the calibration was performed."""


class RobstrideCalibrationConfig(PyDFrozenBaseModel):
    """Config for finding the limits of a actuator."""
    speed: float = PyDField(ge=0.05, le=pi, **testdef(0.1))
    """The speed in radians per second to move the actuators while exploring the limits."""
    torque_threshold: float = PyDField(ge=1.0, le=100.0, **testdef(4.5))
    """We assume the limit is reached when the torque is greater than this value."""
    num_tries: int = PyDField(ge=1, le=10, default=2)
    """Number of times to attempt calibration if the range is not valid."""
    torque_limit_timeout: float = PyDField(gt=0.0, le=60.0, default=30.0)
    """The timeout in seconds to wait for the motor to reach the torque limit."""
    step_time: float = PyDField(ge=0.05, le=0.05, default=0.02)
    """Every this much time in seconds, we read the torque and angle and check if the limit is reached."""
    fast_find_speed_mult: float = PyDField(ge=1.0, le=5.0, default=1.0)
    """After finding the first limit, we can move faster for most of the expected distance until other limit to speed up
       calibration. We start at `speed * fast_find_speed_mult` then decrease to `speed` by 80% of expected distance"""
    abs_range_tolerance: float = PyDField(ge=0, le=deg2rad(7), default=deg2rad(2))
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
    allow_load_calibration: bool = PyDField(default=False)
    """Whether to allow loading calibration state from file."""

    @pyd_model_validator(mode='after')
    def validate_max_target_distance_and_fast_speed_mult(self) -> Self:
        msg = f"Check {self.__class__.__name__} docs for correct values!"
        NumericRange(self.speed, pi) \
            .assert_in_range(self.fast_find_speed_mult * self.speed, obj_name="fast_find_speed_mult * speed", 
                             msg=f"{msg}. Max speed is {pi} rad/s")
        return self


def _move_to_limit(motor: 'RobstrideMotor', cconf: RobstrideCalibrationConfig, direction: Literal[-1, 1]) -> float:
    """Move the motor all the way to one direction until reaching torque limit.
    
    Args:
        motor: the motor to calibrate.
        direction: the direction to move the motor in. 1 for clockwise, -1 for counterclockwise.
    """
    try:
        max_distance = motor.config.angle_range.span() * 1.1  # Add extra room in case physical range is larger
        start_pos = motor.read_param(motor.PARAM_SET.mech_pos, block=True)

        # Start moving in the correct direction
        # NOTE: be weary of changing the order of these commands! Can't set target position until after run mode, EG.
        motor.set_limit_torque(motor.config.max_torque * 0.8, block=True)
        motor.set_run_mode(RobstrideRunMode.Position, block=True)
        motor.enable(block=True)
        motor.set_target_position(start_pos + direction * max_distance, block=True)
        motor.set_target_velocity(cconf.speed, block=True)

        debug(f"Calibrate motor [{motor.config.name}]: starting move to limit `{direction}` from position {start_pos}")

        # Wait for us to reach the torque limit
        start_time = currtime()
        while True:
            if timediff(start_time) > cconf.torque_limit_timeout:
                raise RobstrideCalibrationError(f"Failed to reach torque limit for motor \"{motor.config.name}\" after "
                                                f"{cconf.torque_limit_timeout} seconds.")
            
            motor.trigger_feedback_frame(block=True)
            
            # Check if we've reached the torque limit. Make sure we've moved at least a small amount of time so we don't
            # instantly stop from previous torque limit. Wait for a short time to settle our position, then move
            # slightly away from the torque limit smoothly.
            if abs(motor.get_param(motor.PARAM_SET.torque)) >= cconf.torque_threshold and timediff(start_time) > 0.1:
                time.sleep(0.1)
                curr_pos = motor.read_param(motor.PARAM_SET.mech_pos, block=True)
                new_target = curr_pos - direction * 0.1 * motor.config.angle_range.span()

                debug(f"Calibrate motor [{motor.config.name}]: reached torque lim at {curr_pos}, moving to un-torque: {new_target}")

                motor.set_target_position(new_target, block=True)
                motor.set_target_velocity(cconf.speed, block=True)
                motor.await_param(motor.PARAM_SET.mech_pos, new_target, cconf.homing_tolerance_rads, check_errors=True,
                                  torque_limit=None, timeout=cconf.torque_limit_timeout)
                break
            
            # Sleep a little bit to not overload the CAN bus
            time.sleep(1.0 / cconf.operating_frequency)
    except:
        debug(f"Calibrate motor [{motor.config.name}]: had exception: {format_exc()}")
        motor.disable(block=True)
        raise
    
    return curr_pos


def _calibrate_and_home(motor: 'RobstrideMotor', cconf: RobstrideCalibrationConfig) -> Tuple[NumericRange, float]:
    """Calibrate the motor and move to home position."""
    # Move to right to find limit. Move quickly left 80% of the way, then slowly left to find other limit
    right_pos = _move_to_limit(motor, cconf, direction=1)

    fast_find_pos = right_pos - motor.config.angle_range.span() * 0.7
    debug(f"Calibrate motor [{motor.config.name}]: moving to fast find position - {fast_find_pos}")
    motor.set_target_position(fast_find_pos, block=True)
    motor.set_target_velocity(cconf.speed * cconf.fast_find_speed_mult, block=True)
    motor.await_param(motor.PARAM_SET.mech_pos, fast_find_pos, cconf.homing_tolerance_rads, check_errors=True,
                      torque_limit=cconf.torque_threshold * 1.3, timeout=cconf.torque_limit_timeout)
    
    left_pos = _move_to_limit(motor, cconf, direction=-1)
    angle_range = NumericRange(left_pos, right_pos)

    # Check the range is valid
    exp_range = motor.config.angle_range.span()
    tol_range = NumericRange(exp_range - cconf.abs_range_tolerance, exp_range + cconf.abs_range_tolerance)
    debug(f"Calibrate motor [{motor.config.name}]: tolerance range: {tol_range}, span: "
          f"{motor.config.angle_range.span()}, found range: {angle_range.span()}")
    tol_range.assert_in_range(angle_range.span(), obj_name="found range", msg=f"Range outside tolerance: {angle_range}")

    # Calculate new homing offset
    # TODO: figure out if we want to use pct or dist for the homing position
    pct_through = (-motor.config.angle_range.min) / motor.config.angle_range.span()
    new_homing_pos_pct = pct_through * angle_range.span() + angle_range.min
    new_homing_pos_dist = angle_range.min - motor.config.angle_range.min

    homing_offset = new_homing_pos_dist + cconf.manual_offset
    return NumericRange(left_pos, right_pos), homing_offset


def calibrate_robstride_motor(motor: 'RobstrideMotor', home: bool = True) -> None:
    """Calibrate a robstride motor."""
    cconf = motor.config.calibration_config
    debug(f"Calibrate motor [{motor.config.name}]: starting calibration using config - {cconf}, "
          f"\n\t direction: {motor.config.direction}")

    # Initialize the motor to a known state
    motor._in_calibration = True
    motor._skip_write_param_checks = True
    motor._write_default_params()
    motor.calibration_state = RobstrideCalibrationState(calibrated=False, homing_offset=0.0)

    curr_pos = motor.read_param(motor.PARAM_SET.mech_pos, block=True)
    debug(f"Calibrate motor [{motor.config.name}]: wrote default params. Current position: {curr_pos}")

    # Attempt to calibrate the motor
    try:
        for try_idx in range(cconf.num_tries):
            with try_log_exc(msg=f"Failed calibrate motor \"{motor.config.name}\" on try {try_idx + 1}", log_level="error"):
                angle_range, homing_offset = _calibrate_and_home(motor, cconf)

                # Alter the original angle range to have the same total range as the found range
                side_diff = abs(angle_range.span() - motor.config.angle_range.span()) / 2

                # Update the calibration state with new data. Moves the allowed angle range to account for slightly
                # larger/smaller range due to differences in hard stops, as well as the shift by the homing offset.
                motor._set_calibration_state(RobstrideCalibrationState(
                    calibrated=True, 
                    calibrated_angle_range=NumericRange(
                        motor.config.angle_range.min - side_diff, 
                        motor.config.angle_range.max + side_diff
                    ),
                    homing_offset=homing_offset,
                ))

                if home:
                    debug(f"Calibrate motor [{motor.config.name}]: moving to home position 0")
                    motor.set_target_velocity(cconf.speed * cconf.fast_find_speed_mult, block=True)
                    motor.set_target_position(0, block=True)
                    motor.await_param(motor.PARAM_SET.mech_pos, 0, cconf.homing_tolerance_rads, check_errors=True,
                                      torque_limit=None, timeout=cconf.torque_limit_timeout)
                break
        else:
            raise RobstrideCalibrationError(f"Failed to calibrate motor \"{motor.config.name}\" after "
                                            f"{cconf.num_tries} tries.")
    except:
        if cconf.freeze_on_failed_calibration:
            motor.set_run_mode(RobstrideRunMode.Position, block=True)
            motor.enable(block=True)
            position = motor.read_param(motor.PARAM_SET.mech_pos, block=True)
            motor.set_target_position(position, block=True)

            error(f"Failed to calibrate motor [{motor.config.name}]. Waiting in current position:\n {format_exc()}")
            try:
                time.sleep(1000000000.0)
            except KeyboardInterrupt:
                pass
        
        raise
        
    # Finish the calibration and put motor back into a disabled state
    motor.disable(block=True)
    motor._in_calibration = False
    motor._skip_write_param_checks = False
    debug(f"Calibrate motor [{motor.config.name}]: finished calibration")
