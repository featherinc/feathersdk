from contextlib import suppress
from feathersdk.utils import currtime, make_exception_pickleable, FeatherTime, NumericRange, tau, exponential_timeout
from feathersdk.utils.feathertypes import *
from feathersdk.robot.actuators import Motor, MotorConfig, UnsafeCommandError, ComplianceModeConfig
from feathersdk.configs import PyDField, pyd_model_validator, testdef
from .admin import RobstrideAdminControl
from .params import *
from .calibrate import RobstrideCalibrationState, RobstrideCalibrationConfig, calibrate_robstride_motor
from feathersdk.logging import warning, info, debug


if TYPE_CHECKING:
    from feathersdk.robot.actuator_systems.actuator_system import ActuatorSystem


CHECKED_PARAM_TOLERANCE = 0.01
"""Tolerance for checked parameter values. Some Robstride params are truncated to 16 bits, so they're not perfect"""

# Arrays of bytes. Noticably faster in tests to use this globally instead of building it on the fly
_ZB6 = bytes([0] * 6)
_ZB2 = bytes([0] * 2)


@make_exception_pickleable
class IncompatibleRobstrideMotorModeError(Exception):
    """Raised when attempting to command a motor with an incompatible run mode."""
    def __init__(self, motor: 'RobstrideMotor', exp_mode: RobstrideRunMode):
        curr_mode = motor.get_param(motor.PARAM_SET.run_mode)
        msg = f"Motor \"{motor.config.name}\" is not in the correct run mode. Use `motor.set_run_mode()` to switch " \
              f"to `{exp_mode.name}` mode first. Current mode: `{curr_mode}`."
        super().__init__(msg)


class RobstrideMotorConfig(MotorConfig, ComplianceModeConfig):
    """Configuration for a Robstride motor."""
    version: RobstrideVersion = PyDField(**testdef(RobstrideVersion.RS01))
    """The version of the Robstride motor. See `RobstrideVersion`"""
    direction: Literal[1, -1] = PyDField(**testdef(1))
    """The direction of the motor. 1 for clockwise, -1 for counterclockwise, as seen with the motor's shaft pointing
       towards you."""
    max_angle_dx: float = PyDField(gt=0, le=tau, **testdef(1.1))
    """The maximum allowed angle change in motor position before triggering compliance mode."""
    max_torque: float = PyDField(gt=0, lt=1000, **testdef(1.1))
    """The maximum allowed torque the motor can apply in Newtons-meters."""
    max_velocity: float = PyDField(gt=0, lt=1000, **testdef(1.1))
    """The maximum allowed velocity the motor can apply in radians per second."""
    max_acceleration: float = PyDField(gt=0, lt=1000, **testdef(1.1))
    """The maximum allowed acceleration the motor can apply in radians per second squared."""
    angle_range: NumericRange = PyDField(**testdef(NumericRange(-tau, tau)))
    """The expected total angle range of the actuator in radians."""
    calibration_config: RobstrideCalibrationConfig
    """The config for calibrating the motor."""
    calibration_timeout: float = PyDField(ge=0.0, le=120.0, default=20.0)
    """The timeout in seconds to wait for the motor to fully calibrate."""
    message_block_timeout: float = PyDField(gt=0.0, le=10.0, default=0.3)
    """The timeout in seconds to wait for a message to be sent to the motor when blocking."""
    message_send_attempts: int = PyDField(gt=0, default=2)
    """The number of attempts to send a message to the motor when awaiting a response."""
    loc_kp: float = PyDField(ge=0.0, le=100.0, default=8.0)
    """The position mode kp value."""

    @pyd_model_validator(mode='after')
    def validate_motor_id(self):
        NumericRange(0, 0xFD).assert_in_range(self.id, obj_name="id")
        return self
    
    @pyd_model_validator(mode='after')
    def validate_angle_range_and_homing_offset(self):
        if 0 not in self.angle_range:
            raise ValueError(f"0 must be in angle_range as it's the home position: {self.angle_range}")
        return self
    
    @pyd_model_validator(mode='after')
    def validate_param_bounds(self):
        for param, name, bounds in [
            (self.max_torque, "max_torque", RobstrideFeedbackMessageBounds.TORQUE_MAP[self.version]),
            (self.max_velocity, "max_velocity", RobstrideFeedbackMessageBounds.VELOCITY_MAP[self.version]),
            (self.max_acceleration, "max_acceleration", RPS.acc_set.range[self.version]),
            (self.calibration_config.speed, "calibration_config.speed", RPS.spd_ref.range[self.version]),
            (self.calibration_config.torque_threshold, "calibration_config.torque_threshold", 
                RPS.torque.range[self.version]),
        ]:
            if param not in bounds:
                raise ValueError(f"{name} `{param}` is not within bounds `{bounds}` for version `{self.version}`")
        return self


class RobstrideMotor(Motor[RobstrideMotorConfig, RobstrideParamSet, RobstrideParam[TRobParamVal], TRobParamVal]):
    """Class to control a Robstride motor."""
    host_id: int = 0xAA
    """The host ID to use when sending messages to the motor."""
    has_dual_encoder: bool
    """Whether the motor has a dual encoder."""

    _in_calibration: bool = False
    """Whether the actuator is currently being calibrated."""
    calibration_state: RobstrideCalibrationState = RobstrideCalibrationState(calibrated=False)
    """The current calibration state of the motor."""
    _skip_write_param_checks: bool = False
    """Whether to skip safety checks when writing parameters. Do not modify, only used internally."""

    PARAM_SET: RobstrideParamSet = RobstrideParamSet()
    """The parameter set for Robstride motors."""

    def __init__(self, config: RobstrideMotorConfig, system: Optional['ActuatorSystem']) -> None:
        super().__init__(config, system)
        self.has_dual_encoder: bool = ROBSTRIDE_HAS_DUAL_ENCODER[self.config.version]
        self._admin: RobstrideAdminControl = RobstrideAdminControl(self)
    
    def _on_endpoint_found(self) -> None:
        """Read all the parameters of the endpoint to populate the telemetry manager, then write default params."""
        for param in [p for p in self.PARAM_SET if p.readable]:
            self.read_param(param, block=True)
        self.trigger_feedback_frame(block=True)
        self._write_default_params()
    
    def _write_default_params(self, block: bool = True) -> None:
        """Write a good set of default parameters to reset state. 
        
        These should not be able to move the motor, but allow it to be moved nicely in the future in case bad params 
        are currently set. Sets the values:

        - disable motor + clear faults
        - run mode: Operation mode
        - vel_max: 0.0 (not spd_ref)
        - acceleration (acc_rad + acc_set): config's max acceleration
        - limit torque: config's max torque
        - target current (iq_ref + limit_cur): max current limit
        - everything else: default values as defined in params.py
        """
        self.disable(clear_faults=True, block=block)
        self.set_run_mode(RobstrideRunMode.Operation, block=block)
        self.write_param(self.PARAM_SET.vel_max, 0.0, block=block)  # Can't set spd_ref in operation mode
        self.set_target_acceleration(self.config.max_acceleration, block=block)
        self.set_limit_torque(self.config.max_torque, block=block)
        self.set_target_current(self.PARAM_SET.limit_cur.range[self.config.version].max, block=block)
        self.write_param(self.PARAM_SET.loc_kp, self.config.loc_kp, block=block)

        # Write param defaults for these params
        default_params = [
            self.PARAM_SET.cur_kp, self.PARAM_SET.cur_ki, self.PARAM_SET.cur_filt_gain, 
            self.PARAM_SET.spd_kp, self.PARAM_SET.spd_ki, self.PARAM_SET.spd_filt_gain, self.PARAM_SET.add_offset,
            self.PARAM_SET.epscan_time, self.PARAM_SET.can_timeout, self.PARAM_SET.zero_sta, self.PARAM_SET.damper,
        ]
        for p in default_params:
            self.write_param(p, p.default[self.config.version], block=block)
    
    def _calibrate(self, allow_load: bool = None, only_load: bool = False, home: bool = True) -> None:
        """Calibrate the actuator.
        
        Args:
            allow_load: If True, allow the actuator to load calibration state from file instead of recalibrating. If
                None, use the motor's config's `allow_load_calibration` value.
            only_load: If True, only load calibration state from file, do not recalibrate. `allow_load` must be True.
            home: If True, home the motor after calibration.
        """
        if allow_load is None:
            allow_load = self.config.calibration_config.allow_load_calibration
        
        if not self.config.requires_calibration:
            return
        if only_load and not allow_load:
            raise ValueError(f"[{self.config.name}] Cannot only load calibration state without allowing load")
        
        if allow_load and self._calibration_state_path().exists():
            # Robstride motor encodes sometimes jump by +-2pi when power cycling. Shift to account for this.
            cal_state = RobstrideCalibrationState.json_load(self._calibration_state_path())
            self.calibration_state = cal_state
            pos = self.read_param(self.PARAM_SET.mech_pos, block=True)

            # Check if a shift will put the motor back into position
            if pos > cal_state.calibrated_angle_range.max:
                if pos - tau not in cal_state.calibrated_angle_range:
                    raise ValueError(f"[{self.config.name}] Motor physical position {pos} is out of calibrated angle "
                                     f"range: {cal_state.calibrated_angle_range}. Shifting by 2pi didn't fix it.")
                cal_state = cal_state.model_copy(update={'homing_offset': cal_state.homing_offset + tau})
            elif pos < cal_state.calibrated_angle_range.min:
                if pos + tau not in cal_state.calibrated_angle_range:
                    raise ValueError(f"[{self.config.name}] Motor physical position {pos} is out of calibrated angle "
                                     f"range: {cal_state.calibrated_angle_range}. Shifting by 2pi didn't fix it.")
                cal_state = cal_state.model_copy(update={'homing_offset': cal_state.homing_offset - tau})
            
            debug(f"[{self.config.name}] Loaded (possibly shifted) calibration state: {cal_state}")
            self.calibration_state = cal_state
            return
        elif only_load:
            raise ValueError(f"[{self.config.name}] Could not load calibration state, path doesn't exist")
        
        calibrate_robstride_motor(self, home=home)
    
    def _set_calibration_state(self, state: RobstrideCalibrationState) -> None:
        """Set the calibration state for the motor. Save to file."""
        info(f"[{self.config.name}] Setting calibration state: {state}")
        self.calibration_state = state
        self.calibration_state.json_dump(self._calibration_state_path())
    
    def _safe_stop_compliance_mode_step(self) -> None:
        """Do not call directly. Called by the ActuatorSystem to do a single step update while in compliance mode."""
        # If torque is too high, change our new proposed position in the direction of the torque
        torque = self.get_param(self.PARAM_SET.torque, default=0.0)
        if abs(torque) > self.config.compliance_mode_torque_threshold:
            proposed_new_pos = self._last_compliance_pos + torque * -self.config.compliance_mode_update_dx
            if proposed_new_pos in self.calibration_state.calibrated_angle_range:
                self._last_compliance_pos = proposed_new_pos
        
        self._skip_write_param_checks = True
        self.write_param(self.PARAM_SET.loc_ref, self._last_compliance_pos, block=True)
        self._skip_write_param_checks = False
    
    def _safe_stop_compliance_mode_init(self) -> None:
        """Do not call directly. Called by the ActuatorSystem to initialize compliance mode for the motor."""
        self.set_run_mode(RobstrideRunMode.Position)
        self.set_target_velocity(self.config.compliance_mode_max_velocity)
        self.enable()
        self._safe_stop_compliance_mode_step()

    def _update_param(
        self, param: RobstrideParam[TRobParamVal], value: TRobParamVal, timestamp: Optional[FeatherTime] = None
    ) -> None:
        """Update the property with the given value."""
        if param in ROBSTRIDE_DIRECTION_PARAMS:
            value = value * self.config.direction
        if param in ROBSTRIDE_LOCATION_PARAMS:  # Subtract homing offset to convert back to our coordinates
            value = value - self.calibration_state.homing_offset
        self.telemetry.append(param, value, timestamp if timestamp is not None else currtime())
    
    def get_param(self, param: RobstrideParam[TRobParamVal], default: U = SENTINEL) -> Union[TRobParamVal, U]:
        """Get the latest stored value for a property in this motor
        
        Args:
            param: the parameter to get the latest value for
            default: the value to return if the buffer is empty. If no default is provided, an error will be raised
        """
        return self.telemetry.get_latest_value(param, default=default)

    def _msg_can_id(self, op: RobstrideMotorMsg, host_id: Union[int, bytes, None] = None, e_byte: int = 0) -> int:
        """Build a CAN ID for a Robstride motor message.
        
        Args:
            op: The operation to build the CAN ID for.
            host_id: The host ID to build the CAN ID for. If int, then data will be checked to be within valid bounds.
                If you wish to skip this check, pass it as a bytes object with one element. This is needed for flashing
                the motor's firmware since we use this host ID to store some data about number of packets sent.
            e_byte: The extra byte to build the CAN ID for.
        """
        if isinstance(host_id, bytes):
            assert len(host_id) == 1, f"[{self.config.name}] host_id must be 1 byte, got {len(host_id)}"
            host_id = host_id[0]
            if host_id > 0xFF:
                raise ValueError(f"[{self.config.name}] e_byte must be less than 0xFF, got {host_id}")
        else:
            host_id = self.host_id if host_id is None else host_id
            if host_id > 0xFD:
                raise ValueError(f"[{self.config.name}] host_id must be less than 0xFD, got {host_id}")
        
        return (op.value << 24) | (e_byte << 16) | (host_id << 8) | self.config.id
    
    def _send_await(
        self, op: RobstrideMotorMsg, data: bytes, param: RobstrideParam[TRobParamVal], block: bool = False
    ) -> Optional[TRobParamVal]:
        """Send a message to the motor and possibly await a response for a telemetry parameter."""
        if not block:
            return self._send(op, data)
        
        start_time = self.telemetry.get_latest_timestamp(param, default=currtime() * 1_000_000_000)
        
        def _f():
            if self.telemetry.get_latest_timestamp(param, default=start_time) > start_time:
                return self.telemetry.get_latest_value(param)
            return None
        
        timeout = self.config.message_block_timeout
        attempts = self.config.message_send_attempts
        return self.comms.cansend_await(
            self.config.endpoint, True, self._msg_can_id(op), data, self.uid, _f, timeout=timeout, attempts=attempts
        )
    
    def _send(self, op: RobstrideMotorMsg, data: bytes, h_id: Union[int, bytes, None] = None, e_byte: int = 0) -> None:
        """Send a CAN message to the motor."""
        self.comms.cansend(self.config.endpoint, True, self._msg_can_id(op, h_id, e_byte), data, self.uid)
    
    def get_device_id(self, block: bool = False) -> int:
        """Get the device id of the motor."""
        return self._send_await(RobstrideMotorMsg.GetDeviceId, bytes([0] * 8), self.PARAM_SET.device_id, block)

    def enable(self, block: bool = False) -> None:
        """Send 'enable' command to the motor. If `block`, block until response is received and return it."""
        mode = self._send_await(RobstrideMotorMsg.Enable, bytes([0] * 8), self.PARAM_SET.mode, block)
        if block and mode != RobstrideMotorMode.Run:
            raise RuntimeError(f"[{self.config.name}] Failed to enable motor: mode = {mode}")
    
    def save_motor_data(self, block: bool = False) -> None:
        """Save the motor data to the motor."""
        self._send_await(RobstrideMotorMsg.SaveMotorData, bytes([1, 2, 3, 4, 5, 6, 7, 8]), self.PARAM_SET.mode, block)

    def disable(self, clear_faults: bool = False, block: bool = False):
        """Send the 'disable' command to the motor.
        
        Args:
            clear_faults: If True, clear the fault bits in the disable command.
            block: If True, block until response is received and return it.
        """
        data = bytes([1] + [0] * 7) if clear_faults else bytes([0] * 8)
        mode = self._send_await(RobstrideMotorMsg.Disable, data, self.PARAM_SET.mode, block)
        if block and self.get_param(self.PARAM_SET.mode) != mode:
            raise ValueError(f"[{self.config.name}] Failed to disable motor. Recieved: "
                             f"{self.get_param(self.PARAM_SET.mode)}, expected mode: {mode}")
    
    def set_active_reporting(self, active: bool, scan_time_ms: int = 10, block: bool = False):
        """Turn on/off active reporting for the motor.
        
        Args:
            active: If True, turn on active reporting. False to disable.
            scan_time_ms: Time between feedback messages. Minimum is 10ms, max is 327680ms (about 5.5 mins). Note: The 
                motor only supports multiples of 5ms, so actual scan time is rounded down to the nearest 5ms.
        """
        NumericRange(10, 327680).assert_in_range(scan_time_ms, obj_name="scan_time_ms")
        self.write_param(self.PARAM_SET.epscan_time, int(scan_time_ms) // 5 - 1)  # 1 = 10ms, +1 = +5ms
        data = bytes([1, 2, 3, 4, 5, 6, 1 if active else 0, 8])
        return self._send_await(RobstrideMotorMsg.SetMotorActiveReporting, data, self.PARAM_SET.mode, block)
    
    def zero_position(self, block: bool = False) -> None:
        """Set the zero position for the motor."""
        self._send_await(RobstrideMotorMsg.ZeroPos, bytes([0x01] + [0] * 7), self.PARAM_SET.mech_pos, block)

    def read_param(self, param: RobstrideParam[TRobParamVal], block: bool = False) -> Optional[TRobParamVal]:
        """Read a parameter from the motor. If `block`, block until the response is received and return it."""
        return self._send_await(RobstrideMotorMsg.ReadParam, param.id.to_bytes(2, "little") + _ZB6, param, block)

    def write_param(self, param: RobstrideParam[TRobParamVal], value: TRobParamVal, block: bool = False, clamp_values: bool = False) -> None:
        """Write a parameter value to the specified motor.
        
        Args:
            param: The parameter to write the value to.
            value: The value to write to the parameter.
            block: If True, block until the response is received and we've checked that the value was successfully written.
            clamp_values: If True, clamp the value to the range of the parameter.
        """
        # If we are not forcing, check that the value is within acceptable bounds
        if not self._in_calibration and not self._skip_write_param_checks:
            if self.system is not None and self.system.in_safe_stop():
                raise UnsafeCommandError("Commands currently blocked - in safe stop")
            if not param.is_within_range(value, self.config.version):
                raise ValueError(f"[{self.config.name}] Value {value} out of range for {param.name}: "
                                 f"{param.range[self.config.version]}")

            if param in set([self.PARAM_SET.limit_spd, self.PARAM_SET.vel_max, self.PARAM_SET.spd_ref]):
                value = _maybe_clamp(value, -self.config.max_velocity, self.config.max_velocity, clamp_values, self.config.name, "velocity")
            elif param is self.PARAM_SET.limit_torque:
                value = _maybe_clamp(value, -self.config.max_torque, self.config.max_torque, clamp_values, self.config.name, "torque")
            elif param is self.PARAM_SET.acc_rad or param is self.PARAM_SET.acc_set:
                value = _maybe_clamp(value, -self.config.max_acceleration, self.config.max_acceleration, clamp_values, self.config.name, "acceleration")
            elif param is self.PARAM_SET.loc_ref:
                a_range = self.calibration_state.calibrated_angle_range
                value = _maybe_clamp(value, a_range.min, a_range.max, clamp_values, self.config.name, "position")
        
        t_val = value

        # Need to do this since Robstride motors don't update vel_max register value when you send 0 (even though
        # it does stop the motor). But, if you pass a very small value, it still stops and updates.
        if param is RPS.vel_max and t_val == 0.0:
            t_val = 1e-30
        
        # Add homing offset to position. Offset is calculated pre-direction so do it before direction correction
        if param in ROBSTRIDE_LOCATION_PARAMS:
            t_val = t_val + self.calibration_state.homing_offset

        # Take into account our direction
        if param in ROBSTRIDE_DIRECTION_PARAMS:
            t_val = t_val * self.config.direction
        
        # We await mode since it sends a feedback frame in response
        self._send_await(RobstrideMotorMsg.WriteParam, param.build(t_val), RPS.mode, block=block)
        if block:
            read_val = self.read_param(param, block=True)
            if abs(read_val - value) > CHECKED_PARAM_TOLERANCE:
                raise ValueError(f"[{self.config.name}] Failed to write parameter `{param.name}` to {value} "
                                 f"[after transformations: {t_val}] on motor \"{self.config.name}\". Recieved: "
                                 f"{read_val}, expected: {value}")
        
    def _clamp_warn_limit(self, value: float, range: NumericRange, limit_name: str) -> float:
        """Clamp the value to the range and warn if it is outside the range."""
        if value not in range and not self._in_calibration:
            warning(f"[{self.config.name}] Value {value} not in range {range} for {limit_name}")
            return range.clamp(value)
        return value
    
    def trigger_feedback_frame(self, block: bool = False) -> None:
        """Trigger a feedback frame for the motor."""
        self._send_await(RobstrideMotorMsg.WriteParam, self.PARAM_SET.can_timeout.build(0), self.PARAM_SET.mode, block)
    
    def set_run_mode(self, run_mode: RobstrideRunMode, block: bool = False) -> None:
        """Set the run mode for the specified motor."""
        self.write_param(self.PARAM_SET.run_mode, run_mode, block=block)
    
    def set_limit_torque(self, limit_torque: float, block: bool = False) -> None:
        """Set the limit torque for the motor. If `block`, block until the response is received and we've
           checked that the value was successfully written."""
        self.write_param(self.PARAM_SET.limit_torque, limit_torque, block=block)

    def set_target_position(
        self, target_position: float, block: bool = False, await_position: bool = False, await_timeout: float = 1.0
    ) -> None:
        """Set the target position for this motor. If `block`, block until the response is received and we've
           checked that the value was successfully written.

        Args:
            target_position: The target position to set in radians.
            block: If True, block until the response is received and we've checked the value was successfully written.
            await_position: If True, wait for the motor to reach the target position.
            await_timeout: The timeout in seconds to wait for the motor to reach the target position.
        """
        self.write_param(self.PARAM_SET.loc_ref, target_position, block=block)
        if await_position:
            self.await_param(self.PARAM_SET.mech_pos, target_position, 0.01, check_errors=True, timeout=await_timeout)
    
    def set_target_velocity(self, target_velocity: float, block: bool = False) -> None:
        """Set the target velocity for this motor. If `block`, block until the response is received and we've 
           checked that the value was successfully written."""
        # NOTE: we have to split it up by run mode since we can't write to some params if not in that mode
        run_mode = self.read_param(self.PARAM_SET.run_mode, block=True)
        if run_mode == RobstrideRunMode.Operation:
            raise ValueError(f"[{self.config.name}] Cannot set target velocity in operation mode on motor "
                             f"\"{self.config.name}\". ")
        elif run_mode == RobstrideRunMode.Position:
            self.write_param(self.PARAM_SET.vel_max, abs(target_velocity), block=block)
        elif run_mode == RobstrideRunMode.Velocity:
            self.write_param(self.PARAM_SET.spd_ref, target_velocity, block=block)
        elif run_mode == RobstrideRunMode.Current:
            raise ValueError(f"[{self.config.name}] Cannot set target velocity in current mode on motor "
                             f"\"{self.config.name}\". ")
        else:
            raise ValueError(f"[{self.config.name}] Invalid run mode {run_mode} on motor \"{self.config.name}\". ")
    
    def set_target_acceleration(self, target_acceleration: float, block: bool = False) -> None:
        """Set the target acceleration for this motor. If `block`, block until the response is received and 
           we've checked that the value was successfully written."""
        self.write_param(self.PARAM_SET.acc_rad, target_acceleration, block=block)
        self.write_param(self.PARAM_SET.acc_set, target_acceleration, block=block)
    
    def set_target_current(self, target_current: float, block: bool = False) -> None:
        """Set the target current for this motor. If `block`, block until the response is received and we've
           checked that the value was successfully written."""
        self.write_param(self.PARAM_SET.iq_ref, target_current, block=block)
        self.write_param(self.PARAM_SET.limit_cur, target_current, block=block)

    def operation_command(
        self, torque: float, angle: float, velocity: float, kp: float, kd: float, force: bool = False, clamp_values: bool = False
    ) -> None:
        """Send an operation control command to the motor.
        
        Args:
            torque: The target torque in Newtons-meters.
            angle: The target angle in radians.
            velocity: The target velocity in radians per second.
            kp: The proportional gain.
            kd: The derivative gain.
            force: If True, don't check that the values are within the range.
            clamp_values: If True, clamp the values to the range. Will not clamp if force is True.
        """
        version = self.config.version.value

        # Pull out param range maps and check that the values are within the range
        torque_dist_div, torque_max, torque_min = _TORQUE_MAP[version]
        vel_dist_div, vel_max, vel_min = _VELOCITY_MAP[version]
        kp_dist_div, kp_max, kp_min = _KP_MAP[version]
        kd_dist_div, kd_max, kd_min = _KD_MAP[version]

        kp = _maybe_clamp(kp, kp_min, kp_max, clamp_values, self.config.name, "kp")
        kd = _maybe_clamp(kd, kd_min, kd_max, clamp_values, self.config.name, "kd")
        
        if not force:
            if self.system is not None and self.system.in_safe_stop():
                raise UnsafeCommandError("Commands currently blocked - in safe stop")

            conf_torque, conf_vel = self.config.max_torque, self.config.max_velocity
            torque = _maybe_clamp(torque, -conf_torque, conf_torque, clamp_values, self.config.name, "torque")
            velocity = _maybe_clamp(velocity, -conf_vel, conf_vel, clamp_values, self.config.name, "velocity")
            
            angle_range = self.calibration_state.calibrated_angle_range
            angle = _maybe_clamp(angle, angle_range.min, angle_range.max, clamp_values, self.config.name, "angle")
        else:
            torque = _maybe_clamp(torque, torque_min, torque_max, clamp_values, self.config.name, "torque")
            angle = _maybe_clamp(angle, _ANGLE_MIN, _ANGLE_MAX, clamp_values, self.config.name, "angle")
            velocity = _maybe_clamp(velocity, vel_min, vel_max, clamp_values, self.config.name, "velocity")
        
        d = self.config.direction
        angle = d * (angle + self.calibration_state.homing_offset)

        # It was faster to build into a single int and then convert to bytes than to build the bytes directly.
        t_map = int((torque * d - torque_min) * torque_dist_div)
        data = (int((angle - _ANGLE_MIN) * _ANGLE_DIST_DIV) << 48 | \
            int((velocity * d - vel_min) * vel_dist_div) << 32 | \
            int((kp - kp_min) * kp_dist_div) << 16 | \
            int((kd - kd_min) * kd_dist_div)).to_bytes(8, "big")
        can_id = (RobstrideMotorMsg.OperationControl.value << 24) | ((t_map >> 8) << 16) | ((t_map & 0xFF) << 8) | self.config.id
        self.comms.cansend(self.config.endpoint, True, can_id, data, self.uid)
    
    def _probe_endpoint(self, endpoint: str, timeout: float = 0.05) -> bool:
        """Probe the endpoint to see if it is a Robstride motor."""
        old_timeout, old_send_attempts = self.config.message_block_timeout, self.config.message_send_attempts

        # Temporarily use a smaller timeout/send attempts for probing
        try:
            object.__setattr__(self.config, "message_block_timeout", 0.01)
            object.__setattr__(self.config, "message_send_attempts", 1)
            self.config.set_endpoint(endpoint)
            
            def _found():
                with suppress(TimeoutError):
                    self.read_param(self.PARAM_SET.run_mode, block=True)
                    return True
                return False
                    
            with suppress(TimeoutError):
                exponential_timeout(timeout, await_true=_found)
                return True
            
            self.config.clear_endpoint()
            return False
        finally:
            object.__setattr__(self.config, "message_block_timeout", old_timeout)
            object.__setattr__(self.config, "message_send_attempts", old_send_attempts)
    
    def await_param(
        self,
        param: RobstrideParam[TRobParamVal],
        value: TRobParamVal,
        abs_tol: float,
        check_errors: bool = False,
        torque_limit: Optional[float] = None,
        timeout: float = 1.0,
    ) -> TRobParamVal:
        """Await a parameter to reach a value within a tolerance. Returns the final value once reached.
        
        Args:
            param: The parameter to await.
            value: The value to wait for `param` to reach.
            abs_tol: The absolute tolerance for the value to be considered reached.
            check_errors: If True, check that no motor errors occur during the wait. If errors are found, an error will
                be raised.
            torque_limit: The torque limit to check. If None, don't check. Otherwise if the torque limit is exceeded,
                an error will be raised.
            timeout: The timeout in seconds to wait for the parameter to reach the value.
        """
        def _f():
            if check_errors or torque_limit is not None:
                self.trigger_feedback_frame(block=True)
            self.read_param(param, block=True)

            if check_errors:
                errors = self.get_param(self.PARAM_SET.errors)
                if errors != 0:
                    raise ValueError(f"[{self.config.name}] Errors occurred during wait for parameter "
                                     f"{param.name}. Errors: {RobstrideMotorError.packed_int_to_errors(errors)}")
            if torque_limit is not None:
                torque = self.get_param(self.PARAM_SET.torque)
                if abs(torque) > torque_limit:
                    raise ValueError(f"[{self.config.name}] Torque limit exceeded during wait for parameter "
                                     f"{param.name}. Torque: {torque}")
            
            param_val = self.get_param(param)
            
            if abs(param_val - value) < abs_tol:
                return param_val
        
        msg = f"[{self.config.name}] Failed to reach parameter `{param.name}` = {value} within tolerance " \
              f"{abs_tol}. Last value: {self.get_param(param)}"
        return exponential_timeout(timeout, await_nonnull=_f, start_delay=0.01, msg=msg)


# Values are pre-computed here for doing operation control command mapping. Makes it noticeably faster.
_TORQUE_MAP = {
    k.value: (65535.0 / (v[1] - v[0]), v[1], v[0]) for k, v in RobstrideFeedbackMessageBounds.TORQUE_MAP.items()
}
_VELOCITY_MAP = {
    k.value: (65535.0 / (v[1] - v[0]), v[1], v[0]) for k, v in RobstrideFeedbackMessageBounds.VELOCITY_MAP.items()
}
_KP_MAP = {k.value: (65535.0 / (v[1] - v[0]), v[1], v[0]) for k, v in RobstrideOperationCommand.KP_BOUNDS_MAP.items()}
_KD_MAP = {k.value: (65535.0 / (v[1] - v[0]), v[1], v[0]) for k, v in RobstrideOperationCommand.KD_BOUNDS_MAP.items()}
_ANGLE_DIST_DIV = (65535.0 / (8 * math.pi))
_ANGLE_MAX = 4 * math.pi
_ANGLE_MIN = -4 * math.pi


def _maybe_clamp(
    value: float, min_val: float, max_val: float, clamp_values: bool, motor_name: str, val_name: str
) -> float:
    """If `clamp_values` is True, clamp the value to the range. Otherwise, raise an error if value is out of range."""
    if not min_val <= value <= max_val:
        if not clamp_values:
            raise ValueError(f"[{motor_name}] \"{val_name}\" value `{value}` out of range: {min_val} to {max_val}")
        value = max(min_val, min(value, max_val))
    return value
