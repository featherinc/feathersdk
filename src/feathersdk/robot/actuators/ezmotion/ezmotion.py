from contextlib import suppress
from feathersdk.robot.actuators.motor import Motor, MotorConfig
from feathersdk.utils import UniqueIntEnum, exponential_timeout, currtime, KB
from feathersdk.utils.feathertypes import TYPE_CHECKING, List, Optional, ensure, Any
from feathersdk.configs import PyDField, PyDBaseModel, pyd_model_validator
from feathersdk.logging import info
from feathersdk.quill_defs.python_qdefs.ezmotion_qdef import (
    EZMotionControlMode, EZMotionHomingMethod, EZMotionMotorInitPayload, EZMOTION_PARAMS, EZMotionWriteParamPayload,
    EZMotionReadParamPayload, EZMotionSetAdminParamsPayload, EZMotionSetControlWordPayload, _EZMotionParameters,
    EZ_MOTION_ENCODER_COUNTS_PER_ROTATION, EZMotionParam, EZ_MOTION_UPDATE_PARAMS_VALUE, EZMotionHaltOption,
)
from feathersdk.quill_defs.python_qdefs.teensy_commands_qdef import TeensyCommandOpcode

if TYPE_CHECKING:
    from feathersdk.robot.actuator_systems.actuator_system import ActuatorSystem, ActuatorSystemConfig


EC_PER_ROT = EZ_MOTION_ENCODER_COUNTS_PER_ROTATION
"""The number of encoder counts per rotation of the motor."""


class EZMotionError(UniqueIntEnum):
    """EZMotion error codes."""
    OCP = 0
    ULVO = 1
    LOCK = 2
    VIN_LIMIT = 3
    OVERLOAD = 4
    POS_LIMIT = 5
    SENSOR_ERR = 6
    
    OVER_VOLTAGE = 9

    @staticmethod
    def get_errors(error_status: int) -> List['EZMotionError']:
        """Get the errors from the error status word."""
        return [e for e in EZMotionError if error_status & (1 << e.value)]


class EZMotionMotorConfig(MotorConfig):
    """The config for the EZMotion motor."""
    calibration_timeout: float = PyDField(gt=0, le=120.0, default=60.0)
    """The timeout for the calibration process in seconds."""
    telemetry_size: int = PyDField(gt=0, default=16*KB)
    """The size of the telemetry buffer for the motor."""
    teensy_telemetry_max_size: int = PyDField(gt=0, le=0xFFFF, default=300)
    """Cap sent to the Teensy for each parameter ring. Actual size might be smaller."""
    target_velocity: int = PyDField(ge=1, le=EC_PER_ROT * 20, default=EC_PER_ROT * 2)
    """The target velocity for the motor in encoder counts per second."""
    max_velocity: int = PyDField(ge=1, le=EC_PER_ROT * 50, default=EC_PER_ROT * 50)
    """The maximum speed the motor can spin in encoder counts per second (the drive's max motor speed, 0x6080). Default
       is 3000 RPM."""
    target_acceleration: int = PyDField(ge=1, le=EC_PER_ROT * 100, default=EC_PER_ROT * 50)
    """The target acceleration for the motor in encoder counts per second squared."""
    target_deceleration: int = PyDField(ge=1, le=EC_PER_ROT * 100, default=EC_PER_ROT * 50)
    """The target deceleration for the motor in encoder counts per second squared."""
    homing_torque: int = PyDField(ge=1, le=3000, default=1000)
    """The torque to trigger homing detection in per-mil of rated torque."""
    homing_offset: int = PyDField(ge=EC_PER_ROT // 10, le=EC_PER_ROT * 50, default=EC_PER_ROT * 2)
    """After finding homing position, move this many encoder counts away from homing position to set zero position."""
    homing_speed: int = PyDField(ge=1, le=EC_PER_ROT * 5, default=EC_PER_ROT * 5)
    """The speed to use for homing in encoder counts per second."""
    homing_acceleration: int = PyDField(ge=1, le=EC_PER_ROT * 100, default=EC_PER_ROT * 50)
    """The acceleration to use for homing in encoder counts per second squared."""
    homing_timeout: float = PyDField(ge=0.1, le=120, default=60)
    """The timeout in seconds to wait for the motor to reach the homing position."""
    teensy_message_timeout: float = PyDField(gt=0.0, le=10.0, default=0.1)
    """The timeout in seconds to wait for a Teensy ACK or a telemetry update when blocking."""
    message_block_timeout: float = PyDField(gt=0.0, le=10.0, default=0.05)
    """The timeout in seconds to wait for a telemetry update when blocking."""
    message_send_attempts: int = PyDField(gt=0, default=5)
    """The number of attempts to send a message to the motor when awaiting a response."""
    load_calibration: bool = PyDField(default=False)
    """EZMotion lift motor cannot load calibration state."""
    brake_enable: bool = PyDField(default=True)
    """Whether a disable engages the brake and waits `brake_stop_delay_ms` before turning off the motor (0x2108:01). If
       False, the motor turns off immediately and a vertical axis can drop while the brake engages."""
    brake_stop_delay_ms: int = PyDField(ge=1, le=65535, default=500)
    """Milliseconds the motor stays on after the brake engages on a disable, when `brake_enable` is set (0x2108:04)."""
    brake_off_speed_rpm: int = PyDField(ge=0, le=1000, default=50)
    """Motor speed in rpm below which the brake engages after a disable during motion or an error (0x2108:02)."""
    brake_off_delay_ms: int = PyDField(ge=1, le=65535, default=100)
    """Milliseconds after a disable during motion or an error before the brake engages at any speed (0x2108:03)."""

    @pyd_model_validator(mode='after')
    def validate_target_velocity(self):
        if self.target_velocity > self.max_velocity:
            raise ValueError(f"target_velocity ({self.target_velocity}) must be < max_velocity ({self.max_velocity})")
        return self


class EZMotionCalibrationState(PyDBaseModel):
    """The calibration state of an EZMotion motor."""
    calibrated: bool = PyDField(default=True)
    """Whether the motor is calibrated."""
    calibration_time: float = PyDField(init=False, default_factory=currtime)
    """The system time when the calibration was performed."""


class EZMotionMotor(Motor[EZMotionMotorConfig, _EZMotionParameters]):
    """Ezmotion motor."""

    PARAMS = EZMOTION_PARAMS
    """The telemetry and write_param()/read_param() parameter codes for an EZMotion motor."""

    _in_calibration: bool = False
    """Whether the actuator is currently being calibrated."""
    calibration_state = EZMotionCalibrationState(calibrated=False)
    """The calibration state of the motor."""

    def __init__(self, config: EZMotionMotorConfig, system: 'ActuatorSystem[ActuatorSystemConfig, EZMotionMotor]'):
        super().__init__(config, system)
        self._detected_position_jump = False

        pyld = EZMotionMotorInitPayload._STRUCT.pack(
            self.id, False, 0, *self.telemetry.telem_inds, self.config.teensy_telemetry_max_size,
        )
        self.comms.send_teensy_message(TeensyCommandOpcode.CMD_EZ_MOTION_INITIALIZE_MOTOR, pyld, block=True, timeout=1)

    def _on_endpoint_found(self) -> None:
        """Read all the parameters of the endpoint to populate the telemetry manager"""
        if self.has_error():
            raise RuntimeError(f"Motor has errors, cannot initialize: {self.get_errors()}")
        self.read_state()
        for param in [
            EZMOTION_PARAMS.SERIAL_NUMBER, EZMOTION_PARAMS.FIRMWARE_VERSION, EZMOTION_PARAMS.ENCODER_PART_NUMBER,
        ]:
            self.read_param(param)
    
    def _calibrate(
        self,
        load_calibration: Optional[bool] = None,
        only_load: bool = False,
        home: bool = True,
        *,
        homing_method: EZMotionHomingMethod = EZMotionHomingMethod.TORQUE_UP,
    ) -> None:
        """Calibrate the motor.

        Args:
            load_calibration: If True, load calibration state from file instead of recalibrating. None uses
                ``config.load_calibration``.
            only_load: If True, only load calibration state, do not recalibrate. ``load_calibration`` must be True.
            home: Unused. Motor will always be at home after calibration.
            homing_method: The torque homing method to use. The homing offset is applied away from the hard stop, so
                it is written positive for ``TORQUE_UP`` and negative for ``TORQUE_DOWN``.
        """
        load_calibration = self.config.load_calibration if load_calibration is None else load_calibration
        if homing_method not in (EZMotionHomingMethod.TORQUE_UP, EZMotionHomingMethod.TORQUE_DOWN):
            raise ValueError(f"[{self.config.name}] Unsupported homing method: {homing_method!r}")

        if only_load and not load_calibration:
            raise ValueError(f"[{self.config.name}] Cannot only load calibration state without allowing load")

        # If we are already calibrated, return early
        if load_calibration and self._calibration_state_path().exists():
            self._set_calibration_state(EZMotionCalibrationState.json_load(self._calibration_state_path()))
            return
        if only_load:
            raise ValueError(f"[{self.config.name}] Could not load calibration state, path doesn't exist")
        
        # Prepare calibration parameters and start calibration
        if self.has_error():
            raise RuntimeError(f"Motor has errors, cannot calibrate: {self.get_errors()}")

        offset_sign = 1 if homing_method == EZMotionHomingMethod.TORQUE_UP else -1
        
        self._in_calibration = True
        self._set_control_word(enable_operation=False, switch_on=False, disable_power=True)
        self.disable()
        self.set_operation_mode(EZMotionControlMode.HOMING)
        self.enable()
        self.write_param(EZMOTION_PARAMS.HOMING_METHOD, homing_method)
        self.write_param(EZMOTION_PARAMS.HOMING_TORQUE, self.config.homing_torque)
        self.write_param(EZMOTION_PARAMS.HOMING_SPEED_OTHER, self.config.homing_speed)
        self.write_param(EZMOTION_PARAMS.HOMING_SPEED_ZERO, self.config.homing_speed)
        self.write_param(EZMOTION_PARAMS.HOMING_ACCELERATION, self.config.homing_acceleration)
        self.write_param(EZMOTION_PARAMS.HOMING_OFFSET, offset_sign * self.config.homing_offset)
        self._transition_to_new_position()

        exponential_timeout(
            self.config.homing_timeout,
            await_true=lambda: self.read_param_await(EZMOTION_PARAMS.STATUS_WORD) & (1 << 12),
            start_delay=0.01,
            msg=f"Failed to reach homing position after {self.config.homing_timeout} seconds"
        )

        info(f"Calibration complete for {self.name}. "
             f"Zeroed position: {self.read_param(EZMOTION_PARAMS.POSITION)}")
        
        self._set_calibration_state(EZMotionCalibrationState(calibrated=True))
        self._in_calibration = False
    
    def _set_calibration_state(self, state: EZMotionCalibrationState) -> None:
        """Set the calibration state for the motor. Save to file."""
        self.calibration_state = state
        self.calibration_state.json_dump(self._calibration_state_path())
    
    def go_to(
        self, 
        position: int, 
        velocity: Optional[int] = None, 
        acceleration: Optional[int] = None, 
        deceleration: Optional[int] = None,
        halted: bool = False,
    ) -> None:
        """Go to the given position in encoder counts.
        
        Args:
            position: The position to go to in encoder counts.
            velocity: The velocity to go to in encoder counts per second. If None, the velocity will be set to the 
                target velocity of the motor.
            acceleration: The acceleration to go to in encoder counts per second squared. If None, the acceleration will
                be set to the target acceleration of the motor.
            deceleration: The deceleration to go to in encoder counts per second squared. If None, the deceleration will
                be set to the target deceleration of the motor.
            halted: Whether the motor is halted. The new target is then latched with the halt still set and the halt
                cleared after, so the motor never resumes the move the halt interrupted. The motor must be enabled.
        """
        velocity = self.config.target_velocity if velocity is None else velocity
        acceleration = self.config.target_acceleration if acceleration is None else acceleration
        deceleration = self.config.target_deceleration if deceleration is None else deceleration

        self.set_operation_mode(EZMotionControlMode.POSITION)
        self.set_target_velocity(velocity)
        self.set_target_acceleration(acceleration)
        self.set_target_deceleration(deceleration)
        self.set_target_position(position, transition_now=False)

        if halted:
            self._set_control_word(enable_operation=True, switch_on=True, halt=True, transition_position=True)
            self._set_control_word(enable_operation=True, switch_on=True, transition_position=True)
            return
        
        # Enable right before the transition: enabling clears a halt, and a cleared halt resumes the previous move until
        # the transition latches the new target.
        self.enable()
        self._transition_to_new_position()
    
    def _set_control_word(
        self, 
        fault_reset: bool = False, 
        transition_position: bool = False, 
        enable_operation: bool = False, 
        quick_stop: bool = True, 
        disable_power: bool = False, 
        switch_on: bool = False,
        halt: bool = False,
    ) -> None:
        """Set the control word for the motor."""
        pyld = EZMotionSetControlWordPayload._STRUCT.pack(
            self.id,
            self.config.endpoint,
            enable_operation,
            quick_stop,
            fault_reset,
            switch_on,
            disable_power,
            transition_position,
            halt,
        )
        self.comms.send_teensy_message(
            TeensyCommandOpcode.CMD_EZ_MOTION_SET_CONTROL_WORD, pyld,
            block=True, timeout=self.config.teensy_message_timeout,
        )
    
    def write_param(self, param: EZMotionParam[int], value: int, verify: bool = False) -> None:
        """Write a parameter value to the motor.
        
        Args:
            param: The parameter to write.
            value: The value to write.
            verify: Whether to verify the write by reading the parameter back and checking it matches the written value.
        """
        if param == EZMOTION_PARAMS.CONTROL_WORD:
            raise ValueError("Cannot write CONTROL_WORD; use _set_control_word() instead")
        pyld = EZMotionWriteParamPayload._STRUCT.pack(self.id, self.config.endpoint, param.pcode, value)
        self.comms.send_teensy_message(
            TeensyCommandOpcode.CMD_EZ_MOTION_WRITE_PARAM, pyld,
            block=True, timeout=self.config.teensy_message_timeout,
        )

        if verify:
            readback = self.read_param(param, block=True)
            if readback != int(value):
                raise RuntimeError(f"[{self.config.name}] Wrote {param.name}={int(value)} but read back {readback}")
    
    def read_param(self, param: EZMotionParam[int], block: bool = True) -> Optional[int]:
        """Send a request to read a parameter value from the motor.
        
        Args:
            param: The parameter to read.
            block: Whether to block until we get a response from the motor.
        """
        pyld = EZMotionReadParamPayload._STRUCT.pack(self.id, self.config.endpoint, param.pcode)
        start_time = self.telemetry.get_latest_timestamp(param, default=0.0)

        def _done() -> bool:
            return self.telemetry.get_latest_timestamp(param, default=start_time) > start_time

        for _attempt in range(self.config.message_send_attempts):
            self.comms.send_teensy_message(TeensyCommandOpcode.CMD_EZ_MOTION_READ_PARAM, pyld, 
            block=True, timeout=self.config.teensy_message_timeout)
            if not block:
                return None
            
            try:
                exponential_timeout(self.config.message_block_timeout, await_true=_done, start_delay=0.001)
                return self.telemetry[param, -1]
            except TimeoutError:
                continue

        raise TimeoutError(
            f"[{self.config.name}] Failed to read {param.param_name} after {self.config.message_send_attempts} attempts"
        )
    
    def request_param(self, param: EZMotionParam[int]) -> None:
        """Ask the motor for a parameter without waiting for anything: not the Teensy's acknowledgement (`read_param`
        waits for it, 5.6 ms median on the robot), nor the reply, which lands in telemetry with its own timestamp
        about 10 ms later. For a loop that reads state every tick (PR 16: the torso tick keeps one such read in
        flight)."""
        pyld = EZMotionReadParamPayload._STRUCT.pack(self.id, self.config.endpoint, param.pcode)
        self.comms.send_teensy_message(TeensyCommandOpcode.CMD_EZ_MOTION_READ_PARAM, pyld)

    def read_param_await(self, param: EZMotionParam[int]) -> int:
        """Read a parameter value from the motor and wait for a response."""
        return ensure(self.read_param(param, block=True))
    
    def _set_admin_params(self, node_id: int, v_hi: int, v_lo: int) -> None:
        """Set the admin parameters for the motor.
        
        Allows you to set the node ID, voltage upper limit, and voltage lower limit. These values will be stored in NVM
        so they don't revert to default on power cycle. Do not use unless you know what you are doing!
        
        Args:
            node_id: The node ID to set.
            v_hi: The voltage upper limit to set.
            v_lo: The voltage lower limit to set.
        """
        pyld = EZMotionSetAdminParamsPayload._STRUCT.pack(self.id, self.config.endpoint, node_id, v_hi, v_lo)
        self.comms.send_teensy_message(
            TeensyCommandOpcode.CMD_EZ_MOTION_SET_ADMIN_PARAMS, pyld,
            block=True, timeout=self.config.teensy_message_timeout,
        )

    def enable(self, **kwargs: Any) -> None:
        """Enable the motor.
        
        Args:
            **kwargs: Ignored.
        """
        self._set_control_word(enable_operation=True, switch_on=True)
    
    def disable(self, **kwargs: Any) -> None:
        """Disable the motor.
        
        Args:
            **kwargs: Ignored.
        """
        self._set_control_word(enable_operation=False, switch_on=False)
    
    def halt(self) -> None:
        """Halt the motor on the ramp selected by `HALT_OPTION_CODE`. The motor stays enabled, holding position.

        Will enable the motor if disabled. Cleared by the next `enable()` or `go_to()`.
        """
        self._set_control_word(enable_operation=True, switch_on=True, halt=True)
    
    def hold_position(self) -> None:
        """Replace a halt with a move to the current position, so the motor holds there at a reached target.

        The target is latched with the halt still set, then the halt is cleared. Clearing the halt first would resume
        the move the halt interrupted until the new target latched.
        """
        self.set_target_position(self.read_param_await(EZMOTION_PARAMS.POSITION), transition_now=False)
        self._set_control_word(enable_operation=True, switch_on=True, halt=True, transition_position=True)
        self._set_control_word(enable_operation=True, switch_on=True, transition_position=True)
    
    def reset_faults(self) -> None:
        """Reset the faults for the motor and disable it."""
        self._set_control_word(enable_operation=False, switch_on=False, fault_reset=True)
    
    def set_operation_mode(self, operation_mode: EZMotionControlMode) -> None:
        """Set the operation mode for the motor."""
        self.write_param(EZMOTION_PARAMS.OPERATION_MODE, operation_mode)
    
    def _transition_to_new_position(self) -> None:
        """Transition to the new position. Will enable the motor if disabled."""
        self._set_control_word(enable_operation=True, switch_on=True, transition_position=True)
    
    def set_target_position(self, target_position: int, transition_now: bool = True) -> None:
        """Set the target position for this motor in encoder counts.
        
        Args:
            target_position: The target position to set in encoder counts.
            transition_now: Whether to tell the motor to begin transitioning to the new position immediately.
        """
        self.write_param(EZMOTION_PARAMS.TARGET_POSITION, target_position)
        if transition_now:
            self._transition_to_new_position()
    
    def set_target_velocity(self, target_velocity: int) -> None:
        """Set the target velocity for this motor in encoder counts per second."""
        self.write_param(EZMOTION_PARAMS.PROFILE_VELOCITY, target_velocity)
    
    def set_target_acceleration(self, target_acceleration: int) -> None:
        """Set the target acceleration for this motor in encoder counts per second squared."""
        self.write_param(EZMOTION_PARAMS.PROFILE_ACCELERATION, target_acceleration)
    
    def set_target_deceleration(self, target_deceleration: int) -> None:
        """Set the target deceleration for this motor in encoder counts per second squared."""
        self.write_param(EZMOTION_PARAMS.PROFILE_DECELERATION, target_deceleration)
    
    def read_state(self) -> None:
        """Read all of the important state parameters from the motor."""
        params = [
            EZMOTION_PARAMS.POSITION, EZMOTION_PARAMS.ERROR_STATUS, EZMOTION_PARAMS.VELOCITY, 
            EZMOTION_PARAMS.TORQUE, EZMOTION_PARAMS.CURRENT, EZMOTION_PARAMS.TEMPERATURE
        ]
        for param in params:
            self.read_param(param)
    
    def has_error(self) -> bool:
        """Check if the motor has any errors."""
        return (self.read_param_await(EZMOTION_PARAMS.STATUS_WORD) & (1 << 3)) > 0
    
    def get_errors(self) -> List['EZMotionError']:
        """Get the errors from the motor."""
        return EZMotionError.get_errors(self.read_param_await(EZMOTION_PARAMS.ERROR_STATUS))
    
    def _probe_endpoint(self, endpoint: int, timeout: float = 0.05) -> bool:
        """Probe the CAN bus index for this EZMotion node."""
        old_timeout, old_send_attempts = self.config.message_block_timeout, self.config.message_send_attempts
        try:
            object.__setattr__(self.config, "message_block_timeout", 0.02)
            object.__setattr__(self.config, "message_send_attempts", 4)
            self.config.set_endpoint(endpoint)

            def _found() -> bool:
                with suppress(TimeoutError):
                    self.read_param(EZMOTION_PARAMS.STATUS_WORD)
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
