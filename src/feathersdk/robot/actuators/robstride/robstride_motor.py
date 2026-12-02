import time
from contextlib import suppress
from feathersdk.utils import currtime, assert_in_range, value_in_range, tau, exponential_timeout, KB, deg2rad, timediff
from feathersdk.utils.feathertypes import (
    TYPE_CHECKING, Literal, Tuple, Optional, Any, ensure, Self, TNum, NumericType, List,
)
from feathersdk.robot.actuators.motor import Motor, MotorConfig
from feathersdk.configs import PyDField, TEST_DEFAULT, pyd_model_validator
from .admin import RobstrideAdminControl
from .calibrate import RobstrideCalibrationState, RobstrideCalibrationConfig, calibrate_robstride_motor
from feathersdk.logging import info, debug
from feathersdk.quill_defs.python_qdefs.teensy_commands_qdef import TeensyCommandOpcode
from feathersdk.quill_defs.python_qdefs.robstride_qdef import (
    RobParam, ROB_PARAMS, DataType, RobVersion, RobReadParamPayload, RobMotorInitPayload, RobGetDeviceIdPayload,
    RobGetFirmwareVersionPayload, RobEnablePayload, RobMotorMode, RobDisablePayload, RobSetSkipWriteParamChecksPayload,
    RobSetActiveReportingPayload, RobZeroPositionPayload, RobRunMode, RobWriteParamPayload, RobOperationControlPayload,
    _RobParameters, RobMotorError,
)


if TYPE_CHECKING:
    from feathersdk.robot.actuator_systems.actuator_system import ActuatorSystem, ActuatorSystemConfig


_MSG_SPAM_DELAY_MS = 0.002
"""Delay between initial read/write messages to the motor to avoid spamming the motor."""


CHECKED_PARAM_TOLERANCE = 0.01
"""Tolerance for checked parameter values. Some Robstride params are truncated to 16 bits, so they're not perfect"""

ROB_FEEDBACK_PARAMS_PCODES = set(param.pcode for param in ROB_PARAMS if param.is_feedback_param)
"""The feedback robstride parameter codes, which all share the same timestamp."""

ROB_READABLE_PARAMS_LIST = [param for param in ROB_PARAMS if param.readable]
"""List of readable robstride parameter codes."""

ROB_WRITABLE_PARAMS_LIST = [param for param in ROB_PARAMS if param.writable]
"""List of writable robstride parameter codes."""


def _rob_is_float(param: RobParam[NumericType]) -> bool:
    return param.dtype in (DataType.F32, DataType.F64)


def _rob_default(param: RobParam[NumericType], version: RobVersion) -> float:
    return param.default_float[version] if _rob_is_float(param) else param.default_int[version]


def _rob_max(param: RobParam[NumericType], version: RobVersion) -> float:
    return param.max_float[version] if _rob_is_float(param) else param.max_int[version]


class RobstrideMotorConfig(MotorConfig):
    """Configuration for a Robstride motor."""
    version: RobVersion = PyDField(json_schema_extra={TEST_DEFAULT: RobVersion.RS01})
    """The version of the Robstride motor. See `RobVersion`"""
    direction: Literal[1, -1] = PyDField(json_schema_extra={TEST_DEFAULT: 1})
    """The direction of the motor. 1 for clockwise, -1 for counterclockwise, as seen with the motor's shaft pointing
       towards you."""
    urdf_direction: Literal[1, -1] = PyDField(default=1)
    """How the URDF joint `urdf_joint_name` relates to this motor's angle: 1 when they are equal, -1 when the URDF's is
       the negative (the neck yaw and the steering motors turn the other way than their URDF joints). Reported by each
       system's `describe()` for the ROS wrapper; the SDK itself always speaks the motor's frame."""
    telemetry_size: int = PyDField(gt=0, default=16*KB)
    """The size of the telemetry buffer for the motor."""
    teensy_telemetry_max_size: int = PyDField(gt=0, le=0xFFFF, default=300)
    """Cap sent to the Teensy for each parameter ring. Actual size might be smaller."""
    max_angle_dx: float = PyDField(gt=0, le=tau, json_schema_extra={TEST_DEFAULT: 1.1})
    """The maximum allowed angle change in motor position before triggering compliance mode."""
    max_torque: float = PyDField(gt=0, lt=1000, json_schema_extra={TEST_DEFAULT: 1.1})
    """The maximum allowed torque the motor can apply in Newtons-meters."""
    max_velocity: float = PyDField(gt=0, lt=1000, json_schema_extra={TEST_DEFAULT: 1.1})
    """The maximum allowed velocity the motor can apply in radians per second."""
    max_acceleration: float = PyDField(gt=0, lt=1000, default=50.0)
    """The maximum allowed acceleration the motor can apply in radians per second squared."""
    max_jerk: float = PyDField(gt=0, lt=1000, default=100.0)
    """The maximum allowed jerk the motor can apply in radians per second cubed."""
    angle_range: Tuple[float, float] = PyDField(json_schema_extra={TEST_DEFAULT: [-tau, tau]})
    """The (min_angle, max_angle) range allowed for the motor."""
    calibration_config: RobstrideCalibrationConfig
    """The config for calibrating the motor."""
    calibration_timeout: float = PyDField(ge=0.0, le=120.0, default=20.0)
    """The timeout in seconds to wait for the motor to fully calibrate."""
    message_block_timeout: float = PyDField(gt=0.0, le=10.0, default=0.3)
    """The timeout in seconds to wait for a message to be sent to the motor when blocking."""
    message_send_attempts: int = PyDField(gt=0, default=2)
    """The number of attempts to send a message to the motor when awaiting a response."""
    loc_kp: float = PyDField(ge=0.0, le=100.0, default=4.0)
    """The position mode kp value."""
    spd_kp: float = PyDField(ge=0.0, le=10.0, default=2.0)
    """The velocity mode kp value, and position-mode speed kp value."""
    default_op_kp: float = PyDField(ge=0.0, le=100.0, default=8.0)
    """The default operation mode kp value."""
    default_op_kd: float = PyDField(ge=0.0, le=100.0, default=2.0)
    """The default operation mode kd value."""
    gravity_multiplier: float = PyDField(gt=0.0, lt=10.0, default=1.0)
    """Multiplier to apply to gravity force calculations. Only used on motors having gravity calculated for them,
       such as arm motors."""
    impedance_kp: float = PyDField(ge=0.0, le=100.0, default=30.0)
    """The operation mode kp value to use in impedance control."""
    impedance_kd: float = PyDField(ge=0.0, le=100.0, default=5.0)
    """The operation mode kd value to use in impedance control."""
    impedance_position_filt_torque_alpha: float = PyDField(ge=0.0, le=1.0, default=0.5)
    """EMA coefficient for residual torque in impedance position mode. 0 = pass-through, 1 = freeze the filter."""
    impedance_position_delta_update: float = PyDField(gt=0.0, default=deg2rad(4.0))
    """If the impedance setpoint is farther than this from the actual joint (rad), snap it to the joint."""
    impedance_position_min_torque: float = PyDField(ge=0.0, default=1.0)
    """Deadband on residual torque (Nm) before the impedance setpoint is integrated."""
    impedance_position_d_filter: float = PyDField(gt=0.0, default=1.0)
    """Divides residual torque to get the impedance setpoint velocity (Nm / (rad/s))."""
    impedance_position_max_offset: float = PyDField(gt=0.0, default=deg2rad(8.0))
    """Maximum absolute difference between impedance setpoint and actual position (rad)."""

    @pyd_model_validator(mode='after')
    def validate_motor_id(self) -> Self:
        assert_in_range(self.id, (0, 0xFD), obj_name="id")
        return self
    
    @pyd_model_validator(mode='after')
    def validate_angle_range_and_homing_offset(self) -> Self:
        if not value_in_range(0, self.angle_range):
            raise ValueError(f"0 must be in angle_range as it's the home position: {self.angle_range}")
        return self


class RobstrideMotor(Motor[RobstrideMotorConfig, _RobParameters]):
    """Class to control a Robstride motor."""

    PARAMS = ROB_PARAMS
    """The telemetry and write_param()/read_param() parameters for a Robstride motor."""

    _in_calibration: bool = False
    """Whether the actuator is currently being calibrated."""
    _skip_write_param_checks: bool = False
    """Host-side mirror of Teensy ``RobMotorConfig.skip_write_param_checks`` (preserved across re-init)."""
    calibration_state: RobstrideCalibrationState = RobstrideCalibrationState(calibrated=False)
    """The current calibration state of the motor."""
    initialized: bool = False
    """Whether the motor has been fully initialized (set to True after motor endpoint found and params updated)."""

    def __init__(
        self, config: RobstrideMotorConfig, system: 'ActuatorSystem[ActuatorSystemConfig, RobstrideMotor]'
    ) -> None:
        super().__init__(config, system)
        self._admin: RobstrideAdminControl = RobstrideAdminControl(self)
        self._init_teensy_motor(allow_reinit=False)
    
    def command_angle_range(self) -> Tuple[float, float]:
        """The (min, max) angle the Teensy clamps commanded positions to: the measured hard-stop range once calibrated,
        otherwise the configured `angle_range`."""
        if self.calibration_state.calibrated:
            return self.calibration_state.calibrated_angle_range
        return self.config.angle_range

    def _init_teensy_motor(self, allow_reinit: bool = False) -> None:
        # One source for the clamp range (PR 12): read_state() reports position clipping against the same range.
        cal_min, cal_max = self.command_angle_range()

        init_payload = RobMotorInitPayload._STRUCT.pack(
            self.id,
            allow_reinit,
            self._skip_write_param_checks,
            self.config.version,
            self.config.max_velocity,
            self.config.max_torque,
            self.config.max_acceleration,
            cal_min,
            cal_max,
            self.calibration_state.homing_offset,
            self.config.direction,
            *self.telemetry.telem_inds,
            self.config.teensy_telemetry_max_size,
        )
        self.comms.send_teensy_message(
            TeensyCommandOpcode.CMD_ROB_INITIALIZE_MOTOR, init_payload, block=True, timeout=0.4
        )
    
    def _on_endpoint_found(self) -> None:
        """Read all the parameters of the endpoint to populate the telemetry manager, then write default params."""
        start_time = self.telemetry.get_latest_timestamp(self.PARAMS.FB_MODE, default=0)

        # Read all the parameters (that we will not eventually read again when calling _write_default_params())
        self.read_firmware_version(block=False)
        time.sleep(_MSG_SPAM_DELAY_MS)
        self.read_device_id(block=False)
        time.sleep(_MSG_SPAM_DELAY_MS)

        for param in [p for p in ROB_READABLE_PARAMS_LIST if p not in ROB_WRITABLE_PARAMS_LIST]:
            self.read_param(param, block=False)
            time.sleep(_MSG_SPAM_DELAY_MS)
        
        self.trigger_feedback_frame(block=False)

        updated_params = ROB_READABLE_PARAMS_LIST + [ROB_PARAMS.FB_MODE]  # Mode accounts for all feedback params
        def _all_params_read() -> bool:
            for param in updated_params:  
                if self.telemetry.get_latest_timestamp(param, default=0) < start_time:
                    return False
            return True

        err_msg = f"Failed to read all parameters for motor {self.config.name}"
        exponential_timeout(2.0, await_true=_all_params_read, start_delay=0.005, max_delay=0.01, msg=err_msg)

        # Check to make sure the config version matches the firmware version
        motor_version = int(self.get_firmware_version().split(".")[1])
        if self.config.version != motor_version:
            raise ValueError(f"[{self.config.name}] Motor firmware version {motor_version} does not "
                             f"match config version {self.config.version}")
        
        # Write the default parameters
        self._write_default_params()
        self.initialized = True
    
    def _write_default_params(self) -> None:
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
        # Make sure we are fully disabled first
        self.disable(clear_faults=True, block=True)

        default_params: List[RobParam[NumericType]] = [  # Params that we just set to their version's default values
            ROB_PARAMS.CUR_KP, ROB_PARAMS.CUR_KI, ROB_PARAMS.CUR_FILT_GAIN, ROB_PARAMS.SPD_KI, ROB_PARAMS.SPD_FILT_GAIN,
            ROB_PARAMS.ADD_OFFSET, ROB_PARAMS.EPSCAN_TIME, ROB_PARAMS.CAN_TIMEOUT, ROB_PARAMS.ZERO_STA, 
            ROB_PARAMS.DAMPER,
        ]
        update_params: List[Tuple[RobParam[NumericType], NumericType]] = [  # Params that we set to specific values
            (ROB_PARAMS.RUN_MODE, RobRunMode.OPERATION),
            (ROB_PARAMS.VEL_MAX, 0.0),
            (ROB_PARAMS.ACC_RAD, self.config.max_acceleration),
            (ROB_PARAMS.ACC_SET, self.config.max_acceleration),
            (ROB_PARAMS.LIMIT_TORQUE, self.config.max_torque),
            (ROB_PARAMS.IQ_REF, _rob_max(ROB_PARAMS.LIMIT_CUR, self.config.version)),
            (ROB_PARAMS.LIMIT_CUR, _rob_max(ROB_PARAMS.LIMIT_CUR, self.config.version)),
            (ROB_PARAMS.LOC_KP, self.config.loc_kp),
            (ROB_PARAMS.SPD_KP, self.config.spd_kp),
        ]
        set_params = [(p, _rob_default(p, self.config.version)) for p in default_params] + update_params

        # Write param defaults for these params
        start_time = self.telemetry.get_latest_timestamp(ROB_PARAMS.FB_MODE, default=0)
        for p, v in set_params:
            self.write_param(p, v, block=False)
            time.sleep(_MSG_SPAM_DELAY_MS)
        
        # Trigger a read param of all params, so we can check that the ones we wrote are correctly written
        # Also if there are ones we didn't write, we can read them to populate the telemetry manager.
        time.sleep(0.015)
        for p in ROB_READABLE_PARAMS_LIST:
            self.read_param(p, block=False)
            time.sleep(_MSG_SPAM_DELAY_MS)

        def _all_params_written() -> bool:
            """Makes sure we get a response after writing with the new value matching the expected value."""
            for param, v in set_params:
                if self.telemetry.get_latest_timestamp(param, default=0) < start_time \
                    or abs(self.telemetry[param, -1] - v) > CHECKED_PARAM_TOLERANCE:
                    return False
            return True
        
        err_msg = f"Failed to write all default parameters for motor {self.config.name}"
        exponential_timeout(2.0, await_true=_all_params_written, start_delay=0.005, max_delay=0.01, msg=err_msg)
    
    def _calibrate(self, load_calibration: Optional[bool] = None, only_load: bool = False, home: bool = True) -> None:
        """Calibrate the actuator.
        
        Args:
            load_calibration: If True, load calibration state from file instead of recalibrating. None uses
                ``config.load_calibration``.
            only_load: If True, only load calibration state, do not recalibrate. `load_calibration` must be True.
            home: If True, home the motor after calibration.
        """
        if load_calibration is None:
            load_calibration = self.config.load_calibration
        if not self.config.requires_calibration:
            return
        if only_load and not load_calibration:
            raise ValueError(f"[{self.config.name}] Cannot only load calibration state without allowing load")
        
        if load_calibration and self._calibration_state_path().exists():
            # Robstride motor encodes sometimes jump by +-2pi when power cycling. Shift to account for this.
            cal_state = RobstrideCalibrationState.json_load(self._calibration_state_path())
            self.calibration_state = cal_state
            debug(f"[{self.config.name}] Loaded calibration state: {cal_state}")

            # Push loaded calibration state so if we read position and need to shift, the shift is in correct frame.
            self._init_teensy_motor(allow_reinit=True)
            pos = self.read_param_await(ROB_PARAMS.FB_POSITION)

            # Check if a shift will put the motor back into position
            if pos > cal_state.calibrated_angle_range[1]:
                if not value_in_range(pos - tau, cal_state.calibrated_angle_range):
                    raise ValueError(f"[{self.config.name}] Motor physical position {pos} is out of calibrated angle "
                                     f"range: {cal_state.calibrated_angle_range}. Shifting by 2pi didn't fix it.")
                cal_state = cal_state.model_copy(update={'homing_offset': cal_state.homing_offset + tau})
            elif pos < cal_state.calibrated_angle_range[0]:
                if not value_in_range(pos + tau, cal_state.calibrated_angle_range):
                    raise ValueError(f"[{self.config.name}] Motor physical position {pos} is out of calibrated angle "
                                     f"range: {cal_state.calibrated_angle_range}. Shifting by 2pi didn't fix it.")
                cal_state = cal_state.model_copy(update={'homing_offset': cal_state.homing_offset - tau})
            
            self.calibration_state = cal_state
            self._init_teensy_motor(allow_reinit=True)  # We can just always reinit, no problem reinit-ing twice
            debug(f"[{self.config.name}] Final (possibly shifted) calibration state: {cal_state}")
            return
        elif only_load:
            raise ValueError(f"[{self.config.name}] Could not load calibration state, path doesn't exist")
        
        if load_calibration:
            info(f"[{self.config.name}] Calibration state file did not exist at: {self._calibration_state_path()}")
        else:
            info(f"[{self.config.name}] `load_calibration` was False, so we are force-recalibrating")
        
        calibrate_robstride_motor(self, home=home)
    
    def _set_calibration_state(self, state: RobstrideCalibrationState) -> None:
        """Set the calibration state for the motor. Save to file."""
        info(f"[{self.config.name}] Setting calibration state: {state}")
        self.calibration_state = state
        self.calibration_state.json_dump(self._calibration_state_path())

        # Update the teensy motor with the new calibration state
        self._init_teensy_motor(allow_reinit=True)
    
    def _send(
        self,
        opcode: TeensyCommandOpcode,
        payload: bytes,
        block: bool = False,
        await_param: Optional[RobParam[NumericType]] = None,
        await_value: Optional[NumericType] = None,
    ) -> None:
        """Send a message to the motor and possibly await a response for a telemetry parameter.
        
        Will always wait for `self.config.message_block_timeout` seconds. Will attempt to send the message 
        `self.config.message_send_attempts` times.

        Args:
            opcode: Teensy command code.
            payload: Bytes to send to the motor.
            block: If True, wait for a telemetry update on ``await_param``.
            await_param: Telemetry parameter whose timestamp indicates a response. Required when ``block``.
            await_value: If set, also require the latest value to match within ``CHECKED_PARAM_TOLERANCE``.
        """
        if block and await_param is None:
            raise ValueError("await_param must be provided if block is True")

        if not block:
            self.comms.send_teensy_message(opcode, payload)
            return

        assert await_param is not None, "await_param must be provided if block is True"
        start_time = self.telemetry.get_latest_timestamp(await_param, default=0.0)

        def _done() -> bool:
            if self.telemetry.get_latest_timestamp(await_param, default=start_time) <= start_time:
                return False
            if await_value is None:
                return True
            return bool(abs(self.telemetry[await_param, -1] - await_value) < CHECKED_PARAM_TOLERANCE)

        for _attempt in range(self.config.message_send_attempts):
            self.comms.send_teensy_message(opcode, payload)
            try:
                exponential_timeout(self.config.message_block_timeout, await_true=_done, start_delay=0.001)
                return
            except TimeoutError:
                continue

        raise TimeoutError(f"[{self.config.name}] Failed to send message {opcode.name} after "
                           f"{self.config.message_send_attempts} attempts")
    
    def get_device_id(self) -> int:
        """Get the device id of the motor.
        
        If we haven't read the device id yet, read it from the motor. Otherwise, return the cached value.
        """
        device_id = int(self.telemetry.get_latest_value(ROB_PARAMS.DEVICE_ID, default=0))
        if device_id == 0:
            return ensure(self.read_device_id(block=True))
        return device_id

    def read_device_id(self, block: bool = False) -> Optional[int]:
        """Get the device id of the motor.

        The id is the 8 CAN data bytes of the broadcast reply, interpreted as a big-endian integer.

        Args:
            block: If True, block until the id is stored and return it.
        """
        payload = RobGetDeviceIdPayload._STRUCT.pack(self.id, self.config.endpoint)
        self._send(TeensyCommandOpcode.CMD_ROB_GET_DEVICE_ID, payload, block, ROB_PARAMS.DEVICE_ID)
        if block:
            return int(self.telemetry[ROB_PARAMS.DEVICE_ID, -1])
        return None
    
    def _fmt_firmware_version(self, version_int: int) -> str:
        """Format the firmware version int into the form '<major>.<version>.<minor>.<micro>'"""
        data = int(version_int).to_bytes(8, "little", signed=False)
        return f"{data[3]}.{data[4]}.{data[5]}.{data[6]}"
    
    def get_firmware_version(self) -> str:
        """Returns the firmware version of the motor in the form "<major>.<version>.<minor>.<micro>", where <version>
           matches the robstride motor version number.
        
        If we haven't read the firmware version yet, read it from the motor. Otherwise, return the cached value.
        """
        version_int = int(self.telemetry.get_latest_value(ROB_PARAMS.FIRMWARE_VERSION, default=0))
        if version_int == 0:
            return ensure(self.read_firmware_version(block=True))
        return self._fmt_firmware_version(version_int)

    def read_firmware_version(self, block: bool = False) -> Optional[str]:
        """Read the motor firmware version from the motor.

        The Teensy stores the version bytes in ``FIRMWARE_VERSION`` telemetry.

        It is stored as big-endian bytes in the form: <0x00><0x00><'V'><major><version><minor><micro><0x07>, where
        <version> matches the robstride motor version number.

        If you use `block=True`, this will return a string in the form "<major>.<version>.<minor>.<micro>".

        Args:
            block: If True, block until the version is stored and return it.
        """
        payload = RobGetFirmwareVersionPayload._STRUCT.pack(self.id, self.config.endpoint)
        self._send(TeensyCommandOpcode.CMD_ROB_GET_FIRMWARE_VERSION, payload, block, ROB_PARAMS.FIRMWARE_VERSION)
        if block:
            return self._fmt_firmware_version(int(self.telemetry[ROB_PARAMS.FIRMWARE_VERSION, -1]))
        return None
    
    def enable(self, block: bool = False, **kwargs: Any) -> None:
        """Send 'enable' command to the motor.

        Args:
            block: If True, block until the response is received and we know the motor is enabled.
            **kwargs: Ignored.
        """
        payload = RobEnablePayload._STRUCT.pack(self.id, self.config.endpoint)
        self._send(TeensyCommandOpcode.CMD_ROB_ENABLE, payload, block, ROB_PARAMS.FB_MODE, RobMotorMode.RUN)

    def disable(self, clear_faults: bool = False, block: bool = False, **kwargs: Any) -> None:
        """Send the 'disable' command to the motor.

        Args:
            clear_faults: If True, clear the fault bits in the disable command.
            block: If True, block until response is received and return it.
            **kwargs: Ignored.
        """
        payload = RobDisablePayload._STRUCT.pack(self.id, self.config.endpoint, clear_faults)
        self._send(TeensyCommandOpcode.CMD_ROB_DISABLE, payload, block, ROB_PARAMS.FB_MODE, RobMotorMode.RESET)

    def set_skip_write_param_checks(self, skip: bool, block: bool = True) -> None:
        """Enable/disable Teensy-side write-param range/clamp checks for this motor.

        When ``skip`` is True, ``CMD_ROB_WRITE_PARAM`` skips motor config limits and default
        param range checks (used during calibration / admin probing). This only affects the
        Teensy ``RobMotorConfig.skip_write_param_checks`` flag — it does not change motor firmware.

        Args:
            skip: If True, skip write-param checks on the Teensy.
            block: If True, wait for the Teensy success/error response.
        """
        self._skip_write_param_checks = skip
        payload = RobSetSkipWriteParamChecksPayload._STRUCT.pack(self.id, self.config.endpoint, skip)
        self.comms.send_teensy_message(
            TeensyCommandOpcode.CMD_ROB_SET_SKIP_WRITE_PARAM_CHECKS, payload, block=block
        )
    
    def set_active_reporting(self, active: bool, scan_time_ms: int = 10, block: bool = False) -> None:
        """Turn on/off active reporting for the motor.

        Args:
            active: If True, turn on active reporting. False to disable.
            scan_time_ms: Time between feedback messages. Minimum is 10ms, max is 327680ms (about 5.5 mins). Note: The
                motor only supports multiples of 5ms, so actual scan time is rounded down to the nearest 5ms.
            block: If True, block until the response is received and we've checked the value was successfully written.
        """
        if scan_time_ms < 10 or scan_time_ms > 327680:
            raise ValueError(f"Invalid scan time: {scan_time_ms}ms. Must be between 10ms and 327680ms.")

        # For the motor, 1 = 10ms, +1 = +5ms
        scan_time = int(scan_time_ms) // 5 - 1
        self.write_param(ROB_PARAMS.EPSCAN_TIME, scan_time, block=block, check=block)

        payload = RobSetActiveReportingPayload._STRUCT.pack(self.id, self.config.endpoint, active)
        self._send(TeensyCommandOpcode.CMD_ROB_SET_ACTIVE_REPORTING, payload, block, ROB_PARAMS.FB_MODE)
    
    def zero_position(self, block: bool = False) -> None:
        """Set the zero position for the motor."""
        payload = RobZeroPositionPayload._STRUCT.pack(self.id, self.config.endpoint)
        self._send(TeensyCommandOpcode.CMD_ROB_ZERO_POSITION, payload, block, ROB_PARAMS.FB_MODE)

    def read_param(
        self, param: RobParam[TNum], block: bool = False, _await_value: Optional[NumericType] = None
    ) -> Optional[TNum]:
        """Read a parameter from the motor. 
        
        Args:
            param: The parameter to read.
            block: If True, block until the response is received and return it.
            _await_value: Used internally to await a specific value. Should not be used directly. Will only send one
                read request and expect the response to be this value.
        """
        # Feedback params are not readable via READ_PARAM; request a feedback frame instead.
        if param.pcode in ROB_FEEDBACK_PARAMS_PCODES:
            self.trigger_feedback_frame(block=block)
            return self.telemetry[param, -1] if block else None
        elif param == ROB_PARAMS.DEVICE_ID:
            self.read_device_id(block=block)
            if block:
                return self.telemetry[param, -1]
            return None

        payload = RobReadParamPayload._STRUCT.pack(self.id, self.config.endpoint, param.pcode)
        self._send(TeensyCommandOpcode.CMD_ROB_READ_PARAM, payload, block, param, await_value=_await_value)
        if block:
            return self.telemetry[param, -1]
        return None

    def read_param_await(self, param: RobParam[TNum]) -> TNum:
        """Read a parameter from the motor, awaiting a response and returning it's value
        
        Args:
            param: The parameter to read.
        """
        return ensure(self.read_param(param, block=True))

    def write_param(
        self, param: RobParam[TNum], value: NumericType, block: bool = False, clamp: bool = False, check: bool = False
    ) -> None:
        """Write a parameter value to the specified motor.

        Args:
            param: The parameter to write the value to.
            value: The value to write to the parameter.
            block: If True, block until the response is received.
            clamp: If True, clamp the value to the range of the parameter.
            check: If True, perform a readback to check that the value was successfully written.
        """
        payload = RobWriteParamPayload._STRUCT.pack(self.id, self.config.endpoint, param.pcode, value, clamp)
        self._send(TeensyCommandOpcode.CMD_ROB_WRITE_PARAM, payload, block, ROB_PARAMS.FB_MODE)
        if check:
            self.read_param(param, block=True, _await_value=value)
    
    def trigger_feedback_frame(self, update_hz: Optional[float] = None, block: bool = False) -> None:
        """Trigger a feedback frame for the motor.

        Args:
            update_hz: Only trigger the feedback frame if the last feedback frame was more than 1/update_hz seconds ago.
            block: If True, block until the response is received and we've checked the value was successfully written.
        """
        if update_hz is not None:
            ts = self.telemetry.get_latest_timestamp(ROB_PARAMS.FEEDBACK_TS, default=0.0)
            if ts + 1.0 / update_hz > currtime():
                return
        self.write_param(ROB_PARAMS.CAN_TIMEOUT, 0, block=block)

    def set_run_mode(self, run_mode: RobRunMode, block: bool = False, check: bool = False) -> None:
        """Set the run mode for the specified motor.

        ``block`` waits for a feedback frame. ``check`` reads the parameter back and waits until it matches.
        """
        self.write_param(ROB_PARAMS.RUN_MODE, int(run_mode), block=block, check=check)

    def set_limit_torque(self, limit_torque: float, block: bool = False, check: bool = False) -> None:
        """Set the limit torque for the motor.

        ``block`` waits for a feedback frame. ``check`` reads the parameter back and waits until it matches.
        """
        self.write_param(ROB_PARAMS.LIMIT_TORQUE, limit_torque, block=block, check=check)

    def set_target_position(
        self,
        target_position: float,
        block: bool = False,
        await_position: bool = False,
        await_timeout: float = 1.0,
        check: bool = False,
    ) -> None:
        """Set the target position for this motor.

        Args:
            target_position: The target position to set in radians.
            block: If True, wait for a feedback frame after the write.
            await_position: If True, wait for the motor to reach the target position.
            await_timeout: The timeout in seconds to wait for the motor to reach the target position.
            check: If True, read ``LOC_REF`` back and wait until it matches ``target_position``.
        """
        self.write_param(ROB_PARAMS.LOC_REF, target_position, block=block, check=check)
        if await_position:
            self.await_param(ROB_PARAMS.FB_POSITION, target_position, 0.01, check_errors=True, timeout=await_timeout)

    def set_target_velocity(self, target_velocity: float, block: bool = False, check: bool = False) -> None:
        """Set the target velocity for this motor.

        ``block`` waits for a feedback frame. ``check`` reads the written speed parameter back and waits until it
        matches.
        """
        last_rm_time = self.telemetry.get_latest_timestamp(ROB_PARAMS.RUN_MODE, default=0.0)
        if timediff(last_rm_time) > 0.5:  # Only require a check if the run mode hasn't updated recently
            self.read_param_await(ROB_PARAMS.RUN_MODE)

        run_mode = RobRunMode(self.telemetry[ROB_PARAMS.RUN_MODE, -1])

        if run_mode == RobRunMode.OPERATION:
            raise ValueError(f"[{self.config.name}] Cannot set target velocity in operation mode on motor "
                             f"\"{self.config.name}\". ")
        elif run_mode == RobRunMode.POSITION_PP:
            self.write_param(ROB_PARAMS.VEL_MAX, abs(target_velocity), block=block, check=check)
        elif run_mode == RobRunMode.VELOCITY:
            self.write_param(ROB_PARAMS.SPD_REF, target_velocity, block=block, check=check)
        elif run_mode == RobRunMode.CURRENT:
            raise ValueError(f"[{self.config.name}] Cannot set target velocity in current mode on motor "
                             f"\"{self.config.name}\". ")
        else:
            raise ValueError(f"[{self.config.name}] Invalid run mode {run_mode} on motor \"{self.config.name}\". ")
    
    def set_target_acceleration(self, target_acceleration: float, block: bool = False, check: bool = False) -> None:
        """Set the target acceleration for this motor.

        ``block`` waits for a feedback frame. ``check`` reads both acceleration parameters back and waits until they
        match.
        """
        self.write_param(ROB_PARAMS.ACC_RAD, target_acceleration, block=block, check=check)
        self.write_param(ROB_PARAMS.ACC_SET, target_acceleration, block=block, check=check)

    def set_target_current(self, target_current: float, block: bool = False, check: bool = False) -> None:
        """Set the target current for this motor.

        ``block`` waits for a feedback frame. ``check`` reads both current parameters back and waits until they match.
        """
        self.write_param(ROB_PARAMS.IQ_REF, target_current, block=block, check=check)
        self.write_param(ROB_PARAMS.LIMIT_CUR, target_current, block=block, check=check)

    def operation_command(
        self, torque: float, angle: float, velocity: float, kp: float, kd: float, clamp: bool = False
    ) -> None:
        """Send an operation control command to the motor.

        Args:
            torque: The target torque in Newtons-meters.
            angle: The target angle in radians.
            velocity: The target velocity in radians per second.
            kp: The proportional gain.
            kd: The derivative gain.
            clamp: If True, clamp the values to the range. Will not clamp if force is True.
        """
        payload = RobOperationControlPayload._STRUCT.pack(
            self.id, self.config.endpoint, torque, angle, velocity, kp, kd, clamp
        )
        self._send(TeensyCommandOpcode.CMD_ROB_OPERATION_CONTROL, payload, False)
    
    def _probe_endpoint(self, endpoint: int, timeout: float = 0.05) -> bool:
        """Probe the endpoint to see if it is a Robstride motor."""
        old_timeout, old_send_attempts = self.config.message_block_timeout, self.config.message_send_attempts

        # Temporarily use a smaller timeout/send attempts for probing
        try:
            object.__setattr__(self.config, "message_block_timeout", 0.05)
            object.__setattr__(self.config, "message_send_attempts", 2)
            self.config.set_endpoint(endpoint)
            
            def _found() -> bool:
                with suppress(TimeoutError):
                    self.read_param(ROB_PARAMS.RUN_MODE, block=True)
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
        param: RobParam[TNum],
        value: NumericType,
        abs_tol: float,
        check_errors: bool = False,
        torque_limit: Optional[float] = None,
        timeout: float = 1.0,
    ) -> TNum:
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
        def _f() -> Optional[TNum]:
            # A feedback param read already requests one frame. A second request here can consume that
            # frame before the wait starts, and a late frame then raises out of the position timeout.
            if (check_errors or torque_limit is not None) and param.pcode not in ROB_FEEDBACK_PARAMS_PCODES:
                self.trigger_feedback_frame(block=False)
            try:
                self.read_param(param, block=True)
            except TimeoutError:
                return None

            if check_errors:
                errors = self.telemetry[ROB_PARAMS.FB_ERRORS, -1]
                if errors != 0:
                    errs_list = [error.name for error in RobMotorError if errors & (1 << error.value)]
                    raise ValueError(f"[{self.config.name}] Errors occurred during wait for parameter "
                                     f"{param.param_name}. Errors: {errs_list}")
            if torque_limit is not None:
                torque = self.telemetry[ROB_PARAMS.FB_TORQUE, -1]
                if abs(torque) > torque_limit:
                    raise ValueError(f"[{self.config.name}] Torque limit exceeded during wait for parameter "
                                     f"{param.param_name}. Torque: {torque}")
            
            param_val = self.telemetry[param, -1]
            
            if abs(float(param_val) - float(value)) < abs_tol:
                return param_val
            return None
        
        msg = f"[{self.config.name}] Failed to reach parameter `{param.param_name}` = {value} within tolerance " \
              f"{abs_tol}. Last value: {self.telemetry.get_latest_value(param)}"
        return exponential_timeout(timeout, await_nonnull=_f, start_delay=0.01, msg=msg)
