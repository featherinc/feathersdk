import time
from contextlib import suppress
from math import tau
from operator import index
from feathersdk.robot.actuators.motor import Motor, MotorConfig
from feathersdk.utils import exponential_timeout, currtime, timediff
from feathersdk.utils.feathertypes import TYPE_CHECKING, Any, List, NamedTuple, Optional, Sequence, Tuple
from feathersdk.configs import PyDField, TEST_DEFAULT
from feathersdk.quill_defs.python_qdefs.tchl_qdef import (
    TCHL_PARAMS, TCHLControlMode, TCHLFaultCode, TCHLFeedbackFrame, TCHLMotorInitPayload, TCHLParam, TCHLVersion,
    TCHLPositionControlPayload, TCHLReadParamPayload, TCHLRequestFeedbackPayload, TCHLSetControlWordPayload,
    TCHLState, TCHLStatusFlag, TCHLTorqueControlPayload, TCHLVelocityControlPayload, TCHLWriteParamPayload,
    _TCHLParameters, TCHL_BRAKE_RELEASE_VALUE, TCHL_ENCODER_COUNTS_PER_MOTOR_REV, TCHL_MAX_CAN_ID, TCHL_MIN_CAN_ID,
    TCHL_SAVE_CONFIG_VALUE, TCHL_SPEED_FULL_SCALE, TCHL_SPEED_FULL_SCALE_RPM, TCHL_TORQUE_LIMIT,
    tchl_reduction_ratio,
)
from feathersdk.quill_defs.python_qdefs.teensy_commands_qdef import TeensyCommandOpcode

if TYPE_CHECKING:
    from feathersdk.robot.actuator_systems.actuator_system import ActuatorSystem, ActuatorSystemConfig


_FEEDBACK_READ_ATTEMPTS = 3
"""Reading a feedback frame rereads when a new frame lands mid-read. Frames arrive milliseconds apart and a read takes
microseconds, so a second attempt almost always succeeds."""

_INT32_MIN, _INT32_MAX = -(1 << 31), (1 << 31) - 1
"""The range of a position, which the motor takes as a signed 32-bit number of encoder counts."""

_SELECTABLE_CONTROL_MODES = (
    TCHLControlMode.POSITION, TCHLControlMode.VELOCITY, TCHLControlMode.TORQUE, TCHLControlMode.ZERO,
)
"""The control modes the SDK can put a motor in. The synchronous modes need frames the firmware does not send."""


def tchl_rpm_to_speed(rpm: float) -> int:
    """Convert a speed in rpm at the motor (before the gearbox) to the motor's speed units."""
    return round(rpm * TCHL_SPEED_FULL_SCALE / TCHL_SPEED_FULL_SCALE_RPM)


def tchl_speed_to_rpm(speed: int) -> float:
    """Convert a speed in the motor's speed units to rpm at the motor (before the gearbox)."""
    return speed * TCHL_SPEED_FULL_SCALE_RPM / TCHL_SPEED_FULL_SCALE


def tchl_fault_name(fault_code: int) -> str:
    """Name of a TCHL fault code, for messages. A code the manual does not list is named by its number."""
    try:
        return TCHLFaultCode(fault_code).name
    except ValueError:
        return f"UNKNOWN_0x{fault_code:03X}"


def _param_name(param: TCHLParam[Any]) -> str:
    """Name of a parameter, for messages. Quill types `param_name` as `str`, but ctypes hands it over as `bytes`."""
    name: Any = param.param_name
    return name.decode() if isinstance(name, bytes) else str(name)


class TCHLFeedback(NamedTuple):
    """Feedback frame 1 from a TCHL motor: what the motor is doing. Every value came from the same frame."""
    position: int
    """Actual position in motor encoder counts."""
    velocity: int
    """Actual speed in the motor's speed units (see `tchl_speed_to_rpm`)."""
    torque: int
    """Actual torque in 0.1% of rated torque."""
    state: int
    """Whether a warning or fault is active. A `TCHLState` value."""
    enabled: bool
    """Whether the motor is enabled."""
    timestamp: float
    """When the Teensy received the frame, in seconds (`FEEDBACK1_TS`)."""


class TCHLDemand(NamedTuple):
    """Feedback frame 2 from a TCHL motor: what the motor is demanding of itself. Every value came from the same
    frame."""
    position: int
    """Demanded position in motor encoder counts."""
    velocity: int
    """Demanded speed in the motor's speed units (see `tchl_speed_to_rpm`)."""
    torque: int
    """Demanded torque in 0.1% of rated torque."""
    timestamp: float
    """When the Teensy received the frame, in seconds (`FEEDBACK2_TS`)."""


class TCHLStatus(NamedTuple):
    """Feedback frame 3 from a TCHL motor: its status word, decoded, and its fault. Every value came from the same
    frame."""
    position_deviation: int
    """Difference between the demanded and the actual position, in motor encoder counts."""
    enabled: bool
    """Whether the motor is enabled."""
    target_reached: bool
    """Whether the position target has been reached."""
    state: int
    """Whether a warning or fault is active. A `TCHLState` value."""
    paused: bool
    """Whether the motor is paused."""
    emergency_stop: bool
    """Whether the motor is emergency stopped."""
    zeroed: bool
    """In zeroing mode: whether the current position was set as zero."""
    fault_code: int
    """The active fault or warning, 0 if there is none. Usually a `TCHLFaultCode` value; see `tchl_fault_name`."""
    timestamp: float
    """When the Teensy received the frame, in seconds (`FEEDBACK3_TS`)."""


class TCHLMotorConfig(MotorConfig):
    """The config for a TCHL motor.

    Speeds are in the motor's speed units, where `TCHL_SPEED_FULL_SCALE` (32767) is 6000 rpm at the motor, before the
    gearbox. Torques are in 0.1% of the motor's rated torque. Use `tchl_rpm_to_speed` to convert a speed.
    """
    id: int = PyDField(ge=TCHL_MIN_CAN_ID, le=TCHL_MAX_CAN_ID, json_schema_extra={TEST_DEFAULT: 1})
    """The motor's CAN ID. 0 is the broadcast address of the motor's control frame, so it cannot be a motor."""
    version: TCHLVersion = PyDField(json_schema_extra={TEST_DEFAULT: TCHLVersion.TCHL_17_101})
    """The motor model. See `TCHLVersion`. Once the motor is found, its `REDUCTION_RATIO` must match this model."""
    requires_calibration: bool = PyDField(default=False)
    """The motor keeps the zero it was given with `zero_position()`, so the bare motor needs no calibration."""
    max_speed: int = PyDField(ge=0, le=TCHL_SPEED_FULL_SCALE, default=TCHL_SPEED_FULL_SCALE // 2)
    """Safety limit: largest speed, in either direction, the firmware will command. Default is 3000 rpm at the motor."""
    max_torque: int = PyDField(ge=0, le=TCHL_TORQUE_LIMIT, default=1000)
    """Safety limit: largest torque, in either direction, the firmware will command. Default is the rated torque."""
    teensy_telemetry_max_size: int = PyDField(gt=0, le=0xFFFF, default=300)
    """Cap sent to the Teensy for each parameter ring. Actual size might be smaller."""
    teensy_message_timeout: float = PyDField(gt=0.0, le=10.0, default=0.1)
    """The timeout in seconds to wait for the Teensy to acknowledge a message."""
    message_block_timeout: float = PyDField(gt=0.0, le=10.0, default=0.1)
    """The timeout in seconds to wait for a telemetry update when blocking."""
    message_send_attempts: int = PyDField(gt=0, default=3)
    """The number of attempts to send a register read or write to the motor when awaiting a response."""
    enable_timeout: float = PyDField(gt=0.0, le=10.0, default=1.0)
    """The timeout in seconds to wait for the motor to report that it is enabled (or disabled) when blocking."""
    enable_settle_time: float = PyDField(ge=0.0, le=10.0, default=0.5)
    """Seconds a blocking `enable()` takes at least. The motor ignores command frames sent earlier than about 500 ms
       after it was enabled."""


class TCHLMotor(Motor[TCHLMotorConfig, _TCHLParameters]):
    """A TCHL (Tongchuan harmonic lightweight) joint module, driven over plain CAN 2.0.

    The motor runs in one control mode at a time (`set_control_mode`), and only takes the command that belongs to that
    mode: `set_position` in position mode, `set_velocity` in speed mode, `set_torque` in torque mode. It answers each
    of those commands with feedback frame 1, and sends nothing on its own except a fault frame when a fault occurs.

    Positions, speeds and torques are in the motor's own units; see `TCHLMotorConfig`. The synchronous control modes
    and CAN-FD are not supported.
    """

    PARAMS = TCHL_PARAMS
    """The telemetry and read_param()/write_param() parameters for a TCHL motor."""

    def __init__(self, config: TCHLMotorConfig, system: 'ActuatorSystem[ActuatorSystemConfig, Any]'):
        super().__init__(config, system)

        self._enable_commanded = False
        """The enable bit of the control word last sent. The motor takes the whole control word at once, so pausing or
        emergency stopping has to repeat it."""

        pyld = TCHLMotorInitPayload._STRUCT.pack(
            self.id, False, self.config.version, self.config.max_speed, self.config.max_torque,
            *self.telemetry.telem_inds, self.config.teensy_telemetry_max_size,
        )
        self.comms.send_teensy_message(TeensyCommandOpcode.CMD_TCHL_INITIALIZE_MOTOR, pyld, block=True, timeout=1)

    def _on_endpoint_found(self) -> None:
        """Read the registers and feedback the SDK depends on, and pick up whether the motor is already enabled.

        The `REDUCTION_RATIO` the motor reports has to be the one its `version` names.
        """
        ratio = self.read_param_await(TCHL_PARAMS.REDUCTION_RATIO)
        expected = tchl_reduction_ratio[self.config.version]
        if ratio != expected:
            raise ValueError(f"[{self.config.name}] Reduction ratio {ratio} does not match "
                             f"`{self.config.version.name}`, which is {expected}")
        for param in (TCHL_PARAMS.FIRMWARE_VERSION, TCHL_PARAMS.CONTROL_MODE):
            self.read_param(param)
        self._enable_commanded = self.read_feedback(request=True).enabled
        self.request_feedback(TCHLFeedbackFrame.FRAME_3, block=True)

    def _calibrate(self, load_calibration: Optional[bool] = None, only_load: bool = False, home: bool = True) -> None:
        """Does nothing: the bare motor keeps its zero. Mechanisms built on it may override."""
        if only_load and load_calibration is False:
            raise ValueError(f"[{self.config.name}] Cannot only load calibration state without allowing load")

    def _probe_endpoint(self, endpoint: int, timeout: float = 0.25) -> bool:
        """Probe the CAN bus index for this TCHL motor by reading its program version.

        Only accepts a reply that the firmware recorded as arriving on `endpoint`. Otherwise a slow reply to the probe
        of the previous bus would be credited to this one.
        """
        old_timeout, old_send_attempts = self.config.message_block_timeout, self.config.message_send_attempts
        try:
            object.__setattr__(self.config, "message_block_timeout", 0.05)
            object.__setattr__(self.config, "message_send_attempts", 2)
            self.config.set_endpoint(endpoint)

            def _found() -> bool:
                with suppress(TimeoutError):
                    self.read_param(TCHL_PARAMS.FIRMWARE_VERSION)
                    return int(self.telemetry.get_latest_value(TCHL_PARAMS.BUS)) == endpoint
                return False

            with suppress(TimeoutError):
                exponential_timeout(timeout, await_true=_found)
                return True

            self.config.clear_endpoint()
            return False
        finally:
            object.__setattr__(self.config, "message_block_timeout", old_timeout)
            object.__setattr__(self.config, "message_send_attempts", old_send_attempts)

    ###########
    # Sending #
    ###########

    def _send(
        self,
        opcode: TeensyCommandOpcode,
        payload: bytes,
        await_param: Optional[TCHLParam[Any]] = None,
        attempts: int = 1,
        wait_for_teensy: bool = True,
    ) -> None:
        """Send a message to the motor, and if `await_param` is given, wait for a telemetry update of it.

        Args:
            opcode: The Teensy command to send.
            payload: The packed payload of the command.
            await_param: Wait for this parameter to update. Pass a `FEEDBACKn_TS` parameter to wait for a feedback
                frame.
            attempts: How many times to send the message while waiting. Only resend a message that is safe to repeat.
            wait_for_teensy: Wait for the Teensy to acknowledge the message, which raises if the firmware rejected it.
                Always done when `await_param` is given.

        Raises:
            TimeoutError: The Teensy did not acknowledge the message, or `await_param` did not update.
            TeensyError: The firmware rejected the message.
        """
        if await_param is None:
            if wait_for_teensy:
                self.comms.send_teensy_message(opcode, payload, block=True, timeout=self.config.teensy_message_timeout)
            else:
                self.comms.send_teensy_message(opcode, payload)
            return

        # Compare against the param's previous Teensy-stamped value, not the host clock: the two clocks are only synced
        # to within a few milliseconds, which could make a fresh reply look old (or an old one look fresh).
        start_stamp = self.telemetry.get_latest_timestamp(await_param, default=0.0)

        def _done() -> bool:
            return self.telemetry.get_latest_timestamp(await_param, default=start_stamp) > start_stamp

        for _attempt in range(attempts):
            self.comms.send_teensy_message(opcode, payload, block=True, timeout=self.config.teensy_message_timeout)
            try:
                exponential_timeout(self.config.message_block_timeout, await_true=_done, start_delay=0.001)
                return
            except TimeoutError:
                continue

        raise TimeoutError(f"[{self.config.name}] No reply to `{opcode.name}` after {attempts} attempt(s)")

    def _set_control_word(self, pause: bool = False, emergency_stop: bool = False) -> None:
        """Send the control word: the enable bit last commanded, plus the given pause and emergency stop bits. The
        motor does not reply to it."""
        pyld = TCHLSetControlWordPayload._STRUCT.pack(
            self.id, self.config.endpoint, self._enable_commanded, pause, emergency_stop,
        )
        self._send(TeensyCommandOpcode.CMD_TCHL_SET_CONTROL_WORD, pyld)

    #############
    # Registers #
    #############

    def read_param(self, param: TCHLParam[int], block: bool = True) -> Optional[int]:
        """Send a request to read a register from the motor.

        Feedback values (the `FB_*` parameters) are not registers. They update when the motor sends a feedback frame;
        use `read_feedback()`, `read_demand()` and `read_status()` for them.

        Args:
            param: The register parameter to read.
            block: Whether to block until we get a response from the motor.

        Returns:
            The register's value, or None if not blocking.
        """
        if not param.readable:
            raise ValueError(f"[{self.config.name}] `{_param_name(param)}` is not a register; read it from "
                             f"telemetry")

        pyld = TCHLReadParamPayload._STRUCT.pack(self.id, self.config.endpoint, param.pcode)
        if not block:
            self._send(TeensyCommandOpcode.CMD_TCHL_READ_PARAM, pyld)
            return None
        self._send(TeensyCommandOpcode.CMD_TCHL_READ_PARAM, pyld, param, attempts=self.config.message_send_attempts)
        return int(self.telemetry[param, -1])

    def read_param_await(self, param: TCHLParam[int]) -> int:
        """Read a register from the motor and wait for a response."""
        value = self.read_param(param, block=True)
        assert value is not None
        return value

    def write_param(self, param: TCHLParam[int], value: int, block: bool = True, verify: bool = False) -> None:
        """Write a register of the motor. Takes effect at once, but is lost at power off unless saved with
        `save_config()`.

        Args:
            param: The register to write. Must be writable.
            value: The value to write. Must be within the register's `min_value` and `max_value`.
            block: Wait for the motor's acknowledgement.
            verify: Whether to verify the write by reading the register back and checking it matches the written value.
        """
        name, value = _param_name(param), index(value)
        if not param.writable:
            raise ValueError(f"[{self.config.name}] `{name}` is not a writable register")
        if not param.min_value <= value <= param.max_value:
            raise ValueError(f"[{self.config.name}] `{name}` value {value} must be in "
                             f"[{param.min_value}, {param.max_value}]")

        pyld = TCHLWriteParamPayload._STRUCT.pack(self.id, self.config.endpoint, param.pcode, value)
        if block or verify:
            self._send(TeensyCommandOpcode.CMD_TCHL_WRITE_PARAM, pyld, param,
                       attempts=self.config.message_send_attempts)
        else:
            self._send(TeensyCommandOpcode.CMD_TCHL_WRITE_PARAM, pyld)

        if verify:
            readback = self.read_param_await(param)
            if readback != value:
                raise RuntimeError(f"[{self.config.name}] Wrote `{name}`={value} but read back {readback}")

    def set_control_mode(self, mode: TCHLControlMode) -> None:
        """Set the control mode, which decides which command the motor takes. See `TCHLControlMode`.

        NOTE: enabling the motor in `TCHLControlMode.ZERO` makes its current position the zero position. Use
        `zero_position()` for that rather than selecting the mode by hand.
        """
        if mode not in _SELECTABLE_CONTROL_MODES:
            raise ValueError(f"[{self.config.name}] Unsupported control mode: {mode!r}")
        self.write_param(TCHL_PARAMS.CONTROL_MODE, mode, verify=True)

    def save_config(self) -> None:
        """Store the motor's registers so they survive a power cycle."""
        self.write_param(TCHL_PARAMS.SAVE_CONFIG, TCHL_SAVE_CONFIG_VALUE)

    def soft_reset(self) -> None:
        """Restart the drive. It comes back disabled, and may not acknowledge the request before it restarts."""
        self._enable_commanded = False
        self.write_param(TCHL_PARAMS.SOFT_RESET, 1, block=False)

    def reset_faults(self) -> None:
        """Disable the motor, then clear its fault. Faults the manual marks as not resettable need a power cycle.

        The motor is disabled first so that it cannot start moving the moment the fault clears.
        """
        self.disable()
        self.write_param(TCHL_PARAMS.FAULT_RESET, 1)

    def force_brake_release(self, release: bool = True) -> None:
        """Release (or engage again) the brake of a disabled motor. DANGER: a released joint is free to fall.

        The motor only accepts this while it is disabled, and engages the brake again by itself the next time it is
        enabled and then disabled.

        Args:
            release: True to release the brake, False to engage it.
        """
        if self._enable_commanded:
            raise RuntimeError(f"[{self.config.name}] The brake can only be forced while the motor is disabled")
        self.write_param(TCHL_PARAMS.FORCE_BRAKE_RELEASE, TCHL_BRAKE_RELEASE_VALUE if release else 0)

    def _set_can_id(self, can_id: int) -> None:
        """Change the motor's CAN ID, save it, and restart the drive so it takes effect.

        Do not use unless you know what you are doing! After this, the motor answers on the new ID, and this object
        (which keeps the old ID) no longer reaches it.

        Args:
            can_id: The new CAN ID.
        """
        self.disable()
        self.write_param(TCHL_PARAMS.CAN_ID, can_id)
        self.save_config()
        self.soft_reset()

    ######################
    # Enable and disable #
    ######################

    def _await_enabled(self, enabled: bool) -> None:
        """Wait for the motor to report that it is enabled (or disabled), asking it for feedback until it does."""
        def _matches() -> bool:
            with suppress(TimeoutError):
                return self.read_feedback(request=True).enabled == enabled
            return False

        exponential_timeout(
            self.config.enable_timeout, await_true=_matches, start_delay=0.01,
            msg=f"[{self.config.name}] Motor did not report being {'enabled' if enabled else 'disabled'}. "
                f"Check `read_status(request=True)` for a fault."
        )

    def enable(self, block: bool = True, **kwargs: Any) -> None:
        """Enable the motor, clearing a pause or emergency stop. A faulted motor stays disabled: see `reset_faults()`.

        Args:
            block: Wait for the motor to report that it is enabled, and for `config.enable_settle_time` to pass since
                the request. The motor ignores commands sent earlier than that. If False, the caller must wait itself.
            **kwargs: Ignored.
        """
        start_time = currtime()
        self._enable_commanded = True
        self._set_control_word()
        if not block:
            return

        # A motor that stays disabled (EG: it has a fault) must not be left with its enable bit set, or it would start
        # up by itself as soon as whatever keeps it disabled clears.
        try:
            self._await_enabled(True)
        except TimeoutError:
            self.disable()
            raise
        remaining = self.config.enable_settle_time - timediff(start_time)
        if remaining > 0:
            time.sleep(remaining)

    def disable(self, block: bool = False, **kwargs: Any) -> None:
        """Disable the motor, clearing a pause or emergency stop. How it stops is set by `DISABLE_STOP_MODE`.

        Args:
            block: Wait for the motor to report that it is disabled.
            **kwargs: Ignored.
        """
        self._enable_commanded = False
        self._set_control_word()
        if block:
            self._await_enabled(False)

    def pause(self) -> None:
        """Pause the motor without disabling it. Cleared by `resume()`, `enable()` or `disable()`."""
        self._set_control_word(pause=True)

    def resume(self) -> None:
        """Clear a pause."""
        self._set_control_word()

    def emergency_stop(self) -> None:
        """Emergency stop the motor. Cleared by `enable()` or `disable()`."""
        self._set_control_word(emergency_stop=True)

    ############
    # Commands #
    ############

    def _send_command(self, opcode: TeensyCommandOpcode, payload: bytes, block: bool) -> None:
        """Send a position, velocity or torque command. The motor answers each of them with feedback frame 1.

        A command is never resent: a relative move that did arrive would be made twice.
        """
        if block:
            self._send(opcode, payload, TCHL_PARAMS.FEEDBACK1_TS)
        else:
            self._send(opcode, payload, wait_for_teensy=False)

    def set_position(self, position: int, speed: int, relative: bool = False, block: bool = False) -> None:
        """Move to a position. The motor must be enabled and in position mode. It plans the move itself, using the
        `ACCELERATION_TIME` and `DECELERATION_TIME` registers.

        Args:
            position: The target position in motor encoder counts.
            speed: The speed to move at, in the motor's speed units. Must be within [0, `config.max_speed`].
            relative: If True, `position` is relative to the motor's current target. Otherwise it is absolute.
            block: Wait for the motor's reply (feedback frame 1), which only says the command arrived, not that the
                move is done. See `read_status()` for that.
        """
        if not _INT32_MIN <= position <= _INT32_MAX:
            raise ValueError(f"[{self.config.name}] Position {position} does not fit in 32 bits")
        if not 0 <= speed <= self.config.max_speed:
            raise ValueError(f"[{self.config.name}] Speed {speed} must be in [0, {self.config.max_speed}]")

        pyld = TCHLPositionControlPayload._STRUCT.pack(self.id, self.config.endpoint, position, speed, relative)
        self._send_command(TeensyCommandOpcode.CMD_TCHL_POSITION_CONTROL, pyld, block)

    def set_velocity(self, speed: int, block: bool = False) -> None:
        """Run at a speed. The motor must be enabled and in speed mode. It ramps to the speed using the
        `ACCELERATION_TIME` and `DECELERATION_TIME` registers.

        Args:
            speed: The target speed in the motor's speed units. Must be within +/- `config.max_speed`.
            block: Wait for the motor's reply (feedback frame 1).
        """
        if not -self.config.max_speed <= speed <= self.config.max_speed:
            raise ValueError(f"[{self.config.name}] Speed {speed} must be within +/- {self.config.max_speed}")

        pyld = TCHLVelocityControlPayload._STRUCT.pack(self.id, self.config.endpoint, speed)
        self._send_command(TeensyCommandOpcode.CMD_TCHL_VELOCITY_CONTROL, pyld, block)

    def set_torque(self, torque: int, block: bool = False) -> None:
        """Apply a torque. The motor must be enabled and in torque mode. It ramps to the torque at the `TORQUE_RAMP`
        register's rate, and limits its speed to the `TORQUE_SPEED_LIMIT` register.

        Args:
            torque: The target torque in 0.1% of rated torque. Must be within +/- `config.max_torque`.
            block: Wait for the motor's reply (feedback frame 1).
        """
        if not -self.config.max_torque <= torque <= self.config.max_torque:
            raise ValueError(f"[{self.config.name}] Torque {torque} must be within +/- {self.config.max_torque}")

        pyld = TCHLTorqueControlPayload._STRUCT.pack(self.id, self.config.endpoint, torque)
        self._send_command(TeensyCommandOpcode.CMD_TCHL_TORQUE_CONTROL, pyld, block)

    def zero_position(self) -> None:
        """Make the motor's current position its zero position. Leaves the motor disabled.

        This is the manual's "zeroing method one": the motor is put in zeroing mode and enabled, which sets the zero.
        The motor is put back in the position, speed or torque mode it was in, or in position mode if it was in any
        other mode. It is never left in zeroing mode, where the next enable would set the zero again.

        Raises:
            TimeoutError: The motor did not report the zero as set within `config.calibration_timeout`.
        """
        previous_mode = self.read_param_await(TCHL_PARAMS.CONTROL_MODE)
        restore_mode = TCHLControlMode.POSITION
        if previous_mode in (TCHLControlMode.POSITION, TCHLControlMode.VELOCITY, TCHLControlMode.TORQUE):
            restore_mode = TCHLControlMode(previous_mode)

        self.disable(block=True)
        try:
            self.set_control_mode(TCHLControlMode.ZERO)
            self.enable(block=False)
            exponential_timeout(
                self.config.calibration_timeout,
                await_true=lambda: self.read_status(request=True).zeroed,
                start_delay=0.01,
                msg=f"[{self.config.name}] Motor did not report its zero position as set",
            )
        finally:
            self.disable()
            self.set_control_mode(restore_mode)

    ############
    # Feedback #
    ############

    def request_feedback(self, frame: TCHLFeedbackFrame = TCHLFeedbackFrame.FRAME_1, block: bool = False) -> None:
        """Ask the motor to send one of its feedback frames. The values land in telemetry.

        Args:
            frame: Which feedback frame to ask for.
            block: Whether to block until the frame arrives.
        """
        pyld = TCHLRequestFeedbackPayload._STRUCT.pack(self.id, self.config.endpoint, int(frame))
        if not block:
            self._send(TeensyCommandOpcode.CMD_TCHL_REQUEST_FEEDBACK, pyld, wait_for_teensy=False)
            return

        stamps = {
            TCHLFeedbackFrame.FRAME_1: TCHL_PARAMS.FEEDBACK1_TS,
            TCHLFeedbackFrame.FRAME_2: TCHL_PARAMS.FEEDBACK2_TS,
            TCHLFeedbackFrame.FRAME_3: TCHL_PARAMS.FEEDBACK3_TS,
        }
        self._send(TeensyCommandOpcode.CMD_TCHL_REQUEST_FEEDBACK, pyld, stamps[TCHLFeedbackFrame(frame)],
                   attempts=self.config.message_send_attempts)

    def _read_frame(self, stamp_param: TCHLParam[float], params: Sequence[TCHLParam[int]]) -> Tuple[List[int], float]:
        """Read the latest values of one feedback frame, and the frame's timestamp.

        The Teensy writes a frame's `FEEDBACKn_TS` after the frame's values, so an unchanged timestamp across the read
        means every value is from that frame.

        Raises:
            ValueError: The motor has not sent this frame yet.
            RuntimeError: The frame changed during every attempt to read it (telemetry is broken).
        """
        try:
            for _ in range(_FEEDBACK_READ_ATTEMPTS):
                stamp = self.telemetry[stamp_param, -1]
                values = [int(self.telemetry[param, -1]) for param in params]
                if self.telemetry[stamp_param, -1] == stamp:
                    return values, float(stamp)
        except IndexError:  # an empty telemetry ring
            raise ValueError(f"[{self.config.name}] No `{_param_name(stamp_param)[:-3]}` frame yet; ask for "
                             f"one with `request_feedback()`") from None
        raise RuntimeError(f"[{self.config.name}] Feedback changed during each of {_FEEDBACK_READ_ATTEMPTS} reads")

    def read_feedback(self, request: bool = False) -> TCHLFeedback:
        """Read position, speed, torque, fault state and the enabled bit from one feedback frame 1.

        The motor sends this frame in reply to every position, velocity and torque command, so it is fresh while the
        motor is being commanded. Prefer this over the separate getters when using values together.

        Args:
            request: Ask the motor for a new frame first, and wait for it. Otherwise read the latest one received.
        """
        if request:
            self.request_feedback(TCHLFeedbackFrame.FRAME_1, block=True)
        params = TCHL_PARAMS
        (position, velocity, torque, state, enabled), stamp = self._read_frame(
            params.FEEDBACK1_TS,
            (params.FB_POSITION, params.FB_VELOCITY, params.FB_TORQUE, params.FB_STATE, params.FB_ENABLED),
        )
        return TCHLFeedback(position, velocity, torque, state, bool(enabled), stamp)

    def read_demand(self, request: bool = False) -> TCHLDemand:
        """Read the position, speed and torque the motor is demanding of itself, from one feedback frame 2.

        The motor only sends this frame when asked.

        Args:
            request: Ask the motor for a new frame first, and wait for it. Otherwise read the latest one received.
        """
        if request:
            self.request_feedback(TCHLFeedbackFrame.FRAME_2, block=True)
        params = TCHL_PARAMS
        (position, velocity, torque), stamp = self._read_frame(
            params.FEEDBACK2_TS, (params.FB_POSITION_DEMAND, params.FB_VELOCITY_DEMAND, params.FB_TORQUE_DEMAND),
        )
        return TCHLDemand(position, velocity, torque, stamp)

    def read_status(self, request: bool = False) -> TCHLStatus:
        """Read the position deviation, status and fault from one feedback frame 3.

        The motor only sends this frame when asked.

        Args:
            request: Ask the motor for a new frame first, and wait for it. Otherwise read the latest one received.
        """
        if request:
            self.request_feedback(TCHLFeedbackFrame.FRAME_3, block=True)
        params = TCHL_PARAMS
        (deviation, status_word, fault_code), stamp = self._read_frame(
            params.FEEDBACK3_TS, (params.FB_POSITION_DEVIATION, params.FB_STATUS_WORD, params.FB_FAULT_CODE),
        )
        return TCHLStatus(
            position_deviation=deviation,
            enabled=bool(status_word & TCHLStatusFlag.ENABLED),
            target_reached=bool(status_word & TCHLStatusFlag.TARGET_REACHED),
            state=(status_word >> 2) & 0x3,
            paused=bool(status_word & TCHLStatusFlag.PAUSED),
            emergency_stop=bool(status_word & TCHLStatusFlag.EMERGENCY_STOP),
            zeroed=bool(status_word & TCHLStatusFlag.ZEROED),
            fault_code=fault_code,
            timestamp=stamp,
        )

    def has_error(self) -> bool:
        """Ask the motor for its status and check if it has a fault. A warning is not a fault."""
        return self.read_status(request=True).state == TCHLState.FAULT

    def get_position(self) -> int:
        """Get the position in motor encoder counts from the latest feedback frame 1."""
        return int(self.telemetry.get_latest_value(TCHL_PARAMS.FB_POSITION))

    def get_velocity(self) -> int:
        """Get the speed in the motor's speed units from the latest feedback frame 1."""
        return int(self.telemetry.get_latest_value(TCHL_PARAMS.FB_VELOCITY))

    def get_torque(self) -> int:
        """Get the torque in 0.1% of rated torque from the latest feedback frame 1."""
        return int(self.telemetry.get_latest_value(TCHL_PARAMS.FB_TORQUE))

    #########
    # Units #
    #########

    @property
    def counts_per_output_revolution(self) -> int:
        """Position counts in one revolution of the motor's output, from the motor's `REDUCTION_RATIO` register."""
        ratio = int(self.telemetry.get_latest_value(TCHL_PARAMS.REDUCTION_RATIO, default=0))
        if ratio <= 0:
            raise ValueError(f"[{self.config.name}] Reduction ratio unknown; is the motor found and initialized?")
        return TCHL_ENCODER_COUNTS_PER_MOTOR_REV * ratio

    def counts_to_output_radians(self, counts: int) -> float:
        """Convert a position in motor encoder counts to an angle of the motor's output in radians."""
        return counts * tau / self.counts_per_output_revolution

    def output_radians_to_counts(self, angle: float) -> int:
        """Convert an angle of the motor's output in radians to a position in motor encoder counts."""
        return round(angle * self.counts_per_output_revolution / tau)
