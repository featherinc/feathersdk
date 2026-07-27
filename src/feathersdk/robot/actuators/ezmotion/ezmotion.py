import time
import numpy as np
from feathersdk.robot.actuators.motor import Motor, MotorConfig
from feathersdk.utils import UniqueIntEnum, NumericRange, exponential_timeout, currtime
from feathersdk.telemetry import TelemetryParameterSet, TelemetryParameter, ParquetDataMonitor
from feathersdk.utils.feathertypes import *
from feathersdk.configs import PyDField, pyd_model_validator, PyDFrozenBaseModel, PyDBeforeValidator
from canopen import RemoteNode


if TYPE_CHECKING:
    from feathersdk.robot.actuator_systems.actuator_system import ActuatorSystem


EDS_FILENAME = "ezmotion.eds"

EC_PER_ROT = 65536
"""The number of encoder counts per rotation of the motor."""


class EZMotionControlMode(UniqueIntEnum):
    """EZMotion motor control modes."""
    AutoTuning = -4
    INLCalibration = -3
    RotorAlignment = -2
    Position = 1
    Velocity = 3
    Torque = 4
    Homing = 6
    CSP = 8
    CSV = 9
    CST = 10


class EZMotionHomingMethod(UniqueIntEnum):
    """EZMotion homing methods."""
    # Home using max torque methods
    TorqueUp = -3
    TorqueDown = -2

    # Unused/No homing
    Reserved = -1
    NoHoming = 0

    # Home using switches
    # Lots here, I might fill them in later, maybe not. Just want to have the min/max values recorded
    #...
    IndexPulseEarlier = 33
    IndexPulseLater = 34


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
    def get_errors(error_status: int) -> list['EZMotionError']:
        """Get the errors from the error status word."""
        return [e for e in EZMotionError if error_status & (1 << e.value)]


EZMotionParamValueType = Union[float, int, EZMotionControlMode, EZMotionHomingMethod]
TEZMotionParamVal = TypeVar("TEZMotionParamVal", bound=EZMotionParamValueType)


EZMotionIdx = Annotated[Tuple[int, int], PyDBeforeValidator(lambda v: (v, 0) if isinstance(v, int) else v)]


class EZMotionParam(TelemetryParameter[TEZMotionParamVal], Generic[TEZMotionParamVal]):
    idx: EZMotionIdx = PyDField()
    """The canopen register index and subindex. Can be Tuple[idx, subidx] or int for 0 subindex."""
    range: Optional[NumericRange] = PyDField(default=None)
    """The range of values for the parameter."""
    default: TEZMotionParamVal
    """The default value for the parameter."""

    @pyd_model_validator(mode='after')
    def _set_default_range(self):
        if self.range is None:
            self.range = NumericRange(0, 2**(8*self.itemsize) - 1) if self.is_signed else \
                NumericRange(-2**(8*self.itemsize - 1), 2**(8*self.itemsize - 1) - 1)
        return self
    
    @pyd_model_validator(mode='after')
    def _validate_idx(self):
        NumericRange(0, 0xFFFF).assert_in_range(self.idx[0], obj_name=f"{self.__class__.__name__}.idx[0]")
        NumericRange(0, 0xFF).assert_in_range(self.idx[1], obj_name=f"{self.__class__.__name__}.idx[1]")
        return self
    
    def is_within_range(self, value: NumericType) -> bool:
        """Checks if value is within the acceptible range for the parameter"""
        return value in self.range
    
    @property
    def readable(self) -> bool:
        return self.mode in ["r", "rw"]
    
    @property
    def writable(self) -> bool:
        return self.mode in ["w", "rw"]
    
    def __repr__(self) -> str:
        return f"{self.__class__.__name__}.{self.name}"


class EZMotionParamSet(TelemetryParameterSet[EZMotionParam[TEZMotionParamVal], TEZMotionParamVal]):
    """EZMotion motor parameters
    
    There are 65536 encoder counts per revolution of the motor, see ``ENCODER_COUNTS_PER_REVOLUTION``.
    """

    control_word: EZMotionParam[int] = EZMotionParam(idx=0x6040, mode="rw", dtype=np.uint16, default=0)
    """Used to send setup/control commands to the motor via bit flags.

    ::

        Bits  | Name           | Description
        ------|----------------|------------
        15:11 | Op-specific    | Depends on the operation mode. See below.
        10    | Reserved       | Unused
        9     | Op-specific    | Depends on the operation mode. See below.
        8     | Halt           | Enable halt
        7     | Fault Reset    | Change from 0 to 1 to reset internal fault registers
        6:4   | Op-specific    | Depends on the operation mode. See below.
        3     | Enable Op      | Enable operation mode
        2     | Quick Stop     | Enable quick stop mode
        1     | Enable Voltage | Enable voltage to the motor (don't listen to the docs, this does have an effect)
        0     | Switch On      | Enable the power stage switch

    Operation-specific bits:

    - Position (PP) Mode:
      * 15-9, 5: Unused
      * 6: 0 = absolute position mode, 1 = relative position mode
      * 4: Set new target position. On rising edge, new target position/profile parameters are applied.

    - Homing Mode:
      * 15-9, 6-5: Unused
      * 4: 0 = no homing, 1 = homing enabled
    """
    status_word: EZMotionParam[int] = EZMotionParam(idx=0x6041, mode="r", dtype=np.uint16, default=0)
    """Shows current state of the motor.

    ::

        Bits  | Name                  | Description
        ------|-----------------------|------------
        15:12 | Op-specific           | Depends on the operation mode. See below.
        11    | Internal Limit Active | 1 if in position mode and the position limit is reached
        10    | Op-specific           | Depends on the operation mode. See below.
        9     | Remote                | If set, parameters may be modified by communication. (Not sure what that means...)
        8     | Op-specific           | Depends on the operation mode. See below.
        7     | Warning               | If set, a warning condition is present
        6     | Switch On Disabled    | If set, the driver is in the switch on disabled state
        5     | Quick Stop            | 1 = quick stop is able to perform, 0 = quick stop is active (or unable to perform)
        4     | Voltage Enabled       | Always set to 1
        3     | Fault                 | If a fault ocurrs, this bit is set
        2     | Operation Enabled     | Indicates whether the current operation mode is active/enabled
        1     | Switch On             | If set, the driver is in the switch on state
        0     | Ready to Switch On    | If set, the driver is ready to switch on

    Operation-specific bits:

    - Position (PP) Mode:
      * 15-14, 8: Unused
      * 13: 1 = a new set point is allowed, 0 = previous set point is still in progress
      * 12: following error - 1 if position following error is too large
      * 10: target reached - 1 if the target position has been reached

    - Homing Mode:
      * 15-14, 8: Unused
      * 13: homing error - 1 if homing error is present, 0 if no error
      * 12: homing complete - 1 if homing is complete, 0 if not complete (not started or in progress)
      * 10: target reached - 1 if the set point is reached
    """
    operation_mode: EZMotionParam[EZMotionControlMode] = EZMotionParam(
        idx=0x6060, mode="rw", dtype=np.int8, default=EZMotionControlMode.Position, range=EZMotionControlMode.range()
    )
    """The current operation mode of the motor."""
    position: EZMotionParam[int] = EZMotionParam(idx=0x6064, mode="r", dtype=np.int32, default=0)
    """The current position of the motor in encoder counts."""
    target_position: EZMotionParam[int] = EZMotionParam(idx=0x607A, mode="rw", dtype=np.int32, default=0)
    """The target position of the motor in encoder counts."""
    min_position_limit: EZMotionParam[int] = EZMotionParam(idx=(0x607D, 1), mode="rw", dtype=np.int32, default=2**31-1)
    """The minimum position limit of the motor in encoder counts."""
    max_position_limit: EZMotionParam[int] = EZMotionParam(idx=(0x607D, 2), mode="rw", dtype=np.int32, default=-2**31)
    """The maximum position limit of the motor in encoder counts."""
    profile_velocity: EZMotionParam[int] = EZMotionParam(idx=0x6081, mode="rw", dtype=np.uint32, default=655360)
    """The target velocity of the motor in encoder counts per second."""
    profile_acceleration: EZMotionParam[int] = EZMotionParam(idx=0x6083, mode="rw", dtype=np.uint32, default=3276800)
    """The target acceleration of the motor in encoder counts per second squared."""
    profile_deceleration: EZMotionParam[int] = EZMotionParam(idx=0x6084, mode="rw", dtype=np.uint32, default=3276800)
    """The target deceleration of the motor in encoder counts per second squared."""
    homing_torque: EZMotionParam[int] = EZMotionParam(idx=(0x2070, 1), mode="rw", dtype=np.uint16, default=500)
    """The torque to trigger homing detection in per-mil of rated torque."""
    homing_offset: EZMotionParam[int] = EZMotionParam(idx=0x607C, mode="rw", dtype=np.int32, default=0)
    """After finding homing position, move this many encoder counts away from homing position to set zero position."""
    homing_method: EZMotionParam[EZMotionHomingMethod] = EZMotionParam(
        idx=0x6098, mode="rw", dtype=np.int8, default=EZMotionHomingMethod.TorqueUp, range=EZMotionHomingMethod.range()
    )
    """The method to use for homing."""
    homing_speed_other: EZMotionParam[int] = EZMotionParam(idx=(0x6099, 1), mode="rw", dtype=np.uint32, default=65536)
    """Other spede thing"""
    homing_speed_zero: EZMotionParam[int] = EZMotionParam(idx=(0x6099, 2), mode="rw", dtype=np.uint32, default=65536)
    """The speed to use for homing when detecting the zero position (IE: torque homing, not switch homing)."""
    homing_acceleration: EZMotionParam[int] = EZMotionParam(idx=0x609A, mode="rw", dtype=np.uint32, default=0)
    """The acceleration to use for homing."""
    error_status: EZMotionParam[int] = EZMotionParam(idx=(0x200B, 0x0B), mode="r", dtype=np.uint16, default=0)
    """Current error status of the motor."""
    velocity: EZMotionParam[int] = EZMotionParam(idx=0x606C, mode="r", dtype=np.int32, default=0)
    """The current velocity of the motor in encoder counts per second."""
    torque: EZMotionParam[int] = EZMotionParam(
        idx=0x6077, mode="r", dtype=np.int16, default=0, range=NumericRange(-3000, 3000)
    )
    """The current torque of the motor in per-mil of rated torque."""
    current: EZMotionParam[int] = EZMotionParam(
        idx=0x6078, mode="r", dtype=np.int16, default=0, range=NumericRange(-3000, 3000)
    )
    """The current of the motor in per-mil of rated current."""
    temperature: EZMotionParam[int] = EZMotionParam(
        idx=0x2040, mode="r", dtype=np.uint16, default=0, range=NumericRange(-40, 125)
    )
    """The temperature of the motor in degrees Celsius."""
    _node_id: EZMotionParam[int] = EZMotionParam(idx=0x2101, mode="w", dtype=np.uint16, default=0)
    """Set the node ID of the motor. For internal use only."""
    _store_parameters: EZMotionParam[int] = EZMotionParam(idx=0x200D, mode="w", dtype=np.uint16, default=0)
    """Store the parameters of the motor. For internal use only."""


def build_control_word(
    enable_op: bool = False, 
    quick_stop: bool = True, 
    fault_reset: bool = False, 
    switch_on: bool = False,
    disable_power: bool = False,
    new_position: bool = False,
) -> int:
    """Create a control work value from a set of parameters."""
    power = 0b00 if disable_power else 0b10
    return power | (switch_on << 0) | (quick_stop << 2) | (enable_op << 3) | (new_position << 4) | (fault_reset << 7)


EZPS = EZMotionParamSet()
"""EZMotion parameter set."""
    

class EZMotionMotorConfig(MotorConfig):
    """The config for the EZMotion motor."""
    target_velocity: int = PyDField(ge=1, le=EC_PER_ROT * 20, default=EC_PER_ROT * 2)
    """The target velocity for the motor in encoder counts per second."""
    target_acceleration: int = PyDField(ge=1, le=EC_PER_ROT * 100, default=EC_PER_ROT * 50)
    """The target acceleration for the motor in encoder counts per second squared."""
    target_deceleration: int = PyDField(ge=1, le=EC_PER_ROT * 100, default=EC_PER_ROT * 50)
    """The target deceleration for the motor in encoder counts per second squared."""
    homing_torque: int = PyDField(ge=1, le=3000, default=750)
    """The torque to trigger homing detection in per-mil of rated torque."""
    homing_offset: int = PyDField(ge=EC_PER_ROT // 10, le=EC_PER_ROT * 50, default=EC_PER_ROT * 2)
    """After finding homing position, move this many encoder counts away from homing position to set zero position."""
    homing_speed: int = PyDField(ge=1, le=EC_PER_ROT * 5, default=EC_PER_ROT * 5)
    """The speed to use for homing in encoder counts per second."""
    homing_acceleration: int = PyDField(ge=1, le=EC_PER_ROT * 100, default=EC_PER_ROT * 50)
    """The acceleration to use for homing in encoder counts per second squared."""
    homing_timeout: float = PyDField(ge=0.1, le=120, default=60)
    """The timeout in seconds to wait for the motor to reach the homing position."""
    message_retry_delay: float = PyDField(gt=0.0, le=1.0, default=0.03)
    """The delay in seconds to wait between message send attempts."""
    message_send_attempts: int = PyDField(gt=0, default=10)
    """The number of attempts to send a message to the motor when awaiting a response."""


class EZMotionCalibrationState(PyDFrozenBaseModel):
    """The calibration state of an EZMotion motor."""
    calibrated: bool = PyDField(default=True)
    """Whether the motor is calibrated."""
    calibration_time: float = PyDField(init=False, default_factory=currtime)
    """The system time when the calibration was performed."""


class EZMotionMotor(Motor[EZMotionMotorConfig, EZMotionParamSet, EZMotionParam[TEZMotionParamVal], TEZMotionParamVal]):
    """Ezmotion motor."""

    _in_calibration: bool = False
    """Whether the actuator is currently being calibrated."""
    calibration_state = EZMotionCalibrationState(calibrated=False)
    """The calibration state of the motor."""
    node: Optional[RemoteNode] = None
    """The canopen node for the motor. Used to access the motor's SDOs."""

    PARAM_SET: EZMotionParamSet = EZMotionParamSet()
    """The parameter set for EZMotion motors."""

    def __init__(self, config: EZMotionMotorConfig, system: Optional['ActuatorSystem']):
        super().__init__(config, system)
        self.eds_path = Path(__file__).parent / EDS_FILENAME
        self.node = None
        self._monitor: Optional[ParquetDataMonitor] = None

    def _on_endpoint_found(self) -> None:
        """Read all the parameters of the endpoint to populate the telemetry manager"""
        if self.has_error():
            raise RuntimeError(f"Motor has errors, cannot initialize: {self.get_errors()}")
        self.read_state()
    
    def _calibrate(self, allow_load: bool = False, home: bool = True) -> None:
        """Calibrate the motor.
        
        Args:
            allow_load: If True, allow the motor to load calibration state from file instead of recalibrating.
            home: Unused. Motor will always be at home after calibration.
        """
        # If we are already calibrated, return early
        if allow_load and self._calibration_state_path().exists():
            self._set_calibration_state(EZMotionCalibrationState.json_load(self._calibration_state_path()))
            return
        
        # Prepare calibration parameters and start calibration
        if self.has_error():
            raise RuntimeError(f"Motor has errors, cannot calibrate: {self.get_errors()}")
        self._in_calibration = True
        self.write_param(EZPS.control_word, build_control_word(enable_op=False, switch_on=False, disable_power=True))
        self.disable()
        self.set_operation_mode(EZMotionControlMode.Homing)
        self.enable()
        self.write_param(EZPS.homing_method, EZMotionHomingMethod.TorqueUp)
        self.write_param(EZPS.homing_torque, self.config.homing_torque)
        self.write_param(EZPS.homing_speed_other, self.config.homing_speed)
        self.write_param(EZPS.homing_speed_zero, self.config.homing_speed)
        self.write_param(EZPS.homing_acceleration, self.config.homing_acceleration)
        self.write_param(EZPS.homing_offset, self.config.homing_offset)
        self._transition_to_new_position()

        exponential_timeout(
            self.config.homing_timeout,
            await_true=lambda: self.read_param(EZPS.status_word) & (1 << 12),
            start_delay=0.01,
            msg=f"Failed to reach homing position after {self.config.homing_timeout} seconds"
        )

        self._set_calibration_state(EZMotionCalibrationState(calibrated=True))
        self._in_calibration = False
    
    def _set_calibration_state(self, state: EZMotionCalibrationState) -> None:
        """Set the calibration state for the motor. Save to file."""
        self.calibration_state = state
        self.calibration_state.json_dump(self._calibration_state_path())
    
    def go_to(self, position: int, velocity: Optional[int] = None, acceleration: Optional[int] = None) -> None:
        """Go to the given position in encoder counts.
        
        Args:
            position: The position to go to in encoder counts.
            velocity: The velocity to go to in encoder counts per second. If None, the velocity will be set to the 
                target velocity of the motor.
            acceleration: The acceleration to go to in encoder counts per second squared. If None, the acceleration will
                be set to the target acceleration of the motor.
        """
        velocity = self.config.target_velocity if velocity is None else velocity
        acceleration = self.config.target_acceleration if acceleration is None else acceleration

        self.set_operation_mode(EZMotionControlMode.Position)
        self.enable()
        self.set_target_velocity(velocity)
        self.set_target_acceleration(acceleration)
        self.set_target_deceleration(acceleration)
        self.set_target_position(position, transition_now=False)
        self._transition_to_new_position()

    def _monitor_callback(
        self, cmd_type: int, value: TEZMotionParamVal, command: int, subindex: Optional[int]
    ) -> None:
        """Callback function for the monitor thread.
        
        Args:
            cmd_type: The type of command that was executed. 0 for read, 1 for write.
            value: The value that was written/read.
            command: The command that was executed.
            subindex: The subindex that was executed. Can be None/0 for no subindex.
        """
        if self._monitor is not None:
            subindex = 0 if subindex is None else subindex
            self._monitor.append((cmd_type, float(value), command, subindex))
    
    def write_param(self, param: EZMotionParam[TEZMotionParamVal], value: TEZMotionParamVal) -> None:
        """Write a parameter value to the motor. """
        if not param.writable:
            raise ValueError(f"EZMotion parameter \"{param.name}\" is not writable")
        if not param.is_within_range(value):
            raise ValueError(f"Value {value} out of range for {param.name}: {param.range}")

        # Messages seem to fail for no reason sometimes, not sure if it's the motor or canopen
        attempts = self.config.message_send_attempts
        for _try in range(attempts):
            try:
                if param.idx[1] == 0:  # Can't double-index if no subindex
                    self._monitor_callback(1, value, param.idx[0], None)
                    self.node.sdo[param.idx[0]].raw = value
                else:
                    self._monitor_callback(1, value, param.idx[0], param.idx[1])
                    self.node.sdo[param.idx[0]][param.idx[1]].raw = value
            except Exception:
                time.sleep(self.config.message_retry_delay)
                continue
            break
        else:
            raise RuntimeError(f"Failed to write parameter {param.name} after {attempts} attempts")
        
        self.telemetry.append(param, value)
    
    def read_param(self, param: EZMotionParam[TEZMotionParamVal]) -> TEZMotionParamVal:
        """Read a parameter value from the motor."""
        if not param.readable:
            raise ValueError(f"EZMotion parameter \"{param.name}\" is not readable")

        # Messages seem to fail for no reason sometimes, not sure if it's the motor or canopen
        attempts = self.config.message_send_attempts
        for _try in range(attempts):
            try:
                if param.idx[1] == 0:
                    raw = self.node.sdo[param.idx[0]].raw
                    self._monitor_callback(0, raw, param.idx[0], None)
                else:
                    raw = self.node.sdo[param.idx[0]][param.idx[1]].raw
                    self._monitor_callback(0, raw, param.idx[0], param.idx[1])
            except Exception:
                time.sleep(self.config.message_retry_delay)
                continue
            break
        else:
            raise RuntimeError(f"Failed to read parameter {param.name} after {attempts} attempts")
        
        result = type(param.default)(raw)
        self.telemetry.append(param, result)
        return result
    
    def _set_node_id(self, node_id: int) -> None:
        """Set the node ID of the motor."""
        self.write_param(EZPS._node_id, node_id)
        # Store values in NVM so they don't revert to default on power cycle
        self.write_param(EZPS._store_parameters, 0x65766173)  # "save" in hex

    def enable(self) -> None:
        """Enable the motor."""
        self.write_param(EZPS.control_word, build_control_word(enable_op=True, switch_on=True))
    
    def disable(self) -> None:
        """Disable the motor."""
        self.write_param(EZPS.control_word, build_control_word(enable_op=False, switch_on=False))
    
    def reset_faults(self) -> None:
        """Reset the faults for the motor and disable it."""
        self.write_param(EZPS.control_word, build_control_word(enable_op=False, switch_on=False, fault_reset=True))
    
    def set_operation_mode(self, operation_mode: EZMotionControlMode) -> None:
        """Set the operation mode for the motor."""
        self.write_param(EZPS.operation_mode, operation_mode)
    
    def _transition_to_new_position(self) -> None:
        """Transition to the new position. Will enable the motor if disabled."""
        self.write_param(EZPS.control_word, build_control_word(enable_op=True, switch_on=True, new_position=True))
    
    def set_target_position(self, target_position: int, transition_now: bool = True) -> None:
        """Set the target position for this motor in encoder counts.
        
        Args:
            target_position: The target position to set in encoder counts.
            transition_now: Whether to tell the motor to begin transitioning to the new position immediately.
        """
        self.write_param(EZPS.target_position, target_position)
        if transition_now:
            self._transition_to_new_position()
    
    def set_target_velocity(self, target_velocity: int) -> None:
        """Set the target velocity for this motor in encoder counts per second."""
        self.write_param(EZPS.profile_velocity, target_velocity)
    
    def set_target_acceleration(self, target_acceleration: int) -> None:
        """Set the target acceleration for this motor in encoder counts per second squared."""
        self.write_param(EZPS.profile_acceleration, target_acceleration)
    
    def set_target_deceleration(self, target_deceleration: int) -> None:
        """Set the target deceleration for this motor in encoder counts per second squared."""
        self.write_param(EZPS.profile_deceleration, target_deceleration)
    
    def read_state(self) -> None:
        """Read all of the important state parameters from the motor."""
        for param in [EZPS.position, EZPS.error_status, EZPS.velocity, EZPS.torque, EZPS.current, EZPS.temperature]:
            self.read_param(param)
    
    def has_error(self) -> bool:
        """Check if the motor has any errors."""
        return (self.read_param(EZPS.status_word) & (1 << 3)) > 0
    
    def get_errors(self) -> list['EZMotionError']:
        """Get the errors from the motor."""
        return EZMotionError.get_errors(self.read_param(EZPS.error_status))
    
    def _probe_endpoint(self, endpoint: str) -> bool:
        """Should be implemented by subclasses. Probe the endpoint for the actuator. Should return True if the actuator
           was found on the endpoint, False otherwise."""
        try:
            self.node = self.comms.add_canopen_node(endpoint, self.config.id, self.eds_path)
        except Exception:
            return False
        
        # Use a small timeout/send attempts for probing
        old_timeout, old_send_attempts = self.config.message_retry_delay, self.config.message_send_attempts
        try:
            object.__setattr__(self.config, "message_retry_delay", 0.0)
            object.__setattr__(self.config, "message_send_attempts", 2)
            
            self.read_param(EZPS.status_word)
            return True
        except Exception:
            self.comms.remove_canopen_node(endpoint, self.config.id)
            return False
        finally:
            object.__setattr__(self.config, "message_retry_delay", old_timeout)
            object.__setattr__(self.config, "message_send_attempts", old_send_attempts)
    
    def _compliance_mode_step(self) -> None:
        """Nothing to do for ezmotion in compliance mode"""
        pass
    
    def _compliance_mode_init(self) -> None:
        """Stop moving the lift"""
        self.disable()
