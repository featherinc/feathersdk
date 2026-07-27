from feathersdk.robot.actuator_systems.actuator_system import ActuatorSystem, ActuatorSystemConfig
from feathersdk.robot.actuators import SafeStopPolicy
from feathersdk.robot.actuators.ezmotion import EC_PER_ROT, EZMotionMotor, EZMotionMotorConfig, EZPS, EZMotionParam
from feathersdk.utils.feathertypes import TypeVar, Union, Literal, Optional, Any
from feathersdk.utils import FeatherThread, exponential_timeout, NumericRange, try_log_exc
from feathersdk.logging import error
from feathersdk.configs import PyDField, testdef, PyDFrozenBaseModel


class TorsoSystemConfig(ActuatorSystemConfig):
    """Configuration for the torso system."""
    module_name: str = PyDField(default="torso_system")
    """The name of the torso system."""


TTorsoSystemConfig = TypeVar("TTorsoSystemConfig", bound=TorsoSystemConfig)


class TorsoSystem(ActuatorSystem[TTorsoSystemConfig]):
    """A torso system."""

    def __init__(self, config: TTorsoSystemConfig):
        super().__init__(config)


_EZMOTION_DISTANCE_PER_ROTATION_MM = 3.973
"""The distance traveled per full rotation of the lift motor in millimeters."""

_DECEL_STOP_DIST_MARGIN_MULT = 1.1
"""Extra stopping-distance margin when decelerating to account for stale velocity readings."""


class _EZMotionActionRecalibrate:
    """An action to recalibrate the EZMotion motor."""
    pass


class _EZMotionActionReadParam(PyDFrozenBaseModel):
    """An action to read a parameter from the EZMotion motor."""
    param: EZMotionParam
    """The parameter to read from the motor."""


class _EZMotionActionSetPosition(PyDFrozenBaseModel):
    """An action to set the position of the EZMotion motor."""
    position: int
    """The position to set the motor to in encoder counts."""
    velocity: Optional[float] = None
    """The velocity to set the motor to in encoder counts per second. If None, the velocity will be set to the target
       velocity of the lift motor."""


_EZMotionAction = Union[None, _EZMotionActionRecalibrate, _EZMotionActionSetPosition, _EZMotionActionReadParam]


class EZMotionTorsoSystemConfig(TorsoSystemConfig):
    """Configuration for the EZMotion torso system."""
    safe_stop_policy: SafeStopPolicy = PyDField(default=SafeStopPolicy.CANNOT_ENTER_SAFE_STOP)
    """The safe stop policy for the torso system."""
    lift_motor: EZMotionMotorConfig
    """The configuration for the torso lift motor."""
    direction: Literal[1, -1] = PyDField(default=1)
    """The direction of the torso lift motor. 1 means encoder counts increase as the height increases, -1 means encoder
       counts increase as the height decreases."""
    max_height_mm: float = PyDField(gt=50, le=2000, **testdef(100.0))
    """The maximum height of the torso in millimeters from the bottom."""
    min_height_mm: float = PyDField(gt=0, le=500, **testdef(20.0))
    """The minimum height of the torso in millimeters from the bottom."""
    decelerate_stop_in_velocity_control: bool = PyDField(default=True)
    """Whether to decelerate when setting the velocity to 0 in update_velocity()."""


class EZMotionTorsoSystem(TorsoSystem[EZMotionTorsoSystemConfig]):
    """An EZMotion torso system."""

    lift_motor: EZMotionMotor[EZMotionMotorConfig]
    """The lift motor."""

    def __init__(self, config: EZMotionTorsoSystemConfig):
        super().__init__(config)

        self._enabled = False
        self._next_action: _EZMotionAction = None
        self._height_range = NumericRange(self.config.min_height_mm, self.config.max_height_mm)

        # Store the last position/velocity so we can decelerate when needed
        self._last_position = 0
        self._last_velocity = 0

        self.lift_motor = EZMotionMotor(self.config.lift_motor, self)
    
    def _initialize(self, allow_load: bool = False) -> None:
        self._handler_thread = FeatherThread(
            step_target=self._handler_func,
            run_once=False,
            name="EZMotionTorsoSystemHandler",
            operating_frequency=self.config.operating_frequency,
            sleep_between_steps=True,
        ).start()
        self.recalibrate(allow_load=allow_load, block=True)
        self._enabled = True

    def _handler_func(self) -> None:
        """Function called within the handler thread to handle the torso system."""
        with try_log_exc(msg="Failed to perform action in EZMotionTorsoSystemHandler"):
            # Update the motor state and check for errors (Only once we've initialized the motor)
            if self.lift_motor.calibration_state.calibrated:
                self.lift_motor.read_state()
                if self.lift_motor.has_error():
                    error(f"Lift motor has errors: {self.lift_motor.get_errors()}")
            
            # Perform the next action
            if self._next_action is None:
                return
            elif isinstance(self._next_action, _EZMotionActionRecalibrate):
                self.lift_motor._calibrate()
                
                # Set the max and min position limits
                if self.config.direction == 1:
                    self.lift_motor.write_param(EZPS.max_position_limit, 0)
                    self.lift_motor.write_param(EZPS.min_position_limit, -self._distance_to_encoder_counts(
                        self.config.max_height_mm - self.config.min_height_mm
                    ))
                else:
                    self.lift_motor.write_param(EZPS.min_position_limit, 0)
                    self.lift_motor.write_param(EZPS.max_position_limit, self._distance_to_encoder_counts(
                        self.config.max_height_mm - self.config.min_height_mm
                    ))
            
            elif isinstance(self._next_action, _EZMotionActionSetPosition):
                self._last_position, self._last_velocity = self._next_action.position, self._next_action.velocity

                
                self.lift_motor.go_to(self._next_action.position, velocity=self._next_action.velocity)
            elif isinstance(self._next_action, _EZMotionActionReadParam):
                self.lift_motor.read_param(self._next_action.param)
            else:
                self._next_action = None
                raise ValueError(f"Invalid action: {self._next_action}")
            
            self._next_action = None
    
    def await_action_complete(self) -> None:
        """Waits until the last sent action is complete."""
        exponential_timeout(self.lift_motor.config.homing_timeout, await_true=lambda: self._next_action is None)
    
    def recalibrate(self, allow_load: bool = False, block: bool = False) -> None:
        """Recalibrate the lift motor.
        
        Args:
            allow_load: If True, allow the torso system to load calibration state from file instead of recalibrating.
            block: Whether to block the current thread until the recalibration is complete.
        """
        if allow_load:
            raise NotImplementedError("Automatic recalibration is not implemented yet")
        
        self._next_action = _EZMotionActionRecalibrate()
        if block:
            self.await_action_complete()
    
    def disable(self) -> None:
        """Disable the torso system."""
        self.lift_motor.disable()
        self._enabled = False
    
    def go_to(self, height: float, velocity: float = None, block: bool = False) -> None:
        """Go to the given height from the bottom of the torso.
        
        Args:
            height: The height to go to in millimeters from the bottom of the torso.
            velocity: The velocity to go to in millimeters per second. If None, the velocity will be set to the target
                velocity of the lift motor. Must be positive.
            block: Whether to block the current thread until the action has been confirmed sent/received by the motor.
        """
        if not self._enabled:
            raise RuntimeError("Torso system is not enabled")
        if velocity < 0:
            raise ValueError("Velocity must be positive")
        
        velocity = self._distance_to_encoder_counts(velocity) if velocity is not None else None
        self._next_action = _EZMotionActionSetPosition(position=self._height_to_pos(height), velocity=velocity)
        if block:
            self.await_action_complete()
    
    def update_velocity(self, velocity: float, block: bool = False) -> None:
        """Update the velocity of the torso system.

        Velocity is set by targeting the top/bottom of the height range with the given velocity.
        
        Args:
            velocity: The velocity to update the torso system to in millimeters per second. Set negative to move torso
                down, positive to move up.
            block: Whether to block the current thread until the action has been confirmed sent/received by the motor.
        """
        height = self.config.max_height_mm if velocity >= 0 else self.config.min_height_mm
        self.go_to(height, velocity=abs(velocity), block=block)
    
    def get_height(self, fresh_value: bool = False) -> float:
        """Get the current height from the bottom of the torso.
        
        Args:
            fresh_value: Whether to get the current height from the motor's telemetry. If False, the last value read
                from the motor will be returned (which should update at ~self.config.operating_frequency Hz)
        """
        if fresh_value:
            self._next_action = _EZMotionActionReadParam(param=EZPS.position)
            self.await_action_complete()
        return self._pos_to_height(self.lift_motor.telemetry.get_latest_value(EZPS.position))
    
    def get_velocity(self) -> float:
        """Get the current velocity of the torso in millimeters per second."""
        self._next_action = _EZMotionActionReadParam(param=EZPS.velocity)
        self.await_action_complete()
        return self._encoder_counts_to_velocity(self.lift_motor.telemetry.get_latest_value(EZPS.velocity))
    
    def _distance_to_encoder_counts(self, distance: float) -> int:
        """Convert a distance in millimeters to encoder counts of the lift motor."""
        return int(distance / _EZMOTION_DISTANCE_PER_ROTATION_MM * EC_PER_ROT)
    
    def _encoder_counts_to_distance(self, encoder_counts: Union[int, float]) -> float:
        """Convert a number of encoder counts to a distance in millimeters."""
        return encoder_counts / EC_PER_ROT * _EZMOTION_DISTANCE_PER_ROTATION_MM
    
    def _encoder_counts_to_velocity(self, encoder_counts_per_second: float) -> float:
        """Convert velocity from encoder counts per second to millimeters per second."""
        return self.config.direction * self._encoder_counts_to_distance(encoder_counts_per_second)
    
    def _height_to_pos(self, height: float) -> int:
        """Convert a height from the bottom of the torso to a target position in encoder counts."""
        if height not in self._height_range:
            raise ValueError(f"Height {height} is not in the valid range of {self._height_range}")
        
        # Need total distance to travel. Must be - if direction is 1, + if direction is -1, so flip operands.
        return self.config.direction * self._distance_to_encoder_counts(height - self.config.max_height_mm)
    
    def _pos_to_height(self, position: int) -> float:
        """Convert a position in encoder counts to a height from the bottom of the torso."""
        # abs(EC) is distance in mm from max height, no matter the direction.
        height = self.config.max_height_mm - abs(self._encoder_counts_to_distance(position))
        
        if height not in self._height_range:
            raise ValueError(f"Height {height} is not in the valid range of {self._height_range}")
        
        return height

    def _abort_impl(self) -> None:
        """Abort the torso system."""
        self._handler_thread.terminate()
        self.lift_motor.disable()
