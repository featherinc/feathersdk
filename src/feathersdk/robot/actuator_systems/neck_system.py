import math
from feathersdk.robot.actuators.robstride import RobstrideMotor, RobstrideMotorConfig, RobstrideRunMode
from feathersdk.robot.actuator_systems import ActuatorSystemConfig, ActuatorSystem
from feathersdk.configs import PyDField
from feathersdk.utils.feathertypes import TypeVar, Generic, Optional
from feathersdk.robot.actuators import calibrate_actuator_group
from feathersdk.logging import info


class NeckSystemConfig(ActuatorSystemConfig):
    """Configuration for the neck system."""
    module_name: str = PyDField(default="neck_system")
    """The name of the actuator system."""


TNeckSystemConfig = TypeVar("TNeckSystemConfig", bound=NeckSystemConfig)
"""Type variable for the neck system configuration."""


class NeckSystem(ActuatorSystem[TNeckSystemConfig], Generic[TNeckSystemConfig]):
    """A neck system."""


class RobstrideNeckSystemConfig(NeckSystemConfig):
    pitch_motor: RobstrideMotorConfig
    """The configuration for the pitch motor."""
    yaw_motor: RobstrideMotorConfig
    """The configuration for the yaw motor."""
    multithreaded_calibration: bool = PyDField(default=True)
    """Whether to calibrate the motors in a multi-threaded manner."""


class RobstrideNeckSystem(NeckSystem[RobstrideNeckSystemConfig]):
    """Platform for controlling Robstride neck motors (pitch and yaw)"""

    yaw_motor: RobstrideMotor[RobstrideMotorConfig]
    """The yaw motor."""
    pitch_motor: RobstrideMotor[RobstrideMotorConfig]
    """The pitch motor."""

    def __init__(self, config: RobstrideNeckSystemConfig):
        super().__init__(config)
        self.yaw_motor = RobstrideMotor(self.config.yaw_motor, self)
        self.pitch_motor = RobstrideMotor(self.config.pitch_motor, self)
    
    def _initialize(self, allow_load: Optional[bool] = None):
        """Initialize the neck platform. Called after all motors have been initialized."""
        try:
            self.recalibrate(allow_load=allow_load)

            # Write default parameters and enable the motor
            for motor in [self.yaw_motor, self.pitch_motor]:
                motor.set_run_mode(RobstrideRunMode.Position, block=True)
                motor.enable(block=True)
                motor.set_target_velocity(motor.config.max_velocity, block=True)
                motor.set_target_acceleration(motor.config.max_acceleration, block=True)
                motor.set_target_position(0, block=True)
            
            self.is_initialized = True
        except:  # Disable all motors if initialization fails.
            for motor in [self.yaw_motor, self.pitch_motor]:
                motor.disable()
            raise
    
    def recalibrate(self, allow_load: Optional[bool] = None) -> None:
        """Recalibrate the neck system.
        
        Args:
            allow_load: If True, allow the neck system to load calibration state from file instead of recalibrating.
                If None, use the per-actuator config's `allow_load_calibration` value.
        """
        acts = [self.pitch_motor, self.yaw_motor]
        calibrate_actuator_group(acts, allow_load=allow_load, multithreaded=self.config.multithreaded_calibration)

    def go_to(self, pitch: float = None, yaw: float = None, block: bool = False):
        """Set target position for neck movement.
        
        Args:
            pitch (float, optional): Target pitch angle in radians. None to keep current target.
            yaw (float, optional): Target yaw angle in radians. None to keep current target.
            block (bool, optional): If True, block until the response is received and we've checked that the value
                was successfully written. (Not waiting until the target position is reached)
        """
        if pitch is not None and not math.isnan(pitch):
            self.pitch_motor.set_target_position(pitch, block=block)
        if yaw is not None and not math.isnan(yaw):
            self.yaw_motor.set_target_position(yaw, block=block)

    def set_speed(self, pitch_speed: float = None, yaw_speed: float = None, block: bool = False) -> None:
        """Set the speed for the neck motors.
        
        Args:
            pitch_speed (float, optional): The target speed for the pitch motor in radians per second. None to keep 
                current speed.
            yaw_speed (float, optional): The target speed for the yaw motor in radians per second. None to keep 
                current speed.
            block (bool, optional): If True, block until the response is received and we've checked that the value
                was successfully written. (Not waiting until the target speed is reached)
        """
        if pitch_speed is not None and not math.isnan(pitch_speed):
            self.pitch_motor.set_target_velocity(pitch_speed, block=block)
        if yaw_speed is not None and not math.isnan(yaw_speed):
            self.yaw_motor.set_target_velocity(yaw_speed, block=block)

    def _abort_impl(self):
        """Abort the neck system."""
        try:
            self.set_speed(1.0, 1.0)
            self.go_to(0, 0)
            self.pitch_motor.await_param(self.pitch_motor.PARAM_SET.mech_pos, 0, 0.01, timeout=2.0)
            self.yaw_motor.await_param(self.yaw_motor.PARAM_SET.mech_pos, 0, 0.01, timeout=2.0)
        finally:
            self.pitch_motor.disable()
            self.yaw_motor.disable()
