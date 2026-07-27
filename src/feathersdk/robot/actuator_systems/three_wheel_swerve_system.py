from feathersdk.robot.services.battery_service import PowerEvent
from feathersdk.robot.actuators.robstride.robstride_motor import RobstrideMotor, RobstrideMotorConfig
from feathersdk.robot.actuators.robstride.params import RobstrideRunMode
from feathersdk.utils.feathertypes import *
from feathersdk.utils import FeatherThreadLock, FeatherThread, NumericRange, pi, try_log_exc
from feathersdk.robot.actuators import SafeStopPolicy, calibrate_actuator_group
from feathersdk.robot.actuator_systems import ActuatorSystemConfig, ActuatorSystem
from feathersdk.configs import PyDField
from feathersdk.logging import debug


class NavigationSystemConfig(ActuatorSystemConfig):
    """Configuration for the navigation system."""
    module_name: str = PyDField(default="navigation_system")
    """The name of the navigation system."""


TNavigationSystemConfig = TypeVar("TNavigationSystemConfig", bound=NavigationSystemConfig)


class NavigationSystem(Generic[TNavigationSystemConfig], ActuatorSystem[TNavigationSystemConfig]):
    """A navigation system."""


class ThreeWheelSwerveSystemConfig(NavigationSystemConfig):
    safe_stop_policy: SafeStopPolicy = SafeStopPolicy.DISABLE_ACTUATORS
    """The safe stop policy to use when encountering a dangerous state."""
    operating_frequency: float = PyDField(gt=0.0, lt=1000.0, default=10.0)
    """The operating frequency of the three wheel swerve system."""
    turning_center_motor: RobstrideMotorConfig
    """The configuration for the turning center motor."""
    turning_right_motor: RobstrideMotorConfig
    """The configuration for the turning right motor."""
    turning_left_motor: RobstrideMotorConfig
    """The configuration for the turning left motor."""
    drive_center_motor: RobstrideMotorConfig
    """The configuration for the drive center motor."""
    drive_right_motor: RobstrideMotorConfig
    """The configuration for the drive right motor."""
    drive_left_motor: RobstrideMotorConfig
    """The configuration for the drive left motor."""
    rotation_tolerance: float = PyDField(gt=0.0, lt=0.5, default=0.02)
    """The absolute tolerance in radians for turning motors to be considered at the target position."""
    rotate_in_place_angles: Dict[str, float] = PyDField(default={})
    """The angles in radians to point the turning motors to when rotating in place. Key is the motor name."""
    rotate_in_place_directions: Dict[str, Literal[1, -1]] = PyDField(default={})
    """The directions in which the turning motors are rotating in place. Key is the motor name."""
    multithreaded_calibration: bool = PyDField(default=True)
    """Whether to calibrate the motors in a multi-threaded manner."""


class ThreeWheelSwerveSystem(NavigationSystem[ThreeWheelSwerveSystemConfig]):
    """A three wheel swerve system."""

    turning_center_motor: RobstrideMotor
    """The center turning motor. Turning motors control the angle the wheels are facing (yaw)."""
    turning_right_motor: RobstrideMotor
    """The right turning motor. Turning motors control the angle the wheels are facing (yaw)."""
    turning_left_motor: RobstrideMotor
    """The left turning motor. Turning motors control the angle the wheels are facing (yaw)."""
    drive_center_motor: RobstrideMotor
    """The center drive motor. Drive motors control the speed of the robot."""
    drive_right_motor: RobstrideMotor
    """The right drive motor. Drive motors control the speed of the robot."""
    drive_left_motor: RobstrideMotor
    """The left drive motor. Drive motors control the speed of the robot."""

    _target_angles: Dict[str, float]
    """The target positions (in motor's angle radians) for the turning motors."""
    _target_velocities: float
    """The target velocity (in motor's angle radians per second) for the drive motors."""
    _reached_target_positions: bool
    """Whether the target positions have been reached for the turning motors."""
    _last_angles_set_time: float
    """The time the last angles were set for the turning motors."""

    def __init__(self, config: ThreeWheelSwerveSystemConfig):
        super().__init__(config)

        self.turning_center_motor = RobstrideMotor(self.config.turning_center_motor, self)
        self.turning_right_motor = RobstrideMotor(self.config.turning_right_motor, self)
        self.turning_left_motor = RobstrideMotor(self.config.turning_left_motor, self)
        self.drive_center_motor = RobstrideMotor(self.config.drive_center_motor, self)
        self.drive_right_motor = RobstrideMotor(self.config.drive_right_motor, self)
        self.drive_left_motor = RobstrideMotor(self.config.drive_left_motor, self)

        self.turning_motors = [self.turning_center_motor, self.turning_right_motor, self.turning_left_motor]
        self.drive_motors = [self.drive_center_motor, self.drive_right_motor, self.drive_left_motor]

        self._target_angles = {
            self.turning_center_motor.config.name: 0.0,
            self.turning_right_motor.config.name: 0.0,
            self.turning_left_motor.config.name: 0.0,
        }
        self._target_velocities = {m.config.name: 0.0 for m in self.drive_motors}
        self._reached_target_positions = False
        self._enabled = False
    
    def _initialize(self, allow_load: Optional[bool] = None):
        """Initialize the navigation platform. Called after all motors have been created and added to the manager."""
        try:
            self.recalibrate(allow_load=allow_load)

            for motor in self.turning_motors:
                motor.disable(block=True)
                motor.set_run_mode(RobstrideRunMode.Position, block=True)
                motor.enable(block=True)
            
            for motor in self.drive_motors:
                motor.disable(block=True)
                motor.set_run_mode(RobstrideRunMode.Velocity, block=True)
                motor.zero_position(block=True)
                motor.enable(block=True)
            
            self.is_initialized = True

            self._target_positions_thread_lock = FeatherThreadLock("three_wheel_swerve_system_target_positions")
            self._handler_thread = FeatherThread(
                step_target=self._thread_step, 
                name="three_wheel_swerve_system_handler",
                operating_frequency=self.config.operating_frequency,
                sleep_between_steps=True,
            ).start()

            self._enabled = True
            self.orient_and_move(0, 0)
        except:  # Disable all motors if initialization fails.
            for motor in self.turning_motors + self.drive_motors:
                motor.disable()
            raise
    
    def recalibrate(self, allow_load: Optional[bool] = None) -> None:
        """Recalibrate the three wheel swerve system.
        
        Args:
            allow_load: If True, allow the system to load calibration state from file instead of recalibrating.
                If None, use the per-actuator config's `allow_load_calibration` value.
        """
        mt = self.config.multithreaded_calibration
        calibrate_actuator_group(self.turning_motors, allow_load=allow_load, multithreaded=mt)
    
    def _thread_step(self):
        """Thread step function for the three wheel swerve system.
        
        Main thread will set target positions for the turning motors, and reset _reached_target_positions to False.
        If _reached_target_positions is False, then we check if the target positions have been reached. If they have,
        then we set _reached_target_positions to True and set the drive motors velocities to the target velocity.
        """
        if not self.is_initialized:
            return
        
        with self._target_positions_thread_lock:
            for motor in self.turning_motors + self.drive_motors:
                motor.trigger_feedback_frame(block=False)
            
            if not self._reached_target_positions:
                # Check if all the turning motors are at the target positions
                for motor in self.turning_motors:
                    target_pos = self._target_angles[motor.config.name]
                    if abs(motor.get_param(motor.PARAM_SET.mech_pos) - target_pos) > self.config.rotation_tolerance:
                        break
                else:  # All turning motors are at target positions, set velocity
                    debug(f"[{self.config.module_name}] All turning motors at target positions {self._target_angles}, "
                          f"setting velocities: {self._target_velocities}")
                    
                    for motor in self.drive_motors:
                        motor.set_target_velocity(self._target_velocities[motor.config.name], block=False)
                    self._reached_target_positions = True
    
    def _set_new_angles_and_speeds(self, angles: Dict[str, float], velocities: Dict[str, float]) -> None:
        """Set the new angles and speed for the turning motors and drive motors. Get lock and do checks"""
        if not self._enabled:
            raise RuntimeError(f"{self.config.module_name} is not enabled")
        
        debug(f"[{self.config.module_name}] Setting new angles and speeds: angles={angles}, velocities={velocities}")
        
        # Make sure the velocity/angles are valid for all motors
        for motor in self.drive_motors:
            vel, name = motor.config.max_velocity, motor.config.name
            NumericRange(-vel, vel).assert_in_range(velocities[name], obj_name=f"velocity {name}")
        for motor in self.turning_motors:
            motor.config.angle_range.assert_in_range(angles[motor.config.name], obj_name=f"angle {motor.config.name}")

        with self._target_positions_thread_lock:
            self._target_velocities = velocities

            # If the previous angles are 90 degrees and new angles -90 (or vice versa), just flip the velocity
            if (_all_values_close(angles, pi/2) and _all_values_close(self._target_angles, -pi/2)) or \
                (_all_values_close(angles, -pi/2) and _all_values_close(self._target_angles, pi/2)):
                self._target_velocities = {k: -v for k, v in self._target_velocities.items()}
                for motor in self.drive_motors:
                    motor.set_target_velocity(self._target_velocities[motor.config.name], block=False)
                return

            # If the new angles are substantially different than previous angles, set velocity to 0 and say we haven't
            # reached the target positions
            for key in angles:
                if abs(angles[key] - self._target_angles[key]) > self.config.rotation_tolerance:
                    for motor in self.drive_motors:
                        motor.set_target_velocity(0, block=False)
                    self._reached_target_positions = False
                    break
            
            self._target_angles.update(angles)
            for motor in self.turning_motors:
                motor.set_target_position(angles[motor.config.name], block=False)

            if self._reached_target_positions:
                for motor in self.drive_motors:
                    motor.set_target_velocity(self._target_velocities[motor.config.name], block=False)
    
    def orient_and_move(self, angle: float, motor_velocity: float) -> None:
        """Orient and move the robot to the target orientation and velocity.
        
        Args:
            angle: The target angle in radians to point the turning motors to. Must be between -pi and pi.
            motor_velocity: The target velocity of the drive motors in radians per second. Not the actual
                velocity of the robot. Must be between 0 and the maximum velocity.
        """
        NumericRange(-pi, pi).assert_in_range(angle, obj_name="target_orientation")
        self._set_new_angles_and_speeds(
            {m.config.name: angle for m in self.turning_motors}, 
            {m.config.name: motor_velocity for m in self.drive_motors}
        )
    
    def rotate_in_place(self, motor_velocity: float) -> None:
        """Rotate the robot in place to the target orientation.
        
        Args:
            target_motor_velocity: The target velocity of the drive motors in radians per second. Not the actual
                angular velocity of the robot.
        """
        angles = {m.config.name: self.config.rotate_in_place_angles[m.config.name] for m in self.turning_motors}
        directions = self.config.rotate_in_place_directions
        velocities = {m.config.name: motor_velocity * directions[m.config.name] for m in self.drive_motors}
        self._set_new_angles_and_speeds(angles, velocities)
    
    def set_speed(self, motor_velocity: float) -> None:
        """Set the speed for the drive motors. Keeps their current angles.
        
        Args:
            motor_velocity: The target velocity of the drive motors in radians per second. Not the actual
                velocity of the robot. Must be between 0 and the maximum velocity.
        """
        velocities = {k: motor_velocity for k in self._target_velocities}
        self._set_new_angles_and_speeds(self._target_angles, velocities)

    def on_power_event(self, event: PowerEvent):
        """Handle power events from the BatterySystem."""
        pass
    
    def disable(self) -> None:
        """Disable the motors"""
        for motor in self.turning_motors + self.drive_motors:
            with try_log_exc(f"Error: Failed to disable motor {motor.config.name} on disable"):
                motor.disable(block=True)
        self._enabled = False

    def _abort_impl(self):
        """Abort the three wheel swerve system."""
        if self._handler_thread is not None:
            self._handler_thread.terminate(block=True, timeout=0.1)
        self.disable()


def _all_values_close(values: Dict[str, float], target: float) -> bool:
    """Check if all values in the dictionary are close to the target."""
    return all(abs(value - target) < 0.003 for value in values.values())
