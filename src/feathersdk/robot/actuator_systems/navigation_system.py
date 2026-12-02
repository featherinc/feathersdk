import math
import numpy as np
from feathersdk.robot.actuators.robstride.robstride_motor import RobstrideMotor, RobstrideMotorConfig
from feathersdk.robot.actuators.robstride import RobRunMode
from feathersdk.robot.actuator_systems.joints import JointDescription, check_against_urdf, feedback_frames
from feathersdk.utils.feathertypes import (
    TYPE_CHECKING, TypeVar, Generic, List, NamedTuple, Optional, Tuple, Dict, ensure,
)
from feathersdk.utils import FeatherThreadLock, assert_in_range, try_log_exc
from feathersdk.robot.actuators import calibrate_actuator_group, TActuator
from feathersdk.robot.actuator_systems import ActuatorSystemConfig, ActuatorSystem
from .navigation_ik import (
    ZERO_VEL_EPS, normalize_motor_velocities, steer_target_from_velocity, wheel_body_velocity, wrap_angle
)
from feathersdk.configs import PyDField
from feathersdk.logging import debug, info, log_event

if TYPE_CHECKING:
    from feathersdk.robot.robot import FeatherRobot


class NavigationSystemConfig(ActuatorSystemConfig):
    module_name: str = PyDField(default="navigation_system")
    """The name of the navigation system."""
    operating_frequency: float = PyDField(gt=0.0, lt=1000.0, default=30.0)
    """The operating frequency of the navigation system."""
    multithreaded_calibration: bool = PyDField(default=True)
    """Whether to calibrate the motors in a multi-threaded manner."""

TNavigationSystemConfig = TypeVar("TNavigationSystemConfig", bound=NavigationSystemConfig)
"""The type of the navigation system configuration."""


class NavigationSystem(ActuatorSystem[TNavigationSystemConfig, TActuator], Generic[TNavigationSystemConfig, TActuator]):
    """Controls the navigation of the robot."""


class BaseState(NamedTuple):
    """The base at one moment, per motor in `names` order (the three steering motors, then the three drive motors).
    Returned by `read_state()`."""
    names: Tuple[str, ...]
    """Motor names."""
    position: np.ndarray
    """Measured angle (rad), the motor's frame. A drive wheel's angle wraps."""
    velocity: np.ndarray
    """Measured velocity (rad/s)."""
    effort: np.ndarray
    """Measured torque (N·m)."""
    stamp: np.ndarray
    """When each motor's feedback frame arrived at the Teensy (s, its clock, synced to the host's). Position, velocity
    and effort are from that frame. A stamp that stops changing means stale feedback."""
    steer_target: np.ndarray
    """The steering angle (rad) each steering motor is being sent, in their order."""
    drive_target: np.ndarray
    """The velocity (rad/s) each drive motor is being sent, in their order (0 while the wheels are still steering)."""


class BaseDescription(NamedTuple):
    """What a ROS wrapper needs to know about the base, as plain values. Returned by `describe()`."""
    name: str
    """The base's `module_name`."""
    joints: Tuple[JointDescription, ...]
    """In motor order (steering, then drive): the order of `read_state()`'s arrays. Drive joints are continuous:
    their `position` is None."""
    rate: float
    """The base loop's rate (Hz): the targets are sent to the motors every tick."""
    wheel_radius: float
    """Drive-wheel radius (m), from the config or the URDF."""
    wheel_positions: Tuple[Tuple[float, float], ...]
    """Each drive wheel's (x, y) in the robot frame (m, +x forward, +y left), in drive-motor order."""


class ThreeWheelHolonomicRobstrideNavigationSystemConfig(NavigationSystemConfig):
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
    wheel_radius: float = PyDField(ge=0.0, default=0.0)
    """The radius of the wheels in meters. If 0, the mean drive-wheel radius is read from the URDF."""
    wheel_positions: List[Tuple[float, float]] = PyDField(default=[])
    """Drive-wheel (x, y) in the robot frame, meters, parallel to drive motors (center, right, left).
    +X forward, +Y left. If empty, positions are read from the URDF."""

    def _set_wheel_radius(self, radius: float) -> None:
        """Set `wheel_radius` on this frozen config."""
        object.__setattr__(self, "wheel_radius", radius)

    def _set_wheel_positions(self, positions: List[Tuple[float, float]]) -> None:
        """Set `wheel_positions` on this frozen config."""
        object.__setattr__(self, "wheel_positions", list(positions))


class ThreeWheelHolonomicRobstrideNavigationSystem(
    NavigationSystem[ThreeWheelHolonomicRobstrideNavigationSystemConfig, RobstrideMotor]
):
    """Controls the navigation of the robot using a three-wheel holonomic platform."""

    def __init__(self, config: ThreeWheelHolonomicRobstrideNavigationSystemConfig, robot: 'FeatherRobot'):
        super().__init__(config, robot)

        self.turning_center_motor = RobstrideMotor(self.config.turning_center_motor, self)
        """The center turning motor. Turning motors control the angle the wheels are facing (yaw)."""
        self.turning_right_motor = RobstrideMotor(self.config.turning_right_motor, self)
        """The right turning motor. Turning motors control the angle the wheels are facing (yaw)."""
        self.turning_left_motor = RobstrideMotor(self.config.turning_left_motor, self)
        """The left turning motor. Turning motors control the angle the wheels are facing (yaw)."""
        self.drive_center_motor = RobstrideMotor(self.config.drive_center_motor, self)
        """The center drive motor. Drive motors control the speed of the robot."""
        self.drive_right_motor = RobstrideMotor(self.config.drive_right_motor, self)
        """The right drive motor. Drive motors control the speed of the robot."""
        self.drive_left_motor = RobstrideMotor(self.config.drive_left_motor, self)
        """The left drive motor. Drive motors control the speed of the robot."""

        self.turning_motors = [self.turning_center_motor, self.turning_right_motor, self.turning_left_motor]
        self.drive_motors = [self.drive_center_motor, self.drive_right_motor, self.drive_left_motor]
        self.motor_order = self.turning_motors + self.drive_motors
        """The motors in the order `read_state()` and `describe()` report them."""
        self._motor_names = [m.name for m in self.motor_order]

        self._target_angles = {
            self.turning_center_motor.config.name: 0.0,
            self.turning_right_motor.config.name: 0.0,
            self.turning_left_motor.config.name: 0.0,
        }
        """The target positions (in motor's angle radians) for the turning motors."""
        self._target_velocities = {m.config.name: 0.0 for m in self.drive_motors}
        """The target velocity (in motor's angle radians per second) for the drive motors."""
        self._enabled = False
        self._strict_directions = True
        """If True, hold drive wheels until steering motors are at the commanded heading."""
    
    def _initialize(self, load_calibration: Optional[bool] = None) -> None:
        """Initialize the navigation platform. Called after all motors have been created and added to the manager."""
        try:
            self._resolve_wheel_geometry()
            self.recalibrate(load_calibration=load_calibration)

            for motor in self.turning_motors:
                motor.disable(block=True)
                motor.set_run_mode(RobRunMode.POSITION_PP, block=True, check=True)
                motor.set_target_velocity(motor.config.max_velocity, block=True, check=True)
                motor.set_target_acceleration(motor.config.max_acceleration, block=True, check=True)
                motor.write_param(motor.PARAMS.LIMIT_TORQUE, motor.config.max_torque, block=True, check=True)
                motor.enable(block=True)
            
            for motor in self.drive_motors:
                motor.disable(block=True)
                motor.set_run_mode(RobRunMode.VELOCITY, block=True, check=True)
                motor.set_target_velocity(0, block=True, check=True)
                motor.set_target_acceleration(motor.config.max_acceleration, block=True, check=True)
                motor.write_param(motor.PARAMS.LIMIT_TORQUE, motor.config.max_torque, block=True, check=True)
                motor.zero_position(block=True)
                motor.enable(block=True)
            
            self.is_initialized = True

            # Start the background handler thread
            self._target_positions_thread_lock = FeatherThreadLock("navigation_system_target_positions")
            self._start_thread()

            self._enabled = True
            self.set_velocity(0.0, 0.0, 0.0)
        except:  # Disable all motors if initialization fails.
            for motor in self.turning_motors + self.drive_motors:
                motor.disable()
            raise
    
    def recalibrate(self, load_calibration: Optional[bool] = None) -> None:
        """Recalibrate the navigation system.
        
        Args:
            load_calibration: If True, load calibration state from file instead of recalibrating. None uses each motor's
                ``config.load_calibration``.
        """
        mt = self.config.multithreaded_calibration
        calibrate_actuator_group(self.turning_motors, load_calibration=load_calibration, multithreaded=mt)

    def _resolve_wheel_geometry(self) -> None:
        """Fill `wheel_positions` / `wheel_radius` on the config from the URDF when they are unset."""
        need_positions = len(self.config.wheel_positions) == 0
        need_radius = self.config.wheel_radius <= 0.0
        if not need_positions and not need_radius:
            return

        has_urdf = (
            self.robot is not None
            and self.robot.urdf_loader is not None
            and self.robot.urdf_loader.urdf_path is not None
        )
        if not has_urdf:
            return
        
        urdf_loader = ensure(ensure(self.robot).urdf_loader)

        geometries = []
        for drive in self.drive_motors:
            link = drive.config.urdf_link_name
            if not link:
                raise ValueError(f"Drive motor `{drive.config.name}` is missing urdf_link_name to read wheel geometry")
            if link not in urdf_loader.wheel_geometries:
                raise ValueError(f"No wheel geometry for urdf_link_name `{link}` (motor `{drive.config.name}`)")
            geometries.append(urdf_loader.wheel_geometries[link])

        # URDF base frame matches the robot frame used here: +X forward, +Y left. Planar IK uses (center_x, center_y).
        if need_positions:
            positions = [(float(g.center[0]), float(g.center[1])) for g in geometries]
            self.config._set_wheel_positions(positions)
            info(f"[{self.config.module_name}] Wheel positions from URDF: {positions}")
        if need_radius:
            radius = float(sum(g.radius for g in geometries) / len(geometries))
            self.config._set_wheel_radius(radius)
            info(f"[{self.config.module_name}] Wheel radius from URDF: {radius:.4f} m")
    
    def _thread_step(self) -> None:
        """Thread step function for the navigation system.
        
        Handles all control loop logic for the motors.
        """
        if not self.is_initialized or not self._enabled:
            return
        
        for motor in self.turning_motors + self.drive_motors:
            if motor.initialized:
                motor.check_warn_on_feedback_delay(motor.PARAMS.FB_MODE)
            else:
                return  # All motors must be initialized to continue
        
        with self._target_positions_thread_lock:  # Very quick lock to only get current target angles and velocities
            target_angles = [self._target_angles[m.config.name] for m in self.turning_motors]
            target_velocities = [self._target_velocities[m.config.name] for m in self.drive_motors]

        for i, motor in enumerate(self.turning_motors):  # Always write positions to trigger feedback frame
            motor.set_target_position(target_angles[i], block=False)
        
        max_angle_diff = max([
            abs(motor.telemetry.get_latest_value(motor.PARAMS.FB_POSITION, default=float('inf')) - target_angles[i]) 
            for i, motor in enumerate(self.turning_motors)
        ])
        
        # If we have a noticeable angle difference and strict directions, stop the drive motors.
        if max_angle_diff > self.config.rotation_tolerance and self._strict_directions:
            target_velocities = [0 for _ in range(len(self.drive_motors))]
        
        for i, motor in enumerate(self.drive_motors):  # Always write velocities to trigger feedback frame
            motor.set_target_velocity(target_velocities[i], block=False)
    
    def _set_new_angles_and_speeds(self, angles: Dict[str, float], velocities: Dict[str, float]) -> None:
        """Set the new angles and speed for the turning motors and drive motors. Get lock and do checks"""
        if not self._enabled:
            raise RuntimeError(f"{self.config.module_name} is not enabled")
        
        debug(f"[{self.config.module_name}] Setting new angles and speeds: angles={angles}, velocities={velocities}")
        
        # Make sure the velocity/angles are valid for all motors
        for motor in self.drive_motors:
            vel, name = motor.config.max_velocity, motor.config.name
            assert_in_range(velocities[name], (-vel, vel), obj_name=f"velocity {name}")
        for motor in self.turning_motors:
            assert_in_range(angles[motor.config.name], motor.config.angle_range, obj_name=f"angle {motor.config.name}")
        
        with self._target_positions_thread_lock:
            self._target_angles.update(angles)
            self._target_velocities.update(velocities)
    
    def set_velocity(self, vx: float, vy: float, omega: float, orient_only: bool = False) -> None:
        """Command a holonomic body-frame velocity on the three-wheel swerve.

        Robot / IMU frame: +X forward, +Y left, yaw positive counter-clockwise.
        Translation is in m/s; ``omega`` is in rad/s. Drive motors are commanded in rad/s via
        ``motor_velocity = wheel_linear_speed / wheel_radius``.

        Inverse kinematics for module i at ``(x_i, y_i)`` from ``config.wheel_positions``
        (center, right, left; not assumed equal):

            wheel_vx = vx - omega * y_i
            wheel_vy = vy + omega * x_i

        Steering motors are clockwise-positive (0 = forward, +pi/2 = right), so the
        steer command is ``-atan2(wheel_vy, wheel_vx)`` folded into [-pi/2, +pi/2].
        Headings outside that range reverse the drive motor instead of clamping.
        Between ``(angle, speed)`` and ``(angle ± pi, -speed)``, the representation
        closest to the wheel's current steer angle is used. The last command is kept unless
        the other equivalent is closer by more than 20 deg, so live encoder noise does not
        chatter between ±90. When strict steering is off, each drive speed is also scaled by
        ``max(0, cos(steer_error))`` so a large heading change does not shove the chassis
        sideways while the module is still rotating.

        If any drive motor would exceed its configured ``max_velocity``, all three wheel speeds
        are scaled by the same factor so the commanded body-velocity direction is preserved.

        Args:
            vx: Robot-frame X velocity in m/s. +X is forward.
            vy: Robot-frame Y velocity in m/s. +Y is left.
            omega: Yaw rate in rad/s. Positive is counter-clockwise.
            orient_only: If True, only orient the robot as if it would perform the velocity commands, but set the
                actual drive velocities to 0.
        """
        if math.hypot(vx, vy) < ZERO_VEL_EPS and abs(omega) < ZERO_VEL_EPS:
            self._set_new_angles_and_speeds(self._target_angles, {m.config.name: 0.0 for m in self.drive_motors})
            return

        if self.config.wheel_radius <= 0.0:
            raise ValueError("set_velocity requires a positive wheel_radius; load a URDF or set it in the config")
        if len(self.config.wheel_positions) != len(self.drive_motors):
            raise ValueError(
                "set_velocity requires one (x, y) per drive motor in NavigationSystemConfig.wheel_positions; "
                "set it in the config or load a URDF with drive motor urdf_link_name values"
            )

        angles: Dict[str, float] = {}
        motor_velocities: List[float] = []
        max_velocities: List[float] = []
        drive_names: List[str] = []
        for turn, drive, (x_i, y_i) in zip(self.turning_motors, self.drive_motors, self.config.wheel_positions):
            wheel_vx, wheel_vy = wheel_body_velocity(vx, vy, omega, x_i, y_i)
            current_angle = turn.telemetry.get_latest_value(
                turn.PARAMS.FB_POSITION, default=self._target_angles[turn.config.name]
            )
            steer, linear_speed = steer_target_from_velocity(
                wheel_vx,
                wheel_vy,
                current_angle,
                turn.config.angle_range,
                previous_angle=self._target_angles[turn.config.name],
            )
            if not self._strict_directions:
                # Project drive speed onto the commanded heading so a large steer change
                # does not shove the chassis sideways (and yaw) while the module rotates.
                # cos(error) is 1 when aligned, 0 at ±90 deg; never reverse via this term.
                error = wrap_angle(current_angle - steer)
                linear_speed *= max(0.0, math.cos(error))
            angles[turn.config.name] = steer
            motor_velocities.append(linear_speed / self.config.wheel_radius)
            max_velocities.append(drive.config.max_velocity)
            drive_names.append(drive.config.name)

        scaled = normalize_motor_velocities(motor_velocities, max_velocities)
        
        velocities = dict(zip(drive_names, scaled))
        if orient_only:
            velocities = {m.config.name: 0.0 for m in self.drive_motors}
        
        self._set_new_angles_and_speeds(angles, velocities)

    def set_targets(
        self, angles: Optional[Dict[str, float]] = None, velocities: Optional[Dict[str, float]] = None,
    ) -> None:
        """Per-motor targets, by motor name: a steering angle (rad, the motor's frame) per steering motor and a
        velocity (rad/s) per drive motor, sent to the motors on the next tick. For a controller that does its own
        wheel kinematics (`set_velocity()` does them from a body twist). Partial dicts keep the other motors' targets.

        Raises:
            ValueError: A key is not a steering motor (`angles`) or a drive motor (`velocities`), a steering angle is
                outside the motor's `angle_range`, or a drive velocity is beyond its `max_velocity`. Nothing changes.
            RuntimeError: The base is not enabled.
        """
        if not self._enabled:  # the targets lock exists from initialization on
            raise RuntimeError(f"{self.config.module_name} is not enabled")
        steer = {m.config.name for m in self.turning_motors}
        drive = {m.config.name for m in self.drive_motors}
        bad = [k for k in (angles or {}) if k not in steer] + [k for k in (velocities or {}) if k not in drive]
        if bad:
            raise ValueError(f"Not a steering motor (angles) or drive motor (velocities) of "
                             f"{self.config.module_name}: {bad}; steering {sorted(steer)}, drive {sorted(drive)}")
        with self._target_positions_thread_lock:
            new_angles = {**self._target_angles, **(angles or {})}
            new_velocities = {**self._target_velocities, **(velocities or {})}
        self._set_new_angles_and_speeds(new_angles, new_velocities)  # checks every value, then stores both

    def read_state(self) -> BaseState:
        """A snapshot of the base: each motor's measured position, velocity and effort from one feedback frame, that
        frame's time, and the targets being sent. Nothing blocks: what a ros2_control hardware interface reads each
        cycle.

        Raises:
            ValueError: A motor has sent no feedback yet (the base isn't initialized).
            RuntimeError: A motor's feedback changed on every attempt to read it (telemetry is broken).
        """
        position, velocity, effort, stamp = feedback_frames(self.motor_order)
        return BaseState(
            tuple(self._motor_names), position, velocity, effort, stamp,
            np.array([self._target_angles[m.config.name] for m in self.turning_motors]),
            np.array([self._target_velocities[m.config.name] for m in self.drive_motors]),
        )

    def describe(self) -> BaseDescription:
        """The base's joints (motor names, their URDF joints and signs), their limits, the loop rate and the wheel
        geometry, as plain values: what a ROS wrapper generates its config from. Each steering range, in the URDF's
        frame, is checked against the loaded URDF; drive wheels are continuous joints and have no range.

        Raises:
            ValueError: No URDF is loaded, a joint isn't in it, a steering range reaches outside the URDF's, or the
                wheel geometry isn't known (no URDF and none in the config).
        """
        loader = ensure(self.robot).urdf_loader
        if loader is None:
            raise ValueError(f"{self.config.module_name}: describe() checks the joints against the URDF, but none is "
                             "loaded (initialize the robot with a urdf_path)")
        if self.config.wheel_radius <= 0.0 or len(self.config.wheel_positions) != len(self.drive_motors):
            raise ValueError(f"{self.config.module_name}: wheel_radius and one wheel position per drive motor are "
                             "needed (from the config or the URDF at initialization)")
        joints = []
        for m in self.motor_order:
            steering = m in self.turning_motors
            low, high = m.command_angle_range()  # calibrated, else configured
            low, high = max(low, m.config.angle_range[0]), min(high, m.config.angle_range[1])
            # Python floats throughout: ROS parameters typed double reject ints and numpy scalars (RC-004).
            joints.append(JointDescription(
                m.name, m.config.urdf_joint_name, m.config.urdf_direction,
                (float(low), float(high)) if steering else None, float(m.config.max_velocity),
                float(m.config.max_acceleration), float(m.config.max_jerk), float(m.config.max_torque),
            ))
        check_against_urdf(self.config.module_name, joints, loader.pin_model)
        return BaseDescription(
            self.config.module_name, tuple(joints), float(self.config.operating_frequency),
            float(self.config.wheel_radius), tuple((float(x), float(y)) for x, y in self.config.wheel_positions),
        )

    def orient_wheels(self, direction: float) -> None:
        """Point all three wheels along a body-frame direction without moving the robot. Drive motors are set to 0.

        Args:
            direction: Heading in radians, in [-pi/2, pi/2]: 0 is forward, +pi/2 is right, -pi/2 is left. This is
                clockwise positive like the steering motors, the opposite of ``set_velocity`` where +Y is left.

        Raises:
            ValueError: If ``direction`` is outside [-pi/2, pi/2].
        """
        assert_in_range(direction, (-math.pi / 2, math.pi / 2), obj_name="direction")
        self.set_velocity(math.cos(direction), -math.sin(direction), 0.0, orient_only=True)
        log_event("orient", self.config.module_name, direction=float(direction))

    def set_strict_directions(self, value: bool) -> None:
        """Wait for steering to reach the commanded heading before spinning the drive wheels.

        True (default) matches the original behavior: drive motors are held at 0 until all
        turning motors are within ``rotation_tolerance`` of their targets. False applies
        drive velocity immediately so small joystick heading changes do not stop the robot.
        """
        self._strict_directions = bool(value)
        log_event("strict_directions", self.config.module_name, strict=bool(value))

    def get_strict_directions(self) -> bool:
        """Return whether drive wheels wait for steering to reach the commanded heading."""
        return self._strict_directions
    
    def disable(self) -> None:
        """Disable the motors"""
        for motor in self.turning_motors + self.drive_motors:
            with try_log_exc(f"Error: Failed to disable motor {motor.config.name} on disable"):
                if motor.config.has_endpoint():
                    motor.disable(block=True)
        self._enabled = False
    
    def enable(self) -> None:
        """Enable the navigation system."""
        if self._enabled:
            return

        for motor in self.turning_motors + self.drive_motors:
            motor.enable(block=True)

        self._enabled = True
        self.set_velocity(0.0, 0.0, 0.0)

    def _abort_impl(self) -> None:
        """Abort the navigation system."""
        self.disable()
        super()._abort_impl()
