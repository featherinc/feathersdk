from .actuator_system import ActuatorSystem, ActuatorSystemConfig
from feathersdk.configs import PyDField
from feathersdk.robot.actuators import RobstrideMotor, RobstrideMotorConfig, calibrate_actuator_group
from feathersdk.utils.feathertypes import cast, Optional, TypeVar, Generic, Literal, NamedTuple
from feathersdk.logging import notice, info, debug, flush_logs
from feathersdk.robot.actuators.robstride import RobstrideRunMode
from feathersdk.utils import deg2rad, format_exc, exponential_timeout
from feathersdk.utils.featherthreads import FeatherThreadLock


class ArmsSystemConfig(ActuatorSystemConfig):
    """Configuration for the arms system."""
    module_name: str = PyDField(default="arms_system")
    """The name of the module."""


TArmsSystemConfig = TypeVar("TArmsSystemConfig", bound=ArmsSystemConfig)


class ArmsSystem(ActuatorSystem[TArmsSystemConfig], Generic[TArmsSystemConfig]):
    """A system that controls both arms."""

    def __init__(self, config: TArmsSystemConfig):
        super().__init__(config)


OpCmd = NamedTuple("OpCmd", [("torque", float), ("angle", float), ("velocity", float), ("kp", float), ("kd", float)])
"""A single operation command for a motor.

Args:
    torque: The target torque in Newtons-meters.
    angle: The target angle in radians.
    velocity: The target velocity in radians per second.
    kp: The proportional gain, applied to the position error.
    kd: The derivative gain, applied to the velocity error.
"""


class Robstride7MArmConfig(ActuatorSystemConfig):
    """Configuration for a single Robstride arm."""
    module_name: str = PyDField(default="arm")
    """The name of the module."""
    side: Literal["left", "right"] = PyDField(default="left")
    """The side of the robot that the arm is on."""
    shoulder_pitch_motor: RobstrideMotorConfig
    """Configuration for the shoulder pitch motor."""
    shoulder_roll_motor: RobstrideMotorConfig
    """Configuration for the shoulder roll motor."""
    shoulder_yaw_motor: RobstrideMotorConfig
    """Configuration for the shoulder yaw motor."""
    elbow_motor: RobstrideMotorConfig
    """Configuration for the elbow motor."""
    wrist_yaw_motor: RobstrideMotorConfig
    """Configuration for the wrist yaw motor."""
    wrist_pitch_motor: RobstrideMotorConfig
    """Configuration for the wrist pitch motor."""
    wrist_roll_motor: RobstrideMotorConfig
    """Configuration for the wrist roll motor."""
    require_approval_for_calibration: bool = PyDField(default=True)
    """Whether to require approval for calibration by prompting the user for permission. Should always be True for 
       production systems for safety!"""
    on_abort_action: Literal["disable", "freeze"] = PyDField(default="disable")
    """What to do when the arm is aborted. "disable" to home/disable motors, "freeze" to freeze the arm in place."""
    velocity_update_threshold: float = PyDField(default=0.001)
    """The threshold for updating the velocity of a motor. If new velocity is within this threshold of the last sent 
       velocity, will not send an update."""
    position_update_threshold: float = PyDField(default=0.001)
    """The threshold for updating the position of a motor. If new position is within this threshold of the last sent 
      position, will not send an update."""
    kp_update_threshold: float = PyDField(default=0.001)
    """The threshold for updating the kp of a motor. If new kp is within this threshold of the last sent kp, will not 
      send an update."""


class Robstride7MArm(ActuatorSystem[Robstride7MArmConfig]):
    """A single Robstride arm with 7 motor design."""

    shoulder_pitch_motor: RobstrideMotor
    """The shoulder pitch motor."""
    shoulder_roll_motor: RobstrideMotor
    """The shoulder roll motor."""
    shoulder_yaw_motor: RobstrideMotor
    """The shoulder yaw motor."""
    elbow_motor: RobstrideMotor
    """The elbow motor."""
    wrist_yaw_motor: RobstrideMotor
    """The wrist yaw motor."""
    wrist_pitch_motor: RobstrideMotor
    """The wrist pitch motor."""
    wrist_roll_motor: RobstrideMotor
    """The wrist roll motor."""

    def __init__(self, config: Robstride7MArmConfig):
        super().__init__(config)

        self.shoulder_pitch_motor = RobstrideMotor(config.shoulder_pitch_motor, self)
        self.shoulder_roll_motor = RobstrideMotor(config.shoulder_roll_motor, self)
        self.shoulder_yaw_motor = RobstrideMotor(config.shoulder_yaw_motor, self)
        self.elbow_motor = RobstrideMotor(config.elbow_motor, self)
        self.wrist_yaw_motor = RobstrideMotor(config.wrist_yaw_motor, self)
        self.wrist_pitch_motor = RobstrideMotor(config.wrist_pitch_motor, self)
        self.wrist_roll_motor = RobstrideMotor(config.wrist_roll_motor, self)

        self._enabled = False
        self._mode = "position"

        self._lock = FeatherThreadLock(name=f"Robstride7MArm-{config.module_name}")
        self._op_targets = {m.name: OpCmd(0.0, 0.0, 0.0, 0.0, 0.0) for m in self.actuators_by_name.values()}

        self._last_sent_positions = {m.name: 0.0 for m in self.actuators_by_name.values()}
        self._last_sent_velocities = {m.name: 0.0 for m in self.actuators_by_name.values()}
        self._last_sent_kps = {m.name: 0.0 for m in self.actuators_by_name.values()}
    
    def set_mode(self, mode: Literal["position", "operation"]) -> None:
        """Set the mode of the arm.
        
        Args:
            mode: The mode to set the arm to.
        """
        if mode not in ["position", "operation"]:
            raise ValueError(f"Invalid mode: {mode}")
        if self._enabled:
            raise ValueError("Cannot change mode while the arm is enabled")
        self._mode = mode
    
    def capture_position(self, fresh_values: bool = True, trigger_feedback: bool = True) -> dict[str, float]:
        """Capture the position of the arm.
        
        Args:
            fresh_values: Whether to get fresh values from the motors. If False, will use the last cached values.
            trigger_feedback: If True, will trigger a feedback frame for the motors to request the latest values. 
                However, we may not get the latest values on this call as they may not have arrived yet. This will 
                instead ensure that future calls within a short time frame will get the latest values.
        
        Returns:
            dict[str, float]: Dict mapping motor name to current position.
        """
        motors = cast(dict[str, RobstrideMotor], self.actuators_by_name)
        if trigger_feedback:
            for motor in motors.values():
                motor.trigger_feedback_frame(block=False)
        
        if fresh_values:
            return {m.name: m.read_param(m.PARAM_SET.mech_pos, block=True) for m in motors.values()}
        return {m.name: m.get_param(m.PARAM_SET.mech_pos) for m in motors.values()}
    
    def set_op_targets(
        self, 
        torques: dict[str, float] = None,
        positions: dict[str, float] = None,
        velocities: dict[str, float] = None,
        kps: Optional[dict[str, float]] = None, 
        kds: Optional[dict[str, float]] = None,
    ) -> None:
        """Set the operation-mode targets of the arm.

        Will only update the targets that are provided for the motors that are provided.
        
        Args:
            torques: Dict mapping motor name to torque.
            positions: Dict mapping motor name to position.
            velocities: Dict mapping motor name to velocity.
            kps: Dict mapping motor name to kp.
            kds: Dict mapping motor name to kd.
        """
        if self._mode != "operation":
            raise ValueError(f"Arm \"{self.config.module_name}\" is not in operation mode")
        
        with self._lock:
            for motor in self.actuators_by_name.values():
                new_op = OpCmd(
                    torque=torques[motor.name] if torques is not None and motor.name in torques else self._op_targets[motor.name].torque,
                    angle=positions[motor.name] if positions is not None and motor.name in positions else self._op_targets[motor.name].angle,
                    velocity=velocities[motor.name] if velocities is not None and motor.name in velocities else self._op_targets[motor.name].velocity,
                    kp=kps[motor.name] if kps is not None and motor.name in kps else self._op_targets[motor.name].kp,
                    kd=kds[motor.name] if kds is not None and motor.name in kds else self._op_targets[motor.name].kd,
                )
                if new_op != self._op_targets[motor.name]:
                    self._op_targets[motor.name] = new_op
                    motor.operation_command(
                        torque=new_op.torque,
                        angle=new_op.angle,
                        velocity=new_op.velocity,
                        kp=new_op.kp,
                        kd=new_op.kd,
                    )
    
    def set_position(
        self, 
        positions: dict[str, float], 
        velocities: Optional[dict[str, float]] = None, 
        kps: Optional[dict[str, float]] = None,
    ) -> None:
        """Set the position of the arm.
        
        Args:
            position: Dict mapping motor name to position. If values for any motors are missing or None, will not update
                the position for that motor.
            velocities: Dict mapping motor name to velocity. If None, will not update velocities. If values for any
                motors are missing or None, will not update the velocity for that motor.
            kps: Dict mapping motor name to kp. If None, will not update kps. If values for any motors are missing or 
                None, will not update the kp for that motor.
        """
        if not self._enabled:
            raise ValueError(f"Arm \"{self.config.module_name}\" is not enabled")
        if not self._mode == "position":
            raise ValueError(f"Arm \"{self.config.module_name}\" is not in position mode")
        
        for m in self.actuators_by_name.values():
            if velocities is not None and m.name in velocities:
                vel = abs(velocities[m.name])
                if vel is not None and abs(vel - self._last_sent_velocities[m.name]) > self.config.velocity_update_threshold:
                    self._last_sent_velocities[m.name] = vel
                    m.write_param(m.PARAM_SET.vel_max, vel, block=False)
            if kps is not None and m.name in kps:
                kp = kps[m.name]
                if kp is not None and abs(kp - self._last_sent_kps[m.name]) > self.config.kp_update_threshold:
                    self._last_sent_kps[m.name] = kp
                    m.write_param(m.PARAM_SET.loc_kp, kp, block=False)
            if positions is not None and m.name in positions:  # Do positions last to make sure vel/kp is updated
                pos = positions[m.name]
                if pos is not None and abs(pos - self._last_sent_positions[m.name]) > self.config.position_update_threshold:
                    self._last_sent_positions[m.name] = pos
                    m.write_param(m.PARAM_SET.loc_ref, pos, block=False)
    
    def go_to(self, positions: dict[str, float], total_time: float, kps: Optional[dict[str, float]] = None) -> None:
        """Go to the given positions in the given time.
        
        Args:
            positions: Dict mapping motor name to position. Will only move the motors that are present.
            total_time: The total time to reach the positions.
            kps: Dict mapping motor name to kp.
        """
        curr_pos = self.capture_position(fresh_values=True)
        velocities = {m.name: (positions[m.name] - curr_pos[m.name]) / total_time for m in self.actuators_by_name.values() if m.name in positions}

        if self._mode == "position":
            self.set_position(positions, velocities, kps=kps)
        else:
            self.set_op_targets(positions=positions, velocities=velocities, kps=kps)
    
    def enable(self) -> None:
        """Enable the arm."""
        if self._enabled:
            return
        
        if self._mode == "operation":
            raise NotImplementedError("Enable is not implemented in operation mode")
        
        for motor in self.actuators_by_name.values():
            motor.set_run_mode(RobstrideRunMode.Position, block=True)
            motor.enable(block=True)
        
        self._enabled = True
        self.freeze()
    
    def disable(self) -> None:
        """Disable the arm. Moves to home position first."""
        if not self._enabled:
            return
        
        self.home(block=True)

        self._enabled = False
        for motor in self.actuators_by_name.values():
            motor.disable(block=True)
    
    def home(self, block: bool = True) -> None:
        """Home the arm.
        
        Args:
            block: Whether to block the current thread until the home is complete.
        """
        vels = {m.name: 0.4 for m in self.actuators_by_name.values()}

        if self._mode == "position":
            self.set_position({m.name: 0.0 for m in self.actuators_by_name.values()}, velocities=vels)
        else:
            self.set_op_targets(positions={m.name: 0.0 for m in self.actuators_by_name.values()}, velocities=vels)

        if block:
            def block_func() -> None:
                all_homed = True
                for motor in self.actuators_by_name.values():
                    if abs(motor.read_param(motor.PARAM_SET.mech_pos, block=True)) > 0.01:
                        all_homed = False
                        break
                return all_homed
            
            exponential_timeout(30.0, await_true=block_func, start_delay=0.01, max_delay=0.1)
    
    def freeze(self) -> None:
        """Freeze the arm."""
        pos, vels = self.capture_position(), {m.name: 0.1 for m in self.actuators_by_name.values()}
        if self._mode == "position":
            self.set_position(pos, velocities=vels)
        else:
            self.set_op_targets(positions=pos, velocities=vels)

    def _initialize(self, allow_load: Optional[bool] = None) -> None:
        """Initialize the arm."""
        self.recalibrate(allow_load=allow_load)
    
    def _calibrate_and_pos_motor(self, motor: RobstrideMotor, position: float = 0.0) -> None:
        """Calibrate a motor, then set it to the given position and wait for it to reach the position."""
        motor._calibrate(allow_load=False, home=False)
        motor.set_run_mode(RobstrideRunMode.Position, block=True)
        motor.enable(block=True)
        motor.set_target_position(position, block=True)
        speed = motor.config.calibration_config.speed * motor.config.calibration_config.fast_find_speed_mult
        motor.set_target_velocity(speed, block=True)

        timeout = motor.config.calibration_config.torque_limit_timeout
        debug(f"[{motor.config.name}]: calibration complete, moving to position {position}")
        motor.await_param(motor.PARAM_SET.mech_pos, position, 0.01, check_errors=True, 
                          torque_limit=motor.config.calibration_config.torque_threshold, timeout=timeout)
    
    def recalibrate(self, allow_load: Optional[bool] = None) -> None:
        """Recalibrate the arm."""
        debug(f"Recalibrating arm {self.config.module_name} with allow_load={allow_load}")
        if allow_load is None or allow_load:
            try:
                debug(f"Loading full calibration state for arm {self.config.module_name}")
                calibrate_actuator_group(list(self.actuators_by_name.values()), allow_load=True, only_load=True)
                return
            except Exception:
                info(f"Could not load full calibration state for arm {self.config.module_name}: {format_exc()}")

        if self.config.require_approval_for_calibration:
            notice(ARM_RECALIBRATION_NOTICE.format(arm_name=self.config.module_name))
            flush_logs()
            if input().lower() not in ["y", "yes"]:
                raise ValueError("Calibration cancelled by user")

        # Calibrate the motors that don't need a special position and can just return home
        self._calibrate_and_pos_motor(self.shoulder_yaw_motor, position=0.0)
        self._calibrate_and_pos_motor(self.wrist_yaw_motor, position=0.0)
        self._calibrate_and_pos_motor(self.wrist_pitch_motor, position=0.0)

        # Calibrate elbow, then move to wrist-roll calibration position (bend elbow up a little so we don't hit our 
        # torso) and calibrate wrist roll motor
        # For shaft-oriented coordinates, we need to flip the sign on only the left motor.
        elb_min, elb_max = self.elbow_motor.config.angle_range
        elb_mult = -1.0 if abs(elb_min) > abs(elb_max) else 1.0
        self._calibrate_and_pos_motor(self.elbow_motor, position=elb_mult * deg2rad(135))
        self._calibrate_and_pos_motor(self.wrist_roll_motor, position=0.0)

        # Lock the shoulder roll motor in place to calibrate shoulder pitch
        self.shoulder_roll_motor.set_run_mode(RobstrideRunMode.Position, block=True)
        self.shoulder_roll_motor.enable(block=True)
        shoulder_roll_pos = self.shoulder_roll_motor.read_param(self.shoulder_roll_motor.PARAM_SET.mech_pos, block=True)
        self.shoulder_roll_motor.set_target_position(shoulder_roll_pos, block=True)

        # Calibrate pitch motor, then move outwards so we can reach full calibration range of shoulder roll motor
        # We need to flip the sign on the pitch motor if it's on the left side of the robot
        shr_mult = -1.0 if self.config.side == "left" else 1.0
        self._calibrate_and_pos_motor(self.shoulder_pitch_motor, position=shr_mult * deg2rad(-50))
        self._calibrate_and_pos_motor(self.shoulder_roll_motor, position=0.0)

        # Move elbow and shoulder and back to home position
        param_mech_pos = self.elbow_motor.PARAM_SET.mech_pos
        timeout = self.elbow_motor.config.calibration_config.torque_limit_timeout
        self.elbow_motor.set_target_position(0, block=True)
        self.shoulder_pitch_motor.set_target_position(0, block=True)
        self.elbow_motor.await_param(param_mech_pos, 0, 0.01, check_errors=True, timeout=timeout)
        self.shoulder_pitch_motor.await_param(param_mech_pos, 0, 0.01, check_errors=True, timeout=timeout)

        # Finally, disable all the motors
        for motor in self.actuators_by_name.values():
            motor.disable(block=True)
    
    def _abort_impl(self):
        if not self._enabled:
            return
        elif self.config.on_abort_action == "disable":
            self.disable()
        elif self.config.on_abort_action == "freeze":
            self.freeze()


class Robstride7MArmSystemConfig(ArmsSystemConfig):
    """Configuration for a full Robstride arm system."""
    right_arm: Optional[Robstride7MArmConfig]
    """Configuration for the right arm. Leave None to not include a right arm."""
    left_arm: Optional[Robstride7MArmConfig]
    """Configuration for the left arm. Leave None to not include a left arm."""


class Robstride7MArmSystem(ArmsSystem[Robstride7MArmSystemConfig]):
    """A system that controls 1-2 Robstride arms."""

    right_arm: Optional[Robstride7MArm]
    """The right arm. None if not using a right arm."""
    left_arm: Optional[Robstride7MArm]
    """The left arm. None if not using a left arm."""

    def __init__(self, config: Robstride7MArmSystemConfig):
        super().__init__(config)

        self.right_arm = Robstride7MArm(config.right_arm) if config.right_arm is not None else None
        self.left_arm = Robstride7MArm(config.left_arm) if config.left_arm is not None else None

    def _initialize(self, allow_load: Optional[bool] = None) -> None:
        """Initialize the arms system."""
        if self.right_arm is not None:
            self.right_arm._initialize(allow_load=allow_load)
        if self.left_arm is not None:
            self.left_arm._initialize(allow_load=allow_load)
    
    def recalibrate(self, allow_load: Optional[bool] = None) -> None:
        """Recalibrate the arms system."""
        if self.right_arm is not None:
            self.right_arm.recalibrate(allow_load=allow_load)
        if self.left_arm is not None:
            self.left_arm.recalibrate(allow_load=allow_load)

    def capture_position(self) -> dict[str, dict[str, float]]:
        """Capture the position of the arms.
        
        Returns:
            dict[str, dict[str, float]]: Dict mapping arm name to dict mapping motor name to current position.
        """
        return {
            "right_arm": self.right_arm.capture_position() if self.right_arm is not None else None,
            "left_arm": self.left_arm.capture_position() if self.left_arm is not None else None
        }
    
    def set_position(
        self, left_arm: dict[str, float], right_arm: dict[str, float], kps: Optional[dict[str, float]] = None
    ) -> None:
        """Set the position of the arms.
        
        Args:
            left_arm: Dict mapping motor name to position.
            right_arm: Dict mapping motor name to position.
            kps: Dict mapping motor name to kp. Includes all motors, left arm and right, if using
        """
        if self.left_arm is not None:
            self.left_arm.set_position(left_arm, kps=kps)
        if self.right_arm is not None:
            self.right_arm.set_position(right_arm, kps=kps)
    
    def enable(self) -> None:
        """Enable the arms system."""
        if self.right_arm is not None:
            self.right_arm.enable()
        if self.left_arm is not None:
            self.left_arm.enable()
    
    def disable(self) -> None:
        """Disable the arms system. Moves to home position first."""
        # Move both to home at the same time without blocking, then block for both
        if self.right_arm is not None and self.left_arm is not None:
            if self.right_arm._enabled:
                self.right_arm.home(block=False)
            if self.left_arm._enabled:
                self.left_arm.home(block=False)
        
        if self.right_arm is not None and self.right_arm._enabled:
            self.right_arm.disable()
        if self.left_arm is not None and self.left_arm._enabled:
            self.left_arm.disable()

    def home(self) -> None:
        """Home the arms system."""
        if self.right_arm is not None:
            self.right_arm.home()
        if self.left_arm is not None:
            self.left_arm.home()
    
    def freeze(self) -> None:
        """Freeze the arms system."""
        if self.right_arm is not None:
            self.right_arm.freeze()
        if self.left_arm is not None:
            self.left_arm.freeze()
    
    def _abort_impl(self):
        self.disable()


ARM_RECALIBRATION_NOTICE = """
===============
ARM CALIBRATION
===============

The arm `{arm_name}` requires calibration. Ensure arm is in the home position, and there is nothing within arms reach
of the robot for safety. 'y' to continue, 'n' to cancel.
"""
