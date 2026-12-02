"""A simple arms system built from the Robstride 7M arm without its wrist pitch and wrist roll motors: shoulder pitch,
shoulder roll, shoulder yaw, elbow and wrist yaw (a 5-DOF arm).

Unlike `arms_system.py`, there is no gravity compensation, motion planning, URDF or control modes. The only way to move
the arm is `set_targets()`, which sets the setpoint of Robstride's Operation Command mode for each motor:

`torque = kp * (position - measured_position) + kd * (velocity - measured_velocity) + t_off`
"""
import numpy as np

from .actuator_system import ActuatorSystem, ActuatorSystemConfig
from .arms_system import ARM_RECALIBRATION_NOTICE
from feathersdk.configs import PyDField
from feathersdk.robot.actuators import RobstrideMotor, RobstrideMotorConfig, calibrate_actuator_group
from feathersdk.robot.actuators.robstride import RobRunMode
from feathersdk.quill_defs.python_qdefs.robstride_qdef import rob_kd_lim, rob_kp_lim
from feathersdk.utils.feathertypes import Optional, Literal, TYPE_CHECKING, Dict
from feathersdk.logging import notice, info, debug, flush_logs, log_event
from feathersdk.utils import deg2rad, format_exc, FeatherThreadLock, try_log_exc


if TYPE_CHECKING:
    from feathersdk.robot.robot import FeatherRobot


class Rob5MArmConfig(ActuatorSystemConfig):
    """Configuration for a single 5-motor Robstride arm (a 7M arm without its wrist pitch and wrist roll)."""
    operating_frequency: float = PyDField(default=50.0)
    """How often (Hz) the arm polls its motors' feedback and sends them their newest targets."""
    module_name: str = PyDField(default="rob5m_arm")
    """The name of the module."""
    side: Literal["left", "right"] = PyDField(json_schema_extra={"testing_default": "left"})
    """The side of the robot that the arm is on. Sets the sign of the calibration poses."""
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

    require_approval_for_calibration: bool = PyDField(default=True)
    """Whether to require approval for calibration by prompting the user for permission. Should always be True for
       production systems for safety!"""
    on_abort_action: Literal["disable", "freeze"] = PyDField(default="disable")
    """What to do when the arm is aborted. "disable" to disable the motors (the arm goes limp, there is no gravity
       compensation!), "freeze" to leave the motors enabled holding their position at the time of the abort."""


class Robstride5MArm(ActuatorSystem[Rob5MArmConfig, RobstrideMotor]):
    """A single Robstride arm with 5 motors, controlled directly with `set_targets()`."""

    def __init__(self, config: Rob5MArmConfig, robot: 'FeatherRobot'):
        super().__init__(config, robot)
        self._enabled = False

        self.shoulder_pitch_motor = RobstrideMotor(self.config.shoulder_pitch_motor, self)
        self.shoulder_roll_motor = RobstrideMotor(self.config.shoulder_roll_motor, self)
        self.shoulder_yaw_motor = RobstrideMotor(self.config.shoulder_yaw_motor, self)
        self.elbow_motor = RobstrideMotor(self.config.elbow_motor, self)
        self.wrist_yaw_motor = RobstrideMotor(self.config.wrist_yaw_motor, self)
        self.motor_order = [self.shoulder_pitch_motor, self.shoulder_roll_motor, self.shoulder_yaw_motor,
                            self.elbow_motor, self.wrist_yaw_motor]
        self._motor_names = [m.name for m in self.motor_order]

        # The setpoint sent to the motors every tick, one value per motor in `motor_order`. Written by set_targets()
        # (any thread), read by the arm thread.
        configs = [m.config for m in self.motor_order]
        self._default_kp = np.array([c.default_op_kp for c in configs])
        self._default_kd = np.array([c.default_op_kd for c in configs])
        self._lock = FeatherThreadLock("rob5m_arm_targets_lock")
        self._setpoint = {"positions": np.zeros(5), "velocities": np.zeros(5), "kp": self._default_kp.copy(),
                          "kd": self._default_kd.copy(), "t_off": np.zeros(5)}

    def _initialize(self, load_calibration: Optional[bool] = None) -> None:
        """Calibrate (or load the calibration of) the motors and start the arm thread. The arm starts disabled."""
        self.recalibrate(load_calibration=load_calibration)
        self._start_thread()

    def _send(self) -> None:
        """Send every motor its current setpoint."""
        with self._lock:
            s = {k: v.copy() for k, v in self._setpoint.items()}
        for i, motor in enumerate(self.motor_order):
            motor.operation_command(torque=s["t_off"][i], angle=s["positions"][i], velocity=s["velocities"][i],
                                    kp=s["kp"][i], kd=s["kd"][i], clamp=True)

    def _thread_step(self) -> None:
        """Step function for the arm thread: poll each motor's feedback, then send every motor its setpoint."""
        # Still poll each motor in case users want to record telemetry while the arm is disabled.
        for motor in self.motor_order:
            if motor.initialized:
                motor.trigger_feedback_frame(update_hz=self.config.operating_frequency, block=False)
        if self._enabled:
            for motor in self.motor_order:
                if motor.initialized:
                    motor.check_warn_on_feedback_delay(motor.PARAMS.FB_POSITION)
            self._send()

    def capture_position(self, trigger_feedback: bool = False) -> Dict[str, float]:
        """Returns a dictionary mapping motor name to last-received angular position (rad).

        Args:
            trigger_feedback: Whether to request a feedback frame from each motor first. You should only need this to
                get telemetry from an arm that is currently disabled.
        """
        if trigger_feedback:
            for motor in self.motor_order:
                motor.trigger_feedback_frame(block=False)
        return {m.name: m.telemetry[m.PARAMS.FB_POSITION, -1] for m in self.motor_order}

    def _check_targets(self, **targets: Optional[Dict[str, float]]) -> Dict[str, Dict[int, float]]:
        """Check every value of a `set_targets()` call without applying anything. Returns, per argument, the values
        by motor index. Raises ValueError as `set_targets()` describes. Written as "within" comparisons so NaN fails."""
        motors = self.motor_order
        cmd_range = np.array([m.command_angle_range() for m in motors])  # calibrated, else configured
        cfg_range = np.array([m.config.angle_range for m in motors])
        max_velocity = np.array([m.config.max_velocity for m in motors])
        max_torque = np.array([m.config.max_torque for m in motors])
        bounds = {  # per argument: (lowest, highest) allowed value of each motor
            "positions": (np.maximum(cmd_range[:, 0], cfg_range[:, 0]), np.minimum(cmd_range[:, 1], cfg_range[:, 1])),
            "velocities": (-max_velocity, max_velocity),
            "kp": (np.zeros(5), np.array([rob_kp_lim[m.config.version] for m in motors])),
            "kd": (np.zeros(5), np.array([rob_kd_lim[m.config.version] for m in motors])),
            "t_off": (-max_torque, max_torque),
        }
        checked: Dict[str, Dict[int, float]] = {arg: {} for arg in targets}
        for arg, values in targets.items():
            for name, value in (values or {}).items():
                if name not in self._motor_names:
                    raise ValueError(f"{arg}: not a motor of {self.config.module_name}: {name!r}")
                i = self._motor_names.index(name)
                low, high = bounds[arg][0][i], bounds[arg][1][i]
                if not low <= value <= high:
                    raise ValueError(f"{name}: {arg} {value} not within [{low:.4f}, {high:.4f}]")
                checked[arg][i] = value
        return checked

    def _apply_targets(self, checked: Dict[str, Dict[int, float]]) -> None:
        """Store checked values as the setpoint the arm thread sends from its next tick."""
        with self._lock:
            for arg, values in checked.items():
                for i, value in values.items():
                    self._setpoint[arg][i] = value

    def set_targets(
        self,
        positions: Optional[Dict[str, float]] = None,
        velocities: Optional[Dict[str, float]] = None,
        kp: Optional[Dict[str, float]] = None,
        kd: Optional[Dict[str, float]] = None,
        t_off: Optional[Dict[str, float]] = None,
    ) -> None:
        """Sets the Operation Command setpoint of one or more motors. Each motor applies the torque

        `kp * (position - measured_position) + kd * (velocity - measured_velocity) + t_off`

        There is no motion planning: the motor is commanded to `positions` right away, so a far-away target is a hard
        jump, and there is no gravity compensation either, so use `kp`, `kd` and `t_off` to hold the arm up.

        Every argument is a dict keyed by motor name (`shoulder_pitch_left`, ...). Motors missing from a dict, and
        arguments that are None, keep their last value. Right after `enable()` the setpoint is the current position,
        zero velocity and `t_off`, and each motor's `default_op_kp` and `default_op_kd`. The setpoint is sent to the
        motors every tick (`config.operating_frequency`).

        Args:
            positions: Target angles (rad).
            velocities: Target velocities (rad/s).
            kp: Position gains.
            kd: Velocity gains.
            t_off: Feed-forward torques (N·m).

        Raises:
            RuntimeError: The arm is not enabled.
            ValueError: A key is not a motor of this arm, or a value is NaN or outside its limits (a position outside
                the motor's commandable range, a velocity above `max_velocity`, a kp or kd outside 0 to the motor
                version's limit, a `t_off` above `max_torque`). Nothing changes then.
        """
        if not self._enabled:
            raise RuntimeError(f"{self.config.module_name} is not enabled: call enable() before set_targets()")
        self._apply_targets(self._check_targets(positions=positions, velocities=velocities, kp=kp, kd=kd,
                                                t_off=t_off))

    def freeze(self) -> None:
        """Hold the arm where it is: target the measured position with zero velocity and `t_off`, and each motor's
        default gains. Without gravity compensation the arm may sag, depending on those gains."""
        position = self.capture_position()
        with self._lock:
            self._setpoint["positions"][:] = [position[n] for n in self._motor_names]
            self._setpoint["velocities"][:] = 0.0
            self._setpoint["t_off"][:] = 0.0
            self._setpoint["kp"][:] = self._default_kp
            self._setpoint["kd"][:] = self._default_kd
        log_event("freeze", self.config.module_name)

    def enable(self) -> None:
        """Enable the arm: put the motors in Operation mode and hold their current position (see `freeze()`)."""
        if self._enabled:
            return
        self.capture_position(trigger_feedback=True)
        for motor in self.motor_order:
            motor.set_run_mode(RobRunMode.OPERATION, block=True, check=True)
        self.freeze()  # the setpoint is the current position before the motors can be commanded
        for motor in self.motor_order:
            motor.enable(block=True)
        self._enabled = True

    def disable(self) -> None:
        """Disable the arm. The motors go limp immediately: there is no homing, so support the arm first."""
        if not self._enabled:
            return
        self._enabled = False
        for motor in self.motor_order:
            motor.disable(block=True)

    def _calibrate_and_pos_motor(self, motor: RobstrideMotor, position: float = 0.0) -> None:
        """Calibrate a motor, then set it to the given position and wait for it to reach the position."""
        motor._calibrate(load_calibration=False, home=False)
        motor.set_run_mode(RobRunMode.POSITION_PP, block=True, check=True)
        speed = motor.config.calibration_config.speed * motor.config.calibration_config.fast_find_speed_mult
        motor.set_target_velocity(speed, block=True, check=True)
        motor.enable(block=True)
        motor.set_target_position(position, block=True, check=True)

        timeout = motor.config.calibration_config.torque_limit_timeout
        debug(f"[{motor.config.name}]: calibration complete, moving to position {position}")
        motor.await_param(motor.PARAMS.FB_POSITION, position, 0.01, check_errors=True,
                          torque_limit=motor.config.calibration_config.torque_threshold, timeout=timeout)

    def recalibrate(self, load_calibration: Optional[bool] = None) -> None:
        """Recalibrate the arm. Same sequence as the 7M arm without the wrist pitch and wrist roll motors. Leaves the
        motors disabled.

        Args:
            load_calibration: If True, load calibration state from file instead of recalibrating. None tries to load it
                first and recalibrates if that fails.
        """
        debug(f"Recalibrating arm {self.config.module_name} with load_calibration={load_calibration}")
        if load_calibration is None or load_calibration:
            try:
                debug(f"Loading full calibration state for arm {self.config.module_name}")
                calibrate_actuator_group(self.motor_order, load_calibration=True, only_load=True)
                return
            except Exception:
                info(f"Could not load full calibration state for arm {self.config.module_name}: {format_exc()}")

        log_event("recalibrate", self.config.module_name, load_calibration=load_calibration)
        if self.config.require_approval_for_calibration:
            notice(ARM_RECALIBRATION_NOTICE.format(arm_name=self.config.module_name))
            flush_logs()
            if input().lower() not in ["y", "yes"]:
                raise ValueError("Calibration cancelled by user")

        # Calibrate the motors that don't need a special position and can just return home
        self._calibrate_and_pos_motor(self.shoulder_yaw_motor, position=0.0)
        self._calibrate_and_pos_motor(self.wrist_yaw_motor, position=0.0)

        # Calibrate the elbow and leave it bent up a little (as the 7M arm does) so the
        # shoulder calibration below doesn't hit the torso. For shaft-oriented coordinates, we need to flip the sign
        # on only the left motor.
        elb_min, elb_max = self.elbow_motor.config.angle_range
        elb_mult = -1.0 if abs(elb_min) > abs(elb_max) else 1.0
        self._calibrate_and_pos_motor(self.elbow_motor, position=elb_mult * deg2rad(135))

        # Lock the shoulder roll in place before calibrating shoulder pitch. This motor is not homed
        # yet, so FB_POSITION is the raw encoder angle and is sometimes outside the configured joint range.
        # Skip the Teensy LOC_REF range check for this hold. Clamping would command a different angle.
        self.shoulder_roll_motor.set_run_mode(RobRunMode.POSITION_PP, block=True, check=True)
        self.shoulder_roll_motor.enable(block=True)
        pos = self.shoulder_roll_motor.read_param_await(self.shoulder_roll_motor.PARAMS.FB_POSITION)
        self.shoulder_roll_motor.set_skip_write_param_checks(True)
        try:
            self.shoulder_roll_motor.set_target_position(pos, block=True, check=True)
        finally:
            self.shoulder_roll_motor.set_skip_write_param_checks(False)

        # Calibrate pitch motor, then move outwards so we can reach full calibration range of shoulder roll motor
        # We need to flip the sign on the pitch motor if it's on the left side of the robot
        shr_mult = -1.0 if self.config.side == "left" else 1.0
        self._calibrate_and_pos_motor(self.shoulder_pitch_motor, position=shr_mult * deg2rad(-50))
        self._calibrate_and_pos_motor(self.shoulder_roll_motor, position=0.0)

        # Move elbow and shoulder back to home position
        param_mech_pos = self.elbow_motor.PARAMS.FB_POSITION
        timeout = self.elbow_motor.config.calibration_config.torque_limit_timeout
        self.elbow_motor.set_target_position(0, block=True, check=True)
        self.shoulder_pitch_motor.set_target_position(0, block=True, check=True)
        self.elbow_motor.await_param(param_mech_pos, 0, 0.01, check_errors=True, timeout=timeout)
        self.shoulder_pitch_motor.await_param(param_mech_pos, 0, 0.01, check_errors=True, timeout=timeout)

        # Finally, disable all the motors
        for motor in self.motor_order:
            motor.disable(block=True)

    def _abort_impl(self) -> None:
        log_event("abort", self.config.module_name, action=self.config.on_abort_action, enabled=self._enabled)
        if self._enabled:
            if self.config.on_abort_action == "disable":
                self.disable()
            elif self.config.on_abort_action == "freeze":
                # The thread stops below, and the motors keep their last command after it: make it a hold.
                with try_log_exc(f"{self.config.module_name}: freeze on abort failed"):
                    self.freeze()
                    self._send()
        super()._abort_impl()


class Rob5MArmsSystemConfig(ActuatorSystemConfig):
    """Configuration for a system of 1-2 5-motor Robstride arms."""
    module_name: str = PyDField(default="rob5m_arms_system")
    """The name of the arms system."""
    right_arm: Optional[Rob5MArmConfig]
    """Configuration for the right arm. Leave None to not include a right arm."""
    left_arm: Optional[Rob5MArmConfig]
    """Configuration for the left arm. Leave None to not include a left arm."""


class Rob5MArmsSystem(ActuatorSystem[Rob5MArmsSystemConfig, RobstrideMotor]):
    """A system that controls 1-2 5-motor Robstride arms, directly with `set_targets()`."""

    right_arm: Optional[Robstride5MArm]
    """The right arm. None if not using a right arm."""
    left_arm: Optional[Robstride5MArm]
    """The left arm. None if not using a left arm."""

    def __init__(self, config: Rob5MArmsSystemConfig, robot: 'FeatherRobot'):
        super().__init__(config, robot)
        self.right_arm = Robstride5MArm(config.right_arm, robot) if config.right_arm is not None else None
        self.left_arm = Robstride5MArm(config.left_arm, robot) if config.left_arm is not None else None
        self._arms = [arm for arm in (self.right_arm, self.left_arm) if arm is not None]

    def _initialize(self, load_calibration: Optional[bool] = None) -> None:
        """Initialize the arms system."""
        for arm in self._arms:
            arm._initialize(load_calibration=load_calibration)

    def recalibrate(self, load_calibration: Optional[bool] = None) -> None:
        """Recalibrate the arms system."""
        for arm in self._arms:
            arm.recalibrate(load_calibration=load_calibration)

    def capture_position(self, trigger_feedback: bool = False) -> Dict[str, float]:
        """Dict mapping each motor name of both arms to its current position (rad). See
        `Robstride5MArm.capture_position()`."""
        positions: Dict[str, float] = {}
        for arm in self._arms:
            positions.update(arm.capture_position(trigger_feedback=trigger_feedback))
        return positions

    def set_targets(
        self,
        positions: Optional[Dict[str, float]] = None,
        velocities: Optional[Dict[str, float]] = None,
        kp: Optional[Dict[str, float]] = None,
        kd: Optional[Dict[str, float]] = None,
        t_off: Optional[Dict[str, float]] = None,
    ) -> None:
        """Operation-mode setpoints for motors of both arms; each dict is keyed by motor name and may name motors of
        either arm. See `Robstride5MArm.set_targets()`. Every value is checked before any arm is changed, so a bad
        value never leaves only one arm moved.

        Raises:
            RuntimeError: An arm is not enabled.
            ValueError: As `Robstride5MArm.set_targets()`, or a key is not a motor of these arms.
        """
        args = {"positions": positions, "velocities": velocities, "kp": kp, "kd": kd, "t_off": t_off}
        names = {n for arm in self._arms for n in arm._motor_names}
        for arg, values in args.items():
            if values is not None and not values.keys() <= names:
                raise ValueError(f"{arg}: not a motor of these arms: {sorted(values.keys() - names)}")
        for arm in self._arms:
            if not arm._enabled:
                raise RuntimeError(f"{arm.config.module_name} is not enabled: call enable() before set_targets()")
        checked = []
        for arm in self._arms:
            mine = set(arm._motor_names)
            checked.append(arm._check_targets(**{
                arg: None if values is None else {n: v for n, v in values.items() if n in mine}
                for arg, values in args.items()
            }))
        for arm, values in zip(self._arms, checked):
            arm._apply_targets(values)

    def freeze(self) -> None:
        """Hold both arms where they are. See `Robstride5MArm.freeze()`."""
        for arm in self._arms:
            arm.freeze()

    def enable(self) -> None:
        """Enable the arms system."""
        for arm in self._arms:
            arm.enable()

    def disable(self) -> None:
        """Disable the arms system. The motors go limp immediately: support the arms first."""
        for arm in self._arms:
            arm.disable()

    def _abort_impl(self) -> None:
        for arm in self._arms:
            arm._abort_impl()
        super()._abort_impl()
