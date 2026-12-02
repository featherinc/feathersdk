"""Dead-reckoning odometry for a three-wheel swerve base from motor mech_pos feedback."""
import math
import numpy as np
from feathersdk.configs import PyDField
from feathersdk.robot.robot_module import RobotModule, RobotModuleConfig
from feathersdk.utils.feathertypes import List, Tuple, Optional, Dict, Sequence, Literal, NamedTuple, TYPE_CHECKING
from feathersdk.utils import FeatherThread, FeatherThreadLock, try_log_exc, ensure

if TYPE_CHECKING:
    from feathersdk.robot.actuators.robstride import RobstrideMotor
    from feathersdk.robot.robot import FeatherRobot
    from feathersdk.robot.actuator_systems import ThreeWheelHolonomicRobstrideNavigationSystem


# Robstride motor-feedback angle encoding spans [-4π, 4π] (see message_handler).
_FEEDBACK_ANGLE_PERIOD = 8.0 * math.pi
_FEEDBACK_ANGLE_HALF = 4.0 * math.pi


class OdometryPose(NamedTuple):
    """Dead-reckoned pose of the robot base in the world/odometry frame."""
    x: float
    """X position in meters. +X is forward at yaw=0."""
    y: float
    """Y position in meters. +Y is left at yaw=0."""
    yaw: float
    """Yaw in radians. Positive is counter-clockwise."""


class WheelOdometryServiceConfig(RobotModuleConfig):
    """Configuration for wheel-encoder odometry."""
    odometry_source: Literal["wheel"] = PyDField(default="wheel")
    """Selects this config as wheel-encoder odometry on `FeatherRobotConfig.odometry_service_config`."""
    module_name: str = PyDField(default="wheel_odometry_service")
    """The name of the module."""
    operating_frequency: float = PyDField(gt=0.0, lt=1000.0, default=30.0)
    """The operating frequency of the wheel odometry service in Hz."""
    wheel_size_mult: float = PyDField(gt=0.0, default=1.0)
    """Scale applied to the URDF / nav wheel radius (wear, squish, etc.)."""


class WheelOdometryService(RobotModule[WheelOdometryServiceConfig]):
    """Integrates turning/drive mech_pos into a rigid-body base pose via least squares.

    Each module's drive Δmech_pos is projected along its steering angle into a body-frame
    displacement. The three modules overdetermine (δx, δy, δψ), so wheels may roll at
    different rates without a separate code path.

    Requires `robot.navigation_system`. Geometry comes from `NavigationSystemConfig.wheel_radius`
    / `wheel_positions` once navigation has initialized, or from the URDF if those are unset.
    """

    def __init__(self, config: WheelOdometryServiceConfig, robot: 'FeatherRobot') -> None:
        super().__init__(config, robot)
        if robot.navigation_system is None:
            raise ValueError("WheelOdometryService requires a robot with a navigation system")

        self._nav: 'ThreeWheelHolonomicRobstrideNavigationSystem' = robot.navigation_system
        self._modules: Optional[List[Tuple['RobstrideMotor', 'RobstrideMotor', Tuple[float, float]]]] = None
        self._wheel_radius = 0.0
        self._odom_pinv: Optional[np.ndarray] = None
        self._lock = FeatherThreadLock("wheel_odometry_service")
        self._pose = OdometryPose(0.0, 0.0, 0.0)
        self._prev_drive_pos: Optional[Dict[str, float]] = None

        self._thread = FeatherThread(
            step_target=self._thread_step,
            name="wheel_odometry_service_thread",
            operating_frequency=self.config.operating_frequency,
        ).start()

    def get_pose(self) -> OdometryPose:
        """Return the current dead-reckoned pose `(x, y, yaw)` in meters / radians."""
        with self._lock:
            return self._pose
        raise RuntimeError("Unreachable code path")

    def seed(self) -> None:
        """Record current drive mech_pos as the integration baseline (no pose change)."""
        if not self._bind_if_ready():
            return
        with self._lock:
            self._prev_drive_pos = {
                drive.config.name: drive.telemetry.get_latest_value(drive.PARAMS.FB_POSITION, default=0.0)
                for _, drive, _ in ensure(self._modules)
            }

    def reset(self, pose: OdometryPose = OdometryPose(0.0, 0.0, 0.0)) -> None:
        """Reset the pose and re-seed drive encoder baselines.

        Args:
            pose: Pose to set as the new origin. Defaults to `(0, 0, 0)`.
        """
        if not self._bind_if_ready():
            with self._lock:
                self._pose = pose
                self._prev_drive_pos = None
            return
        with self._lock:
            self._pose = pose
            self._prev_drive_pos = {
                drive.config.name: drive.telemetry.get_latest_value(drive.PARAMS.FB_POSITION, default=0.0)
                for _, drive, _ in ensure(self._modules)
            }

    def update(self) -> None:
        """Integrate one step from the latest turning/drive mech_pos readings.

        Skips the step if navigation is not initialized or any module is missing telemetry.
        """
        if not self._bind_if_ready():
            return

        readings: List[Tuple[float, float, str]] = []
        for turn, drive, _ in ensure(self._modules):
            phi = turn.telemetry.get_latest_value(turn.PARAMS.FB_POSITION, default=None)
            theta = drive.telemetry.get_latest_value(drive.PARAMS.FB_POSITION, default=None)
            if phi is None or theta is None:
                return
            readings.append((phi, theta, drive.config.name))

        with self._lock:
            if self._prev_drive_pos is None:
                self._prev_drive_pos = {name: theta for _, theta, name in readings}
                return

            wheel_deltas: List[Tuple[float, float]] = []
            for phi, theta, name in readings:
                dtheta = theta - self._prev_drive_pos[name]
                self._prev_drive_pos[name] = theta
                # Robstride feedback packs mech_pos into [-4π, 4π]. Continuous
                # drive rotation wraps that range (~8π period); unwrap the delta
                # so a +ε step across the discontinuity is not treated as -8π.
                dtheta = (dtheta + _FEEDBACK_ANGLE_HALF) % _FEEDBACK_ANGLE_PERIOD - _FEEDBACK_ANGLE_HALF
                ds = self._wheel_radius * dtheta
                # Steering FB_POSITION is clockwise-positive: 0 = forward, +π/2 = right.
                # Body frame is +X forward, +Y left, so the rolling direction is (cos φ, −sin φ).
                wheel_deltas.append((ds * math.cos(phi), -ds * math.sin(phi)))

            dx_b, dy_b, dpsi = _body_twist_from_wheel_deltas(wheel_deltas, ensure(self._odom_pinv))
            x, y, yaw = self._pose
            c, s = math.cos(yaw), math.sin(yaw)
            self._pose = OdometryPose(
                x + c * dx_b - s * dy_b,
                y + s * dx_b + c * dy_b,
                math.atan2(math.sin(yaw + dpsi), math.cos(yaw + dpsi)),
            )

    def _bind_if_ready(self) -> bool:
        """True once navigation is initialized and wheel geometry is bound."""
        if self._modules is not None:
            return True
        if not getattr(self._nav, "is_initialized", False):
            return False
        self._bind_nav()
        return self._modules is not None

    def _bind_nav(self) -> None:
        """Read wheel geometry from navigation config or the URDF."""
        turning_motors, drive_motors = self._nav.turning_motors, self._nav.drive_motors
        if len(turning_motors) != 3 or len(drive_motors) != 3:
            raise ValueError("WheelOdometryService expects exactly 3 turning and 3 drive motors")

        positions = list(self._nav.config.wheel_positions)
        radius = float(self._nav.config.wheel_radius)
        if len(positions) != 3 or radius <= 0.0:
            geometries = []
            if self.robot is None or self.robot.urdf_loader is None:
                raise ValueError("Wheel odometry requires a loaded robot URDF or NavigationSystem wheel geometry")
            for drive in drive_motors:
                link = drive.config.urdf_link_name
                if not link:
                    raise ValueError(f"Drive motor `{drive.config.name}` is missing urdf_link_name required for odometry")
                if link not in self.robot.urdf_loader.wheel_geometries:
                    raise ValueError(f"No wheel geometry for urdf_link_name `{link}` (motor `{drive.config.name}`). ")
                geometries.append(self.robot.urdf_loader.wheel_geometries[link])
            if len(positions) != 3:
                positions = [(float(g.center[0]), float(g.center[1])) for g in geometries]
            if radius <= 0.0:
                radius = float(np.mean([g.radius for g in geometries]))

        self._wheel_radius = radius * float(self.config.wheel_size_mult)
        self._modules = list(zip(turning_motors, drive_motors, positions))
        self._odom_pinv = _build_odometry_pinv(positions)

    def _thread_step(self) -> None:
        """Integrate the latest wheel encoder sample."""
        with try_log_exc("Error updating wheel odometry"):
            self.update()

    def _abort_impl(self) -> None:
        """Abort the wheel odometry service thread."""
        self._thread.terminate(block=True)


def _build_odometry_pinv(module_positions: Sequence[Tuple[float, float]]) -> np.ndarray:
    """Build the 3x6 left pseudoinverse for rigid-body twist recovery from wheel deltas.

    For each module at (x_i, y_i), the body twist (δx, δy, δψ) produces wheel motion:
        d_i = (δx, δy) + δψ * (-y_i, x_i)
    Stacking three modules gives a 6x3 system; the pseudoinverse solves it in least squares.
    """
    rows: List[List[float]] = []
    for x_i, y_i in module_positions:
        rows.append([1.0, 0.0, -y_i])
        rows.append([0.0, 1.0, x_i])
    return np.linalg.pinv(np.asarray(rows, dtype=float))


def _body_twist_from_wheel_deltas(
    wheel_deltas: Sequence[Tuple[float, float]],
    odom_pinv: np.ndarray,
) -> Tuple[float, float, float]:
    """Recover body-frame (δx, δy, δψ) from per-module (dx, dy) displacements via least squares."""
    b = np.empty(2 * len(wheel_deltas), dtype=float)
    for i, (dx, dy) in enumerate(wheel_deltas):
        b[2 * i] = dx
        b[2 * i + 1] = dy
    dx_b, dy_b, dpsi = odom_pinv @ b
    return float(dx_b), float(dy_b), float(dpsi)
