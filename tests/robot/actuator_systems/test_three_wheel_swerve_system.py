"""Test the ThreeWheelSwerveSystem with virtual actuators."""
from feathersdk.robot.actuators.sim.virtual_robstride import VirtualRobstrideState, RPS
from feathersdk.robot.actuators.robstride import RobstrideVersion, RobstrideMotorMode
from feathersdk.robot.actuators.robstride.robstride_motor import RobstrideMotorConfig
from feathersdk.robot.actuators.robstride.calibrate import RobstrideCalibrationConfig
from feathersdk.robot.actuator_systems.three_wheel_swerve_system import ThreeWheelSwerveSystem, ThreeWheelSwerveSystemConfig
from feathersdk.comms import get_comms_manager
from ...conftest import remove_all_vcan_interfaces, spawn_new_vcans
from .virtual_actuator_system import VirtualActuatorSystem
from feathersdk.utils import pi, NumericRange
from feathersdk.utils.feathertypes import Optional


TURNING_ANGLE_RANGE = NumericRange(-pi, pi)
"""Hard stop range for the turning motors."""

DRIVE_ANGLE_RANGE = NumericRange(-pi, pi)
"""Hard stop range for the drive motors."""

_VIRTUAL_SYSTEM: Optional[VirtualActuatorSystem] = None


def _make_turning_motor_config(motor_id: int, name: str, endpoint: str, calibrate: bool = True) -> RobstrideMotorConfig:
    return RobstrideMotorConfig._test_default(
        id=motor_id,
        name=name,
        version=RobstrideVersion.RS01,
        endpoint=endpoint,
        requires_calibration=calibrate,
        max_velocity=2.0,
        max_torque=10.0,
        max_acceleration=5.0,
        compliance_mode_torque_threshold=5.0,
        compliance_mode_max_velocity=2.0,
        angle_range=TURNING_ANGLE_RANGE,
        homing_pos=0.0,
        calibration_config=RobstrideCalibrationConfig._test_default(),
        calibration_timeout=30.0,
    )


def _make_drive_motor_config(motor_id: int, name: str, endpoint: str) -> RobstrideMotorConfig:
    return RobstrideMotorConfig._test_default(
        id=motor_id,
        name=name,
        version=RobstrideVersion.RS01,
        endpoint=endpoint,
        requires_calibration=False,
        max_velocity=20.0,
        max_torque=10.0,
        max_acceleration=5.0,
        compliance_mode_torque_threshold=5.0,
        compliance_mode_max_velocity=2.0,
        angle_range=DRIVE_ANGLE_RANGE,
        homing_pos=0.0,
        calibration_config=RobstrideCalibrationConfig._test_default(),
        calibration_timeout=30.0,
    )


def _initialize_system(calibrate: bool = True) -> VirtualActuatorSystem:
    global _VIRTUAL_SYSTEM
    if _VIRTUAL_SYSTEM is not None:
        raise ValueError("Virtual setup already created. Close the previous setup first.")

    remove_all_vcan_interfaces()
    vcan_iface = spawn_new_vcans(1)[0]

    system_config = ThreeWheelSwerveSystemConfig._test_default(
        turning_center_motor=_make_turning_motor_config(1, "turning_center", vcan_iface, calibrate=calibrate),
        turning_right_motor=_make_turning_motor_config(2, "turning_right", vcan_iface, calibrate=calibrate),
        turning_left_motor=_make_turning_motor_config(3, "turning_left", vcan_iface, calibrate=calibrate),
        drive_center_motor=_make_drive_motor_config(4, "drive_center", vcan_iface),
        drive_right_motor=_make_drive_motor_config(5, "drive_right", vcan_iface),
        drive_left_motor=_make_drive_motor_config(6, "drive_left", vcan_iface),
    )
    swerve_system = ThreeWheelSwerveSystem(system_config)
    _VIRTUAL_SYSTEM = VirtualActuatorSystem(swerve_system, start_time_stepping=True)
    return _VIRTUAL_SYSTEM


def setup_module() -> None:
    _initialize_system(calibrate=True)


def teardown_module() -> None:
    _VIRTUAL_SYSTEM.close()
    get_comms_manager().reset()
    remove_all_vcan_interfaces()


def test_three_wheel_swerve_system_initialized() -> None:
    """Test that all swerve motors are enabled and turning motors are calibrated after initialization."""
    full_state = _VIRTUAL_SYSTEM.get_full_state()

    for motor_name, (motor_state, _actuator) in full_state.items():
        assert isinstance(motor_state, VirtualRobstrideState), \
            f"Expected VirtualRobstrideState for motor {motor_name}"
        assert motor_state.telemetry.get_latest_value(RPS.mode) == RobstrideMotorMode.Run, \
            f"Motor {motor_name} should be in Run mode after initialization"

    swerve_system = _VIRTUAL_SYSTEM.system
    assert isinstance(swerve_system, ThreeWheelSwerveSystem)
    assert swerve_system.is_initialized

    assert swerve_system.turning_center_motor.calibration_state.calibrated, \
        "Turning center motor should be calibrated"
    assert swerve_system.turning_right_motor.calibration_state.calibrated, \
        "Turning right motor should be calibrated"
    assert swerve_system.turning_left_motor.calibration_state.calibrated, \
        "Turning left motor should be calibrated"
