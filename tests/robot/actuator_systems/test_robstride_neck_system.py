"""Test the RobstrideNeckSystem with virtual actuators."""
import time
from feathersdk.robot.actuators.sim.virtual_robstride import VirtualRobstrideState, RPS
from feathersdk.robot.actuators.robstride import RobstrideVersion, RobstrideMotorMode
from feathersdk.robot.actuators.robstride.robstride_motor import RobstrideMotorConfig
from feathersdk.robot.actuators.robstride.calibrate import RobstrideCalibrationConfig
from feathersdk.robot.actuator_systems.neck_system import RobstrideNeckSystem, RobstrideNeckSystemConfig
from feathersdk.comms import get_comms_manager
from ...conftest import remove_all_vcan_interfaces, spawn_new_vcans
from .virtual_actuator_system import VirtualActuatorSystem
from feathersdk.utils import pi, NumericRange
from feathersdk.utils.feathertypes import Optional
from feathersdk.utils.featherthreads import FeatherThread


NECK_ANGLE_RANGE = NumericRange(-pi / 4, pi / 4)
"""Hard stop range for the neck motors. Defines virtual calibration limits."""

DEFAULT_LOC_KP = 30.0

_VIRTUAL_SYSTEM: Optional[VirtualActuatorSystem] = None


def _make_motor_config(motor_id: int, name: str, endpoint: str, calibrate: bool = True) -> RobstrideMotorConfig:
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
        angle_range=NECK_ANGLE_RANGE,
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

    system_config = RobstrideNeckSystemConfig._test_default(
        pitch_motor=_make_motor_config(1, "pitch", vcan_iface, calibrate=calibrate),
        yaw_motor=_make_motor_config(2, "yaw", vcan_iface, calibrate=calibrate),
        default_loc_kp=DEFAULT_LOC_KP,
    )
    neck_system = RobstrideNeckSystem(system_config)
    _VIRTUAL_SYSTEM = VirtualActuatorSystem(neck_system, start_time_stepping=True)
    return _VIRTUAL_SYSTEM


def setup_module() -> None:
    _initialize_system(calibrate=True)


def teardown_module() -> None:
    _VIRTUAL_SYSTEM.close()
    get_comms_manager().reset()
    remove_all_vcan_interfaces()


def test_neck_system_initialized() -> None:
    """Test that both neck motors are enabled and the system is calibrated after initialization."""
    full_state = _VIRTUAL_SYSTEM.get_full_state()

    for motor_name, (motor_state, _actuator) in full_state.items():
        assert isinstance(motor_state, VirtualRobstrideState), \
            f"Expected VirtualRobstrideState for motor {motor_name}"
        assert motor_state.telemetry.get_latest_value(RPS.mode) == RobstrideMotorMode.Run, \
            f"Motor {motor_name} should be in Run mode after initialization"

    neck_system = _VIRTUAL_SYSTEM.system
    assert isinstance(neck_system, RobstrideNeckSystem)
    assert neck_system.is_initialized
    assert neck_system.pitch_motor.calibration_state.calibrated, "Pitch motor should be calibrated"
    assert neck_system.yaw_motor.calibration_state.calibrated, "Yaw motor should be calibrated"
