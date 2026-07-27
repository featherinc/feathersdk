"""Test the Robstride7MArmSystem with virtual actuators."""
from feathersdk.robot.actuators.sim.virtual_robstride import VirtualRobstrideState
from feathersdk.robot.actuators.robstride import RobstrideVersion
from feathersdk.robot.actuators.robstride.robstride_motor import RobstrideMotorConfig
from feathersdk.robot.actuators.robstride.calibrate import RobstrideCalibrationConfig
from feathersdk.robot.actuator_systems.arms_system import (
    Robstride7MArmSystem, Robstride7MArmSystemConfig, Robstride7MArmConfig
)
from feathersdk.comms import get_comms_manager
from ...conftest import remove_all_vcan_interfaces, spawn_new_vcans
from .virtual_actuator_system import VirtualActuatorSystem
from feathersdk.utils import NumericRange, deg2rad
from feathersdk.robot.actuators import SafeStopPolicy
from feathersdk.utils.feathertypes import Optional


_VIRTUAL_SYSTEM: Optional[VirtualActuatorSystem] = None


def _make_motor_config(
    motor_id: int, name: str, endpoint: str, version: RobstrideVersion,
    homing_pos: float, angle_range: NumericRange, calibrate: bool = True,
) -> RobstrideMotorConfig:
    return RobstrideMotorConfig._test_default(
        id=motor_id,
        name=name,
        endpoint=endpoint,
        version=version,
        requires_calibration=calibrate,
        direction=1,
        max_angle_dx=0.7,
        max_torque={RobstrideVersion.RS04: 40.0, RobstrideVersion.RS03: 20.0, RobstrideVersion.RS02: 6.0}[version],
        max_velocity=4.71,
        max_acceleration=10.0,
        homing_pos=homing_pos,
        angle_range=angle_range,
        calibration_config=RobstrideCalibrationConfig(speed=0.4, torque_threshold=1.0, fast_find_speed_mult=2.0),
        calibration_timeout=20.0,
        compliance_mode_torque_threshold=5.0,
        compliance_mode_update_dx=0.001,
        compliance_mode_max_velocity=2.0,
        compliance_mode_max_acceleration=10.0,
    )


def _make_left_arm_config(endpoint: str, calibrate: bool = True) -> Robstride7MArmConfig:
    return Robstride7MArmConfig(
        module_name="left_arm",
        safe_stop_policy=SafeStopPolicy.COMPLIANCE_MODE,
        shoulder_pitch_motor=_make_motor_config(
            0x10, "shoulder_pitch_left", endpoint, RobstrideVersion.RS04,
            0.0, NumericRange(deg2rad(-150), deg2rad(150)), calibrate=calibrate,
        ),
        shoulder_roll_motor=_make_motor_config(
            0x11, "shoulder_roll_left", endpoint, RobstrideVersion.RS04,
            deg2rad(-90), NumericRange(deg2rad(-198), deg2rad(17)), calibrate=calibrate,
        ),
        shoulder_yaw_motor=_make_motor_config(
            0x12, "shoulder_yaw_left", endpoint, RobstrideVersion.RS03,
            0.0, NumericRange(deg2rad(-127), deg2rad(127)), calibrate=calibrate,
        ),
        elbow_motor=_make_motor_config(
            0x13, "elbow_left", endpoint, RobstrideVersion.RS03,
            deg2rad(-50), NumericRange(deg2rad(-55), deg2rad(155)), calibrate=calibrate,
        ),
        wrist_yaw_motor=_make_motor_config(
            0x14, "wrist_yaw_left", endpoint, RobstrideVersion.RS02,
            0.0, NumericRange(deg2rad(-160), deg2rad(160)), calibrate=calibrate,
        ),
        wrist_pitch_motor=_make_motor_config(
            0x15, "wrist_pitch_left", endpoint, RobstrideVersion.RS02,
            0.0, NumericRange(deg2rad(-105), deg2rad(105)), calibrate=calibrate,
        ),
        wrist_roll_motor=_make_motor_config(
            0x16, "wrist_roll_left", endpoint, RobstrideVersion.RS02,
            0.0, NumericRange(deg2rad(-102), deg2rad(102)), calibrate=calibrate,
        ),
    )


def _make_right_arm_config(endpoint: str, calibrate: bool = True) -> Robstride7MArmConfig:
    return Robstride7MArmConfig(
        module_name="right_arm",
        safe_stop_policy=SafeStopPolicy.COMPLIANCE_MODE,
        shoulder_pitch_motor=_make_motor_config(
            0x20, "shoulder_pitch_right", endpoint, RobstrideVersion.RS04,
            0.0, NumericRange(deg2rad(-150), deg2rad(150)), calibrate=calibrate,
        ),
        shoulder_roll_motor=_make_motor_config(
            0x21, "shoulder_roll_right", endpoint, RobstrideVersion.RS04,
            deg2rad(90), NumericRange(deg2rad(-17), deg2rad(198)), calibrate=calibrate,
        ),
        shoulder_yaw_motor=_make_motor_config(
            0x22, "shoulder_yaw_right", endpoint, RobstrideVersion.RS03,
            0.0, NumericRange(deg2rad(-127), deg2rad(127)), calibrate=calibrate,
        ),
        elbow_motor=_make_motor_config(
            0x23, "elbow_right", endpoint, RobstrideVersion.RS03,
            deg2rad(50), NumericRange(deg2rad(-155), deg2rad(55)), calibrate=calibrate,
        ),
        wrist_yaw_motor=_make_motor_config(
            0x24, "wrist_yaw_right", endpoint, RobstrideVersion.RS02,
            0.0, NumericRange(deg2rad(-160), deg2rad(160)), calibrate=calibrate,
        ),
        wrist_pitch_motor=_make_motor_config(
            0x25, "wrist_pitch_right", endpoint, RobstrideVersion.RS02,
            0.0, NumericRange(deg2rad(-105), deg2rad(105)), calibrate=calibrate,
        ),
        wrist_roll_motor=_make_motor_config(
            0x26, "wrist_roll_right", endpoint, RobstrideVersion.RS02,
            0.0, NumericRange(deg2rad(-102), deg2rad(102)), calibrate=calibrate,
        ),
    )


def _initialize_system(calibrate: bool = True) -> VirtualActuatorSystem:
    global _VIRTUAL_SYSTEM
    if _VIRTUAL_SYSTEM is not None:
        raise ValueError("Virtual setup already created. Close the previous setup first.")

    remove_all_vcan_interfaces()
    vcan_iface = spawn_new_vcans(1)[0]

    system_config = Robstride7MArmSystemConfig(
        right_arm=_make_right_arm_config(vcan_iface, calibrate=calibrate),
        left_arm=_make_left_arm_config(vcan_iface, calibrate=calibrate),
    )
    arms_system = Robstride7MArmSystem(system_config)

    _VIRTUAL_SYSTEM = VirtualActuatorSystem(arms_system, start_time_stepping=True)
    return _VIRTUAL_SYSTEM


def setup_module() -> None:
    _initialize_system(calibrate=True)


def teardown_module() -> None:
    _VIRTUAL_SYSTEM.close()
    get_comms_manager().reset()
    remove_all_vcan_interfaces()


def test_arms_system_initialized() -> None:
    """Test that both arms are present and all 14 motors are calibrated after initialization."""
    full_state = _VIRTUAL_SYSTEM.get_full_state()

    for motor_name, (motor_state, _actuator) in full_state.items():
        assert isinstance(motor_state, VirtualRobstrideState), \
            f"Expected VirtualRobstrideState for motor {motor_name}"

    arms_system = _VIRTUAL_SYSTEM.system
    assert isinstance(arms_system, Robstride7MArmSystem)
    assert arms_system.right_arm is not None, "Right arm should be present"
    assert arms_system.left_arm is not None, "Left arm should be present"

    for arm_name, arm in [("right_arm", arms_system.right_arm), ("left_arm", arms_system.left_arm)]:
        motors = [
            arm.shoulder_pitch_motor,
            arm.shoulder_roll_motor,
            arm.shoulder_yaw_motor,
            arm.elbow_motor,
            arm.wrist_yaw_motor,
            arm.wrist_pitch_motor,
            arm.wrist_roll_motor,
        ]
        for motor in motors:
            assert motor.calibration_state.calibrated, \
                f"Motor {motor.config.name} in {arm_name} should be calibrated"
