"""Full virtual robot test combining neck, swerve, and arms systems."""
from feathersdk.robot.actuators.robstride import RobstrideVersion, RobstrideMotor
from feathersdk.robot.actuators.robstride.robstride_motor import RobstrideMotorConfig
from feathersdk.robot.actuators.robstride.calibrate import RobstrideCalibrationConfig
from feathersdk.robot.actuator_systems.neck_system import RobstrideNeckSystemConfig
from feathersdk.robot.actuator_systems.three_wheel_swerve_system import ThreeWheelSwerveSystemConfig
from feathersdk.robot.actuator_systems.arms_system import Robstride7MArmSystemConfig, Robstride7MArmConfig
from feathersdk.comms import get_comms_manager
from ..conftest import remove_all_vcan_interfaces, spawn_new_vcans
from .actuator_systems.virtual_actuator_system import VirtualActuatorSystem
from feathersdk.utils import pi, NumericRange, deg2rad, currtime, timediff
from feathersdk.robot.actuators import SafeStopPolicy
from feathersdk.utils.feathertypes import Optional, cast
from .actuator_systems.virtual_actuator_system import FullRobotTestSystemConfig, FullRobotTestSystem
import time


_VIRTUAL_SYSTEM: Optional[VirtualActuatorSystem] = None

# Angle ranges
_NECK_RANGE = NumericRange(-pi / 4, pi / 4)
_TURNING_RANGE = NumericRange(-pi, pi)
_DRIVE_RANGE = NumericRange(-pi, pi)
_ARM_CAL = RobstrideCalibrationConfig(speed=0.4, torque_threshold=1.0, fast_find_speed_mult=2.0)
_ARM_MAX_TORQUE = {RobstrideVersion.RS04: 40.0, RobstrideVersion.RS03: 20.0, RobstrideVersion.RS02: 6.0}


# --- Motor config helpers ---

def _rs01_motor(motor_id: int, name: str, endpoint: str, angle_range: NumericRange,
                requires_calibration: bool, max_velocity: float) -> RobstrideMotorConfig:
    return RobstrideMotorConfig._test_default(
        id=motor_id, name=name, version=RobstrideVersion.RS01, endpoint=endpoint,
        requires_calibration=requires_calibration, max_velocity=max_velocity,
        max_torque=10.0, max_acceleration=5.0, angle_range=angle_range, homing_pos=0.0,
        compliance_mode_torque_threshold=5.0, compliance_mode_max_velocity=2.0,
        calibration_config=RobstrideCalibrationConfig._test_default(), calibration_timeout=30.0,
    )


def _arm_motor(motor_id: int, name: str, endpoint: str, version: RobstrideVersion,
               homing_pos: float, angle_range: NumericRange) -> RobstrideMotorConfig:
    return RobstrideMotorConfig._test_default(
        id=motor_id, name=name, endpoint=endpoint, version=version,
        requires_calibration=False, direction=1, max_angle_dx=0.7,
        max_torque=_ARM_MAX_TORQUE[version], max_velocity=4.71, max_acceleration=10.0,
        homing_pos=homing_pos, angle_range=angle_range, calibration_config=_ARM_CAL,
        calibration_timeout=20.0, compliance_mode_torque_threshold=5.0,
        compliance_mode_update_dx=0.001, compliance_mode_max_velocity=2.0,
        compliance_mode_max_acceleration=10.0,
    )


# --- Setup / teardown ---

def setup_module() -> None:
    global _VIRTUAL_SYSTEM
    if _VIRTUAL_SYSTEM is not None:
        raise ValueError("Virtual setup already created. Close the previous setup first.")

    remove_all_vcan_interfaces()
    vcan_iface, *_ = spawn_new_vcans(3)  # Spawn some extra interfaces for testing _find_actuators

    # Neck: IDs 1-2
    neck_config = RobstrideNeckSystemConfig._test_default(
        pitch_motor=_rs01_motor(1, "pitch", vcan_iface, _NECK_RANGE, requires_calibration=False, max_velocity=2.0),
        yaw_motor=_rs01_motor(2, "yaw", vcan_iface, _NECK_RANGE, requires_calibration=False, max_velocity=2.0),
    )

    # Swerve: turning IDs 3-5, drive IDs 6-8 (avoid conflict with neck IDs 1-2)
    swerve_config = ThreeWheelSwerveSystemConfig._test_default(
        turning_center_motor=_rs01_motor(3, "turning_center", vcan_iface, _TURNING_RANGE, requires_calibration=False, max_velocity=2.0),
        turning_right_motor=_rs01_motor(4, "turning_right", vcan_iface, _TURNING_RANGE, requires_calibration=False, max_velocity=2.0),
        turning_left_motor=_rs01_motor(5, "turning_left", vcan_iface, _TURNING_RANGE, requires_calibration=False, max_velocity=2.0),
        drive_center_motor=_rs01_motor(6, "drive_center", vcan_iface, _DRIVE_RANGE, requires_calibration=False, max_velocity=20.0),
        drive_right_motor=_rs01_motor(7, "drive_right", vcan_iface, _DRIVE_RANGE, requires_calibration=False, max_velocity=20.0),
        drive_left_motor=_rs01_motor(8, "drive_left", vcan_iface, _DRIVE_RANGE, requires_calibration=False, max_velocity=20.0),
    )

    # Arms: left IDs 0x10-0x16, right IDs 0x20-0x26
    arms_config = Robstride7MArmSystemConfig(
        left_arm=Robstride7MArmConfig(
            module_name="left_arm",
            safe_stop_policy=SafeStopPolicy.COMPLIANCE_MODE,
            shoulder_pitch_motor=_arm_motor(0x10, "shoulder_pitch_left", vcan_iface, RobstrideVersion.RS04, 0.0, NumericRange(deg2rad(-150), deg2rad(150))),
            shoulder_roll_motor=_arm_motor(0x11, "shoulder_roll_left", vcan_iface, RobstrideVersion.RS04, deg2rad(-90), NumericRange(deg2rad(-198), deg2rad(17))),
            shoulder_yaw_motor=_arm_motor(0x12, "shoulder_yaw_left", vcan_iface, RobstrideVersion.RS03, 0.0, NumericRange(deg2rad(-127), deg2rad(127))),
            elbow_motor=_arm_motor(0x13, "elbow_left", vcan_iface, RobstrideVersion.RS03, deg2rad(-50), NumericRange(deg2rad(-55), deg2rad(155))),
            wrist_yaw_motor=_arm_motor(0x14, "wrist_yaw_left", vcan_iface, RobstrideVersion.RS02, 0.0, NumericRange(deg2rad(-160), deg2rad(160))),
            wrist_pitch_motor=_arm_motor(0x15, "wrist_pitch_left", vcan_iface, RobstrideVersion.RS02, 0.0, NumericRange(deg2rad(-105), deg2rad(105))),
            wrist_roll_motor=_arm_motor(0x16, "wrist_roll_left", vcan_iface, RobstrideVersion.RS02, 0.0, NumericRange(deg2rad(-102), deg2rad(102))),
        ),
        right_arm=Robstride7MArmConfig(
            module_name="right_arm",
            safe_stop_policy=SafeStopPolicy.COMPLIANCE_MODE,
            shoulder_pitch_motor=_arm_motor(0x20, "shoulder_pitch_right", vcan_iface, RobstrideVersion.RS04, 0.0, NumericRange(deg2rad(-150), deg2rad(150))),
            shoulder_roll_motor=_arm_motor(0x21, "shoulder_roll_right", vcan_iface, RobstrideVersion.RS04, deg2rad(90), NumericRange(deg2rad(-17), deg2rad(198))),
            shoulder_yaw_motor=_arm_motor(0x22, "shoulder_yaw_right", vcan_iface, RobstrideVersion.RS03, 0.0, NumericRange(deg2rad(-127), deg2rad(127))),
            elbow_motor=_arm_motor(0x23, "elbow_right", vcan_iface, RobstrideVersion.RS03, deg2rad(50), NumericRange(deg2rad(-155), deg2rad(55))),
            wrist_yaw_motor=_arm_motor(0x24, "wrist_yaw_right", vcan_iface, RobstrideVersion.RS02, 0.0, NumericRange(deg2rad(-160), deg2rad(160))),
            wrist_pitch_motor=_arm_motor(0x25, "wrist_pitch_right", vcan_iface, RobstrideVersion.RS02, 0.0, NumericRange(deg2rad(-105), deg2rad(105))),
            wrist_roll_motor=_arm_motor(0x26, "wrist_roll_right", vcan_iface, RobstrideVersion.RS02, 0.0, NumericRange(deg2rad(-102), deg2rad(102))),
        ),
    )

    full_config = FullRobotTestSystemConfig(
        neck_config=neck_config,
        swerve_config=swerve_config,
        arms_config=arms_config,
    )

    full_system = FullRobotTestSystem(full_config)
    _VIRTUAL_SYSTEM = VirtualActuatorSystem(full_system, start_time_stepping=True, use_data_monitor=True)


def teardown_module() -> None:
    _VIRTUAL_SYSTEM.close()
    get_comms_manager().reset()
    remove_all_vcan_interfaces()


def test_full_message_speed() -> None:
    """Test the speed of the full robot system."""
    full_system = _VIRTUAL_SYSTEM.system
    comms_manager = get_comms_manager()

    n_seconds = 5.0
    max_rate = 500.0
    expected_rate = 150.0

    motors = cast(dict[str, RobstrideMotor], full_system.actuators_by_name)
    can_to_motors = {ep: [m for m in motors.values() if m.config.endpoint == ep] for ep in comms_manager._name_to_ep}
    last_sent_times = {ep: 0 for ep in can_to_motors}

    for ep, motors in can_to_motors.items():
        for m in motors:
            m.disable(block=True)

    def _reset_can_loads():
        for l in comms_manager._msg_loads.values():
            l.reset()

    def _send_motor_msg():
        _reset_can_loads()

        for ep, motors in can_to_motors.items():
            for m in motors:
                #m.write_param(m.PARAM_SET.limit_spd, 1.0, block=False)
                m.operation_command(torque=1, velocity=1, angle=1, kp=1, kd=1, force=True)
                last_sent_times[ep] = currtime()
    
    def _run_test(seconds: float):
        start_time = currtime()
        n_updates = 0
        rate_limited = False
        
        while timediff(start_time) < (seconds - 0.1):
            if n_updates / timediff(start_time) > max_rate:
                rate_limited = True
                time.sleep(1.0 / max_rate)
            _send_motor_msg()
            n_updates += 1
        
        return n_updates / timediff(start_time), rate_limited
    
    _run_test(1.0)  # Warmup
    rate, rate_limited = _run_test(n_seconds)
    print(f"\nFull system send+recv rate: {rate}, rate limited: {rate_limited}")
    assert rate > expected_rate, f"Full system send+recv rate {rate} is less than expected {expected_rate}"
