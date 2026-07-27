from feathersdk.utils import Path, Version, set_root_feather_path
from feathersdk.robot.robot import FeatherRobotConfig
from feathersdk.configs import export_config
from feathersdk.robot.services import DataMonitorServiceConfig
from feathersdk.logging import LoggingConfig, DISABLE_TAGS, ERROR, DEBUG
from feathersdk.utils.math import GB
from feathersdk.robot.actuator_systems import Robstride7MArmSystemConfig, Robstride7MArmConfig
from feathersdk.robot.actuators.robstride import RobstrideMotorConfig, RobstrideVersion, RobstrideCalibrationConfig
from feathersdk.utils import NumericRange, deg2rad
from feathersdk.robot.actuators import SafeStopPolicy
from feathersdk.robot.actuator_systems import ThreeWheelSwerveSystemConfig, SafeStopPolicy
from feathersdk.robot.actuators.robstride import RobstrideVersion, RobstrideMotorConfig
from feathersdk.robot.actuators.robstride.calibrate import RobstrideCalibrationConfig
from feathersdk.utils.feathertypes import Literal
from feathersdk.utils import NumericRange, pi, tau
from feathersdk.robot.actuators.robstride.calibrate import RobstrideCalibrationConfig
from feathersdk.robot.actuator_systems import RobstrideNeckSystemConfig
from feathersdk.robot.actuators.robstride import RobstrideVersion, RobstrideMotorConfig
from feathersdk.robot.actuators import SafeStopPolicy
from feathersdk.robot.actuator_systems import EZMotionTorsoSystemConfig
from feathersdk.robot.actuators.ezmotion import EZMotionMotorConfig, EC_PER_ROT
from feathersdk.comms.comms_manager import CommsManagerConfig


torso_system_config = EZMotionTorsoSystemConfig(
    lift_motor=EZMotionMotorConfig(
        name="lift_motor", 
        id=0x09, 
        requires_calibration=True,
        target_velocity=EC_PER_ROT * 6,
        target_acceleration=EC_PER_ROT * 50,
        target_deceleration=EC_PER_ROT * 12,
    ),
    max_height_mm=600,
    min_height_mm=50,
    direction=-1,
)


neck_system_config = RobstrideNeckSystemConfig(
    safe_stop_policy=SafeStopPolicy.CANNOT_ENTER_SAFE_STOP,
    pitch_motor=RobstrideMotorConfig(
        id=0x30,
        name="neck_pitch",
        requires_calibration=True,
        version=RobstrideVersion.RS05,
        direction=1,
        max_angle_dx=0.1,
        max_torque=5.5,
        max_velocity=10.47,
        max_acceleration=5.0,
        angle_range=NumericRange(-2.20, 0.10),
        calibration_config=RobstrideCalibrationConfig(
            speed=0.4,
            torque_threshold=5.0,
            fast_find_speed_mult=2.0,
        ),
        calibration_timeout=20.0,
        compliance_mode_torque_threshold=1.5,
        compliance_mode_update_dx=0.001,
        compliance_mode_max_velocity=1.0,
        compliance_mode_max_acceleration=10.0,
        message_send_attempts=2,
    ),
    yaw_motor=RobstrideMotorConfig(
        id=0x31,
        name="neck_yaw",
        requires_calibration=True,
        version=RobstrideVersion.RS05,
        direction=1,
        max_angle_dx=0.1,
        max_torque=5.5,
        max_velocity=10.47,
        max_acceleration=5.0,
        angle_range=NumericRange(-1.66, 1.66),
        calibration_config=RobstrideCalibrationConfig(
            speed=0.4,
            torque_threshold=5.0,
            fast_find_speed_mult=2.0,
        ),
        calibration_timeout=40.0,
        compliance_mode_torque_threshold=1.5,
        compliance_mode_update_dx=0.001,
        compliance_mode_max_velocity=1.0,
        compliance_mode_max_acceleration=10.0,
        message_send_attempts=2,
    ),
)


def _base_motor_config(id: int, name: str, direction: Literal[1, -1], is_turning: bool) -> RobstrideMotorConfig:
    return RobstrideMotorConfig(
        id=id,
        name=name,
        requires_calibration=is_turning,
        version=RobstrideVersion.RS02 if is_turning else RobstrideVersion.RS01,
        direction=direction,
        max_angle_dx=0.1,
        max_torque=5.5,
        max_velocity=10.47,
        max_acceleration=10.0,
        angle_range=NumericRange(-1.920, 1.920) if is_turning else NumericRange(-tau, tau),
        calibration_config=RobstrideCalibrationConfig(
            speed=0.5,
            torque_threshold=4.5,
            fast_find_speed_mult=2.0,
        ),
        calibration_timeout=40.0,
        compliance_mode_torque_threshold=1.5,
        compliance_mode_update_dx=0.001,
        compliance_mode_max_velocity=1.0,
        compliance_mode_max_acceleration=10.0,
        message_send_attempts=2,
    )


navigation_system_config = ThreeWheelSwerveSystemConfig(
    safe_stop_policy=SafeStopPolicy.CANNOT_ENTER_SAFE_STOP,
    operating_frequency=100.0,
    turning_center_motor=_base_motor_config(0x70, "turning_center", -1, True),
    turning_right_motor=_base_motor_config(0x71, "turning_right", -1, True),
    turning_left_motor=_base_motor_config(0x72, "turning_left", -1, True),
    drive_center_motor=_base_motor_config(0x73, "drive_center", -1, False),
    drive_right_motor=_base_motor_config(0x74, "drive_right", 1, False),
    drive_left_motor=_base_motor_config(0x75, "drive_left", -1, False),
    rotation_tolerance=0.001,
    rotate_in_place_angles={"turning_center": -pi / 2, "turning_right": -pi / 4, "turning_left": pi / 4},
    rotate_in_place_directions={"drive_center": -1, "drive_right": 1, "drive_left": -1},
)


def _arm_motor_config(
    id: int, name: str, version: RobstrideVersion, homing_pos: float, angle_range: NumericRange, comp_torque: float
) -> RobstrideMotorConfig:
    return RobstrideMotorConfig(
        id=id,
        name=name,
        requires_calibration=True,
        version=version,
        direction=1,
        max_angle_dx=0.7,
        max_torque={RobstrideVersion.RS04: 40.0, RobstrideVersion.RS03: 20.0, RobstrideVersion.RS02: 6.0}[version],
        max_velocity=4.71,
        max_acceleration=10.0,
        angle_range=angle_range,
        calibration_config=RobstrideCalibrationConfig(
            speed=0.4,
            torque_threshold=1.0,
            fast_find_speed_mult=2.0,
        ),
        calibration_timeout=20.0,
        compliance_mode_torque_threshold=comp_torque,
        compliance_mode_update_dx=0.001,
        compliance_mode_max_velocity=2.0,
        compliance_mode_max_acceleration=10.0,
        message_send_attempts=2,
    )


arms_system_config = Robstride7MArmSystemConfig(
    right_arm=Robstride7MArmConfig(
        module_name="left_arm",
        safe_stop_policy=SafeStopPolicy.COMPLIANCE_MODE,
        operating_frequency=300.0,
        shoulder_pitch_motor=_arm_motor_config(
            id=0x10, 
            name="shoulder_pitch_left", 
            version=RobstrideVersion.RS04, 
            homing_pos=0.0, 
            angle_range=NumericRange(deg2rad(-150), deg2rad(150)), 
            comp_torque=10.0,
        ),
        shoulder_roll_motor=_arm_motor_config(
            id=0x11, 
            name="shoulder_roll_left", 
            version=RobstrideVersion.RS04, 
            homing_pos=deg2rad(-90), 
            angle_range=NumericRange(deg2rad(-198), deg2rad(17)), 
            comp_torque=10.0,
        ),
        shoulder_yaw_motor=_arm_motor_config(
            id=0x12, 
            name="shoulder_yaw_left", 
            version=RobstrideVersion.RS03, 
            homing_pos=0.0, 
            angle_range=NumericRange(deg2rad(-127), deg2rad(127)), 
            comp_torque=2.0,
        ),
        elbow_motor=_arm_motor_config(
            id=0x13, 
            name="elbow_left", 
            version=RobstrideVersion.RS03, 
            homing_pos=deg2rad(-50), 
            angle_range=NumericRange(deg2rad(-55), deg2rad(155)), 
            comp_torque=5.0,
        ),
        wrist_yaw_motor=_arm_motor_config(
            id=0x14, 
            name="wrist_yaw_left", 
            version=RobstrideVersion.RS02, 
            homing_pos=0.0, 
            angle_range=NumericRange(deg2rad(-160), deg2rad(160)), 
            comp_torque=2.0,
        ),
        wrist_pitch_motor=_arm_motor_config(
            id=0x15, 
            name="wrist_pitch_left", 
            version=RobstrideVersion.RS02, 
            homing_pos=0.0, 
            angle_range=NumericRange(deg2rad(-105), deg2rad(105)), 
            comp_torque=2.0,
        ),
        wrist_roll_motor=_arm_motor_config(
            id=0x16, 
            name="wrist_roll_left", 
            version=RobstrideVersion.RS02, 
            homing_pos=0.0, 
            angle_range=NumericRange(deg2rad(-102), deg2rad(102)), 
            comp_torque=1.5,
        ),
    ),
    left_arm=Robstride7MArmConfig(
        module_name="left_arm",
        safe_stop_policy=SafeStopPolicy.COMPLIANCE_MODE,
        operating_frequency=300.0,
        shoulder_pitch_motor=_arm_motor_config(
            id=0x20, 
            name="shoulder_pitch_right", 
            version=RobstrideVersion.RS04, 
            homing_pos=0.0, 
            angle_range=NumericRange(deg2rad(-150), deg2rad(150)), 
            comp_torque=10.0,
        ),
        shoulder_roll_motor=_arm_motor_config(
            id=0x21, 
            name="shoulder_roll_right", 
            version=RobstrideVersion.RS04, 
            homing_pos=deg2rad(90), 
            angle_range=NumericRange(deg2rad(-17), deg2rad(198)), 
            comp_torque=10.0,
        ),
        shoulder_yaw_motor=_arm_motor_config(
            id=0x22, 
            name="shoulder_yaw_right", 
            version=RobstrideVersion.RS03, 
            homing_pos=0.0, 
            angle_range=NumericRange(deg2rad(-127), deg2rad(127)), 
            comp_torque=2.0,
        ),
        elbow_motor=_arm_motor_config(
            id=0x23,
            name="elbow_right", 
            version=RobstrideVersion.RS03, 
            homing_pos=deg2rad(50), 
            angle_range=NumericRange(deg2rad(-155), deg2rad(55)), 
            comp_torque=5.0,
        ),
        wrist_yaw_motor=_arm_motor_config(
            id=0x24, 
            name="wrist_yaw_right", 
            version=RobstrideVersion.RS02, 
            homing_pos=0.0, 
            angle_range=NumericRange(deg2rad(-160), deg2rad(160)), 
            comp_torque=2.0,
        ),
        wrist_pitch_motor=_arm_motor_config(
            id=0x25, 
            name="wrist_pitch_right", 
            version=RobstrideVersion.RS02, 
            homing_pos=0.0, 
            angle_range=NumericRange(deg2rad(-105), deg2rad(105)), 
            comp_torque=2.0,
        ),
        wrist_roll_motor=_arm_motor_config(
            id=0x26, 
            name="wrist_roll_right", 
            version=RobstrideVersion.RS02, 
            homing_pos=0.0, 
            angle_range=NumericRange(deg2rad(-102), deg2rad(102)), 
            comp_torque=1.5,
        ),
    ),
)


logging_config = LoggingConfig(
    file_level=ERROR,
    console_level=ERROR,
    debug_tags=DISABLE_TAGS,
    max_rate=1000.0,
    leniency=10.0,
    disable_file_logging=False,
    disable_console_logging=False,
    log_parent_dir="/feathersys/logs",
    console_out="stdout",
    custom_levels={},
    overload_log_cooldown=4.0,
    logging_file_size_check_every=30.0,
    max_log_file_size=1 * GB,
    log_message_multiline=True,
    logging_buffer_size=10_000,
    logging_buffer_flush_interval=1.0,
    max_log_directory_size=100 * GB,
    log_init_info=False,
)


data_monitor_service_config = DataMonitorServiceConfig(
    can_message_monitor_enabled=True,
    can_message_monitor_buffer_size=100_000,
    can_message_monitor_flush_interval=5.0,
)


comms_manager_config = CommsManagerConfig(
    max_can_rate=3500.0,
    can_leniency=30.0,
    result_operating_frequency=200.0,
    await_thread_start_timeout=1.0,
    processing_toggle_timeout=2.0,
    DANGEROUS_disable_overload_checks=True,  # Set this here since most tests don't care. We can override in tests as needed
)


FEATHER_VERSION = Version("0.4.0")
"""The version of the Feather system. Should not be changed unless you've modified the physical system hardware!"""

set_root_feather_path(Path("/feathersys"))
"""The main directory to use for the system. Best to leave this as `/feathersys` unless you know what you're doing."""


robot_config = FeatherRobotConfig(
    version=FEATHER_VERSION,
    set_atexit_handler=True,
    set_signal_handlers=True,
    enable_cans_during_find=False,
    logging_config=logging_config,
    comms_manager_config=comms_manager_config,
    data_monitor_service_config=data_monitor_service_config,
    battery_service_config=None,
    neck_system_config=neck_system_config,
    torso_system_config=None,
    navigation_system_config=navigation_system_config,
    arms_system_config=arms_system_config,
)

# Export the final config here for use in the robot
export_config(robot_config)
