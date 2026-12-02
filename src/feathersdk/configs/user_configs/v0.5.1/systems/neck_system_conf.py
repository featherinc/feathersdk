from feathersdk.robot.actuators.robstride.calibrate import RobstrideCalibrationConfig
from feathersdk.robot.actuator_systems import TwoDOFRobstrideNeckSystemConfig
from feathersdk.robot.actuators.robstride import RobVersion, RobstrideMotorConfig


neck_system_config = TwoDOFRobstrideNeckSystemConfig(
    pitch_motor=RobstrideMotorConfig(
        id=0x30,
        name="neck_pitch",
        urdf_joint_name="NpC",
        requires_calibration=True,
        version=RobVersion.RS05,
        direction=1,
        max_angle_dx=0.1,
        max_torque=5.5,
        max_velocity=10.47,
        max_acceleration=10.0,
        angle_range=(-2.20, 0.10),
        calibration_config=RobstrideCalibrationConfig(
            speed=0.4,
            torque_threshold=2.0,
            fast_find_speed_mult=2.0,
        ),
        calibration_timeout=20.0,
        loc_kp=8.0,
    ),
    yaw_motor=RobstrideMotorConfig(
        id=0x31,
        name="neck_yaw",
        urdf_joint_name="NwC",
        requires_calibration=True,
        version=RobVersion.RS05,
        direction=1,
        max_angle_dx=0.1,
        max_torque=5.5,
        max_velocity=10.47,
        max_acceleration=10.0,
        angle_range=(-1.66, 1.66),
        calibration_config=RobstrideCalibrationConfig(
            speed=0.4,
            torque_threshold=2.0,
            fast_find_speed_mult=2.0,
        ),
        calibration_timeout=40.0,
        loc_kp=8.0,
    ),
    multithreaded_calibration=True,
)
