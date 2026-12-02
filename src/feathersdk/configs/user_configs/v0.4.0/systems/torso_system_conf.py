from feathersdk.robot.actuator_systems import LinearEZMotionTorsoSystemConfig
from feathersdk.robot.actuators.ezmotion import EZMotionMotorConfig, EC_PER_ROT


torso_system_config = LinearEZMotionTorsoSystemConfig(
    lift_motor=EZMotionMotorConfig(
        name="lift_motor", 
        id=0x09, 
        requires_calibration=True,
        load_calibration=False,
        target_velocity=EC_PER_ROT * 6,
        target_acceleration=EC_PER_ROT * 50,
        target_deceleration=EC_PER_ROT * 12,
        shares_endpoint_with=["neck_yaw", "turning_center"],
        brake_enable=False,  # This lift motor has no integrated brake
    ),
    max_height_mm=600,
    min_height_mm=50,
    direction=-1,
    shutdown_on_target_reached=False,  # Stay energized at a target; nothing else holds the load
)
