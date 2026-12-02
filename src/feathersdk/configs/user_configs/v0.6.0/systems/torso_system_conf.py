from feathersdk.robot.actuator_systems import LinearEZMotionTorsoSystemConfig
from feathersdk.robot.actuators.ezmotion import EZMotionMotorConfig, EC_PER_ROT

# Direct drive torso with 4:3 reduction
torso_system_config = LinearEZMotionTorsoSystemConfig(
    lift_motor=EZMotionMotorConfig(
        name="lift_motor", 
        id=0x09, 
        requires_calibration=True,
        target_velocity=EC_PER_ROT * 6,
        target_acceleration=EC_PER_ROT * 67,
        target_deceleration=EC_PER_ROT * 67,
        shares_endpoint_with=["neck_yaw", "turning_center"],
    ),
    max_height_mm=600,
    min_height_mm=0,
    direction=1,
    reduction_ratio=4 / 3,  # Motor rotations per lift shaft rotation
    shutdown_on_target_reached=True,  # De-energize the lift motor once a move or halt comes to a stop
    decelerate_before_slower_move=True,  # A slower move halts first and is sent once the torso has slowed to it
    torque_limit=2000,  # Per-mil of rated torque; a move or halt above this de-energizes the lift motor
)