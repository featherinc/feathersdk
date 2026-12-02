from feathersdk.robot.actuator_systems import RealHandManipulationSystemConfig, I2RTGripperManipulationSystemConfig
from feathersdk.robot.actuators.realhand import RealHandConfig, RealHandOnAbortAction, RealHandVersion
from feathersdk.robot.actuators import I2RTGripperConfig


realhand_manipulation_system_config = RealHandManipulationSystemConfig(
    right_hand=RealHandConfig(
        id=0x27, name="right_hand", version=RealHandVersion.O6, on_abort_action=RealHandOnAbortAction.FREEZE,
    ),
    left_hand=RealHandConfig(
        id=0x28, name="left_hand", version=RealHandVersion.O6, on_abort_action=RealHandOnAbortAction.FREEZE,
    ),
)

# Each gripper is on its arm's CAN bus, so it reuses the bus found for that arm's wrist instead of searching.
# The motors must be set to id 0x0A / 0x0B with MASTER_ID = id + DAMIAO_MASTER_ID_OFFSET, e.g. `feathercli set-motor-id 0x07 0x0A`.
gripper_manipulation_system_config = I2RTGripperManipulationSystemConfig(
    left_gripper=I2RTGripperConfig(
        id=0x0B,
        name="left_gripper",
        shares_endpoint_with="wrist_roll_left",
        max_grip_force=50.0,  # Newtons at the jaws. Commands asking for more are rejected.
    ),
    right_gripper=I2RTGripperConfig(
        id=0x0A,
        name="right_gripper",
        shares_endpoint_with="wrist_roll_right",
        max_grip_force=50.0,  # Newtons at the jaws. Commands asking for more are rejected.
    ),
)

# For RealHands, use `manipulation_system_config = realhand_manipulation_system_config` instead.
manipulation_system_config = gripper_manipulation_system_config