from feathersdk.robot.actuator_systems import RealHandManipulationSystemConfig
from feathersdk.robot.actuators.realhand import RealHandConfig, RealHandOnAbortAction, RealHandVersion


manipulation_system_config = RealHandManipulationSystemConfig(
    right_hand=RealHandConfig(
        id=0x27, name="right_hand", version=RealHandVersion.O6, on_abort_action=RealHandOnAbortAction.FREEZE,
    ),
    left_hand=RealHandConfig(
        id=0x28, name="left_hand", version=RealHandVersion.O6, on_abort_action=RealHandOnAbortAction.FREEZE,
    ),
)
