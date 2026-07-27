from feathersdk.robot.actuators.realhand import RealHand, RealHandConfig
from feathersdk.robot.actuator_systems import ActuatorSystemConfig, ActuatorSystem
from feathersdk.configs import PyDField
from feathersdk.utils.feathertypes import TypeVar, Generic, Optional


class ManipulationSystemConfig(ActuatorSystemConfig):
    """Configuration for the manipulation system."""
    module_name: str = PyDField(default="manipulation_system")
    """The name of the actuator system."""


TManipulationSystemConfig = TypeVar("TManipulationSystemConfig", bound=ManipulationSystemConfig)
"""Type variable for the manipulation system configuration."""


class ManipulationSystem(ActuatorSystem[TManipulationSystemConfig], Generic[TManipulationSystemConfig]):
    """A manipulation system."""


class RealHandManipulationSystemConfig(ManipulationSystemConfig):
    """Configuration for a RealHand manipulation system."""
    left_hand: RealHandConfig
    """The configuration for the left hand."""
    right_hand: RealHandConfig
    """The configuration for the right hand."""
    actuators_share_same_endpoint: bool = PyDField(default=False)
    """Whether the actuators share the same endpoint."""


class RealHandManipulationSystem(ManipulationSystem[RealHandManipulationSystemConfig]):
    """Platform for controlling RealHand hands"""

    left_hand: RealHand
    """The left hand."""
    right_hand: RealHand
    """The right hand."""

    def __init__(self, config: RealHandManipulationSystemConfig):
        super().__init__(config)
        self.left_hand = RealHand(self.config.left_hand, self)
        self.right_hand = RealHand(self.config.right_hand, self)
    
    def _initialize(self, allow_load: Optional[bool] = None):
        """System is always initialized"""
        pass
    
    def recalibrate(self, allow_load: Optional[bool] = None):
        """System is always calibrated"""
        pass
    
    def _abort_impl(self):
        """Nothing really to do here"""
        pass
