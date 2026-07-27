from feathersdk.utils.feathertypes import TYPE_CHECKING, TypeVar, Optional, Generic
from feathersdk.robot.actuators.actuator import Actuator, ActuatorConfig
from feathersdk.utils import make_exception_pickleable
from feathersdk.telemetry import TTelemParamSet, TelemetryManager, TTelemParam, TTelemVal


if TYPE_CHECKING:
    from feathersdk.robot.actuator_systems.actuator_system import ActuatorSystem


class MotorConfig(ActuatorConfig):
    """Base configs for all motors. Should be subclassed by specific motor configs if needed."""


TMotorConfig = TypeVar("TMotorConfig", bound=MotorConfig)


class Motor(Actuator[TMotorConfig], Generic[TMotorConfig, TTelemParamSet, TTelemParam, TTelemVal]):
    """Base class for all motors.
    
    Initializes the telemetry manager and parameter set.
    """
    telemetry: TelemetryManager[TTelemParamSet, TTelemParam, TTelemVal]
    """The telemetry manager for the motor."""

    PARAM_SET: Optional[TTelemParamSet] = None
    """The parameter set for the motor. Should be overridden by subclasses."""
    
    def __init__(self, config: TMotorConfig, system: Optional['ActuatorSystem']) -> None:
        super().__init__(config, system)
        assert self.PARAM_SET is not None, f"PARAM_SET must be overridden by subclass: `{self.__class__.__name__}`"
        self.telemetry = TelemetryManager(self.config.name, self.PARAM_SET)


MotorType = TypeVar("MotorType", bound=Motor[TMotorConfig, TTelemParamSet, TTelemParam, TTelemVal])
"""Type variable for motor instances, bound with generic types"""


class UnsafeCommandError(Exception):
    """Raised when attempting to execute an unsafe command."""


@make_exception_pickleable(skip_annotations=[MotorType])
class MotorDisabledError(Exception):
    """Raised when attempting to command a motor that is disabled (in Reset mode)."""
    def __init__(self, motor: MotorType):
        super().__init__(f"Motor \"{motor.config.name}\" is not enabled. Enable with `motor.enable()` first.")
