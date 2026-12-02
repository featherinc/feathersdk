from .actuator import Actuator, ActuatorConfig
from .telemetry import TTelemetryParameters
from feathersdk.utils.feathertypes import Generic, TypeVar


class MotorConfig(ActuatorConfig):
    """Configuration for all motors."""


TMotorConfig = TypeVar("TMotorConfig", bound=MotorConfig)
"""The type of the motor configuration."""


class Motor(Actuator[TMotorConfig, TTelemetryParameters], Generic[TMotorConfig, TTelemetryParameters]):
    """Base class for all motors."""
