from feathersdk.utils import PyDFrozenBaseModel, Abortable
from feathersdk.utils.feathertypes import *
from feathersdk.configs import Configurable, PyDField

if TYPE_CHECKING:
    from feathersdk.robot.services.battery_service import PowerEvent
    from feathersdk.robot.robot import FeatherRobot


class RobotModuleConfig(PyDFrozenBaseModel):
    """Base config for all robot modules."""
    module_name: str = PyDField(json_schema_extra={"testing_default": "test_module"})
    """The name of the module."""


TRobotModuleConfig = TypeVar("TRobotModuleConfig", bound=RobotModuleConfig)


class RobotModule(Configurable[TRobotModuleConfig], Abortable, Generic[TRobotModuleConfig]):
    """Base class for all robot modules."""

    robot: Optional['FeatherRobot'] = None
    """The robot instance, set by FeatherRobot during initialization."""

    def __init__(self, config: TRobotModuleConfig):
        Abortable.__init__(self)

    def on_power_event(self, event: 'PowerEvent'):
        """Function that is run when the power event occurs."""
        pass

