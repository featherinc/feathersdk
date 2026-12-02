from feathersdk.utils import Abortable
from feathersdk.utils.feathertypes import TYPE_CHECKING, TypeVar, Generic, Optional
from feathersdk.configs import Configurable, PyDBaseModel, PyDField

if TYPE_CHECKING:
    from feathersdk.robot.robot import FeatherRobot


class RobotModuleConfig(PyDBaseModel):
    """Base config for all robot modules."""
    module_name: str = PyDField(json_schema_extra={"testing_default": "test_module"})
    """The name of the module."""
    requires_urdf: bool = PyDField(default=False)
    """Whether this module requires the robot URDF to be loaded."""


TRobotModuleConfig = TypeVar("TRobotModuleConfig", bound=RobotModuleConfig, covariant=True)


class RobotModule(Configurable[TRobotModuleConfig], Abortable, Generic[TRobotModuleConfig]):
    """Base class for all robot modules."""

    robot: Optional['FeatherRobot'] = None
    """The robot instance, set by FeatherRobot during initialization."""

    def __init__(self, config: TRobotModuleConfig, robot: 'FeatherRobot'):
        Abortable.__init__(self)
        self.robot = robot
