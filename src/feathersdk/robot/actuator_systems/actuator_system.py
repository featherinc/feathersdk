from feathersdk.utils.feathertypes import (
    TYPE_CHECKING, TypeVar, Generic, Optional, cached_property, Dict, abstractmethod, cast
)
from feathersdk.utils import FeatherThread
from feathersdk.robot.actuators import TActuator, Actuator
from feathersdk.robot.robot_module import RobotModule, RobotModuleConfig
from feathersdk.configs import PyDField
from feathersdk.utils import try_log_exc


if TYPE_CHECKING:
    from feathersdk.robot.robot import FeatherRobot


class ActuatorSystemConfig(RobotModuleConfig):
    """Base configuration for an actuator system."""
    module_name: str = PyDField(json_schema_extra={"testing_default": "test_system"})
    """The name of the actuator system."""
    operating_frequency: float = 30
    """The operating frequency of the actuator system."""
    actuators_share_same_endpoint: bool = PyDField(default=True)
    """Whether all actuators in the system share the same endpoint."""


TActuatorSystemConfig = TypeVar("TActuatorSystemConfig", bound=ActuatorSystemConfig, covariant=True)


class ActuatorSystem(RobotModule[TActuatorSystemConfig], Generic[TActuatorSystemConfig, TActuator]):
    """A collection of actuators, and the logic to manage them, that organize to perform a similar function.
    
    This is a base class that should be subclasses by all actuator systems.
    """
    is_initialized: bool = False
    """Whether the actuator system has been initialized."""

    def __init__(self, config: TActuatorSystemConfig, robot: 'FeatherRobot'):
        super().__init__(config, robot)
        self._thread: Optional[FeatherThread[None]] = None

    @cached_property
    def actuators_by_name(self) -> Dict[str, TActuator]:
        """Dictionary mapping actuator name to actuator in this system."""
        ret = {v.name: v for v in self.__dict__.values() if isinstance(v, Actuator)}
        for elem in self.__dict__.values():
            if isinstance(elem, ActuatorSystem) and elem != self:
                ret.update(elem.actuators_by_name)
            elif isinstance(elem, (list, tuple)) and all(isinstance(e, Actuator) for e in elem):
                ret.update({e.name: e for e in elem})
            elif isinstance(elem, dict) and all(isinstance(e, Actuator) for e in elem.values()):
                ret.update({e.name: e for e in elem.values()})
        return cast(Dict[str, TActuator], ret)
    
    @abstractmethod
    def _initialize(self, load_calibration: Optional[bool] = None) -> None:
        """Initialize the actuator system. Called after all actuators have been created and added to the manager.
        
        Args:
            load_calibration: If True, load calibration state from file instead of recalibrating. None uses each 
                actuator's ``config.load_calibration``.
        """
        ...
    
    @abstractmethod
    def recalibrate(self, load_calibration: Optional[bool] = None) -> None:
        """Recalibrate the actuators in the system.
        
        Args:
            load_calibration: If True, load calibration state from file instead of recalibrating. None uses each 
                actuator's ``config.load_calibration``.
        """
        ...
    
    def _thread_step(self) -> None:
        """Thread step function for the actuator system."""
        pass
    
    def _start_thread(self) -> None:
        """Start the background handler thread for the actuator system."""
        if self._thread is not None:
            raise RuntimeError(f"Thread already started for actuator system {self.config.module_name}")
        self._thread = FeatherThread(
            step_target=self._thread_step, 
            name=f"{self.config.module_name}_thread", 
            operating_frequency=self.config.operating_frequency,
            sleep_between_steps=True,
        ).start()

    def _abort_impl(self) -> None:
        """Stop the background handler thread if it was started."""
        if self._thread is not None:
            with try_log_exc(f"Failed to terminate thread for {self.config.module_name}"):
                self._thread.terminate(block=True, timeout=0.3)
            self._thread = None
