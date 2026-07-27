from feathersdk.utils.feathertypes import *
from feathersdk.utils import try_log_exc, FeatherThread
from feathersdk.robot.actuators import *
from feathersdk.logging import warning
from feathersdk.robot.robot_module import RobotModule, RobotModuleConfig
from functools import cached_property
from feathersdk.configs import PyDField


class ActuatorSystemConfig(RobotModuleConfig):
    """Base configuration for an actuator system."""
    module_name: str = PyDField(json_schema_extra={"testing_default": "test_system"})
    """The name of the actuator system."""
    safe_stop_policy: SafeStopPolicy = SafeStopPolicy.COMPLIANCE_MODE
    """The safe stop policy to use when encountering a dangerous state."""
    operating_frequency: float = 30
    """The operating frequency of the actuator system."""
    actuators_share_same_endpoint: bool = PyDField(default=True)
    """Whether all actuators in the system share the same endpoint."""


TActuatorSystemConfig = TypeVar("TActuatorSystemConfig", bound=ActuatorSystemConfig)


class ActuatorSystem(RobotModule[TActuatorSystemConfig], Generic[TActuatorSystemConfig]):
    """A collection of actuators, and the logic to manage them, that organize to perform a similar function.
    
    This is a base class that should be subclasses by all actuator systems.
    """
    is_initialized: bool = False
    """Whether the actuator system has been initialized."""

    __disable_safe_stop: bool = False
    """If True, then this actuator system will not attempt to trigger safe stop."""
    __safe_stop_thread: Optional[FeatherThread]
    """The thread for safe stop for the actuator system."""
    __in_safe_stop: bool = False
    """Whether the actuator system is in safe stop currently."""
    __initialized_safe_stop: bool = False
    """Whether the safe stop has been initialized for all actuators in the system."""

    def __init__(self, config: TActuatorSystemConfig):
        super().__init__(config)
        self.__safe_stop_thread = None

    @cached_property
    def actuators_by_name(self) -> dict[str, Actuator[TActuatorConfig]]:
        """Dictionary mapping actuator name to actuator in this system."""
        ret = {v.name: v for v in self.__dict__.values() if isinstance(v, Actuator)}
        for asys in self.__dict__.values():
            if isinstance(asys, ActuatorSystem) and asys != self:
                ret.update(asys.actuators_by_name)
        return ret
    
    @abstractmethod
    def _initialize(self, allow_load: Optional[bool] = None) -> None:
        """Initialize the actuator system. Called after all actuators have been created and added to the manager.
        
        Args:
            allow_load: If True, allow the actuator system to load calibration state from file instead of recalibrating.
                If None, use the per-actuator config's `allow_load_calibration` value.
        """
        ...
    
    @abstractmethod
    def recalibrate(self, allow_load: Optional[bool] = None) -> None:
        """Recalibrate the actuators in the system.
        
        Args:
            allow_load: If True, allow the actuator system to load calibration state from file instead of recalibrating.
                If None, use the per-actuator config's `allow_load_calibration` value.
        """
        ...
    
    def _DANGEROUS_disable_safe_stop(self) -> None:
        """DANGEROUS: Disable safe stop for the actuator system. This will allow the actuator system to continue 
           operating even if a dangerous state is encountered."""
        self.__disable_safe_stop = True

    def _safe_stop_step(self) -> None:
        """Step loop for compliance mode thread for all actuators in an actuator system."""
        for m in self.get_actuator_dict().values():
            if not self.__initialized_safe_stop:
                m._safe_stop_init(self.config.safe_stop_policy)
            m._safe_stop_step(self.config.safe_stop_policy)
        self.__initialized_safe_stop = True

    def trigger_safe_stop(self) -> None:
        """Trigger safe stop for this actuator system."""
        if self.__disable_safe_stop or self.config.safe_stop_policy == SafeStopPolicy.CANNOT_ENTER_SAFE_STOP:
            return

        if self.__in_safe_stop:
            warning(f"Safe stop already triggered for actuator system {self.config.module_name}")
            return
        
        self.__in_safe_stop = True
        self.__initialized_safe_stop = False
    
    def in_safe_stop(self) -> bool:
        """Check if the actuator system is in safe stop."""
        return self.__in_safe_stop

    def exit_safe_stop(self) -> None:
        """Exits safe stop."""
        if not self.__safe_stop_thread.terminate(block=True, timeout=0.3):
            raise RuntimeError(f"Failed to terminate safe stop thread for {self.config.module_name}")
        self.__safe_stop_thread = None


TActuatorSystem = TypeVar("TActuatorSystem", bound=ActuatorSystem)
