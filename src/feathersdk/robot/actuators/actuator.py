from feathersdk.utils.feathertypes import *
from feathersdk.comms import get_comms_manager, MsgUIDType, CommsManagerType
from feathersdk.configs import Configurable, PyDFrozenBaseModel, PyDField, testdef
from feathersdk.utils import get_calibration_state_dir, FeatherThread, transform_error, exponential_timeout


if TYPE_CHECKING:
    from feathersdk.robot.actuator_systems.actuator_system import ActuatorSystem, TActuatorSystemConfig


class ActuatorConfig(PyDFrozenBaseModel):
    """Frozen base class for all actuator configs."""
    name: str = PyDField(min_length=1, max_length=255, **testdef("test_actuator"))
    """The name of the actuator. Should be unique (ignoring case) within the robot."""
    id: int = PyDField(**testdef(0))
    """The ID of the actuator. Should be unique within the robot."""
    endpoint: str = PyDField(default='', init=False)
    """The endpoint to use for the communication. Will be set automatically by the manager."""
    shares_endpoint_with: Optional[Union[str, List[str]]] = PyDField(default=None)
    """Name of an actuator or multiple actuators that share the same endpoint with this actuator. If set, we will probe
       for this actuator's endpoint after all other actuators have been found. We check only endpoints of existing
       actuator names in this list. If no actuators in this list exist, we probe as normal. Otherwise, the endpoint
       for this actuator must be the same as the first shared actuator found in the list. This is useful for speeding
       up actuator endpoint detection, especially for slow-detecting actuators like the EZMotion motors."""
    requires_calibration: bool = PyDField(**testdef(False))
    """Whether the actuator requires calibration."""
    calibration_timeout: float = PyDField(gt=0, le=120.0, default=10.0)
    """The timeout for the calibration process in seconds."""
    
    def has_endpoint(self) -> bool:
        """Check if the motor has a communication endpoint."""
        return self.endpoint != ''
    
    def set_endpoint(self, endpoint: str) -> None:
        """Set the communication endpoint for the motor."""
        object.__setattr__(self, "endpoint", endpoint)
    
    def clear_endpoint(self) -> None:
        """Clear the communication endpoint for the motor."""
        object.__setattr__(self, "endpoint", '')


TActuatorConfig = TypeVar("TActuatorConfig", bound=ActuatorConfig)
"""Typevar bound to ActuatorConfig"""


class ComplianceModeConfig(PyDFrozenBaseModel):
    """Frozen base class for all compliance mode configs for actuators that can enter compliance mode."""
    compliance_mode_torque_threshold: float = PyDField(gt=0, lt=1000, **testdef(0.1))
    """The torque threshold for compliance mode in Newtons-meters."""
    compliance_mode_update_dx: float = PyDField(gt=0, lt=1000, **testdef(0.1))
    """The update change in position for compliance mode. Might have different units depending on the actuator."""
    compliance_mode_max_velocity: float = PyDField(gt=0, lt=1000, **testdef(0.1))
    """The maximum velocity for compliance mode. Might have different units depending on the actuator."""
    compliance_mode_max_acceleration: float = PyDField(gt=0, lt=1000, **testdef(0.1))
    """The maximum acceleration for compliance mode. Might have different units depending on the actuator."""


TComplianceModeConfig = TypeVar("TComplianceModeConfig", bound=ComplianceModeConfig)
"""Typevar bound to ComplianceModeConfig"""


class SafeStopPolicy(UniqueEnum):
    CANNOT_ENTER_SAFE_STOP = -1
    """Disable safe stop for the actuator system."""
    DO_NOTHING = 0
    """Do nothing when encountering a dangerous state."""
    DISABLE_ACTUATORS = 1
    """Call disable() on all actuators in the system when encountering a dangerous state."""
    COMPLIANCE_MODE = 2
    """Enter compliance mode for all actuators in the system when encountering a dangerous state."""


class Actuator(Configurable[TActuatorConfig], ABC, Generic[TActuatorConfig]):
    """Base class for all actuators."""
    name: str
    """The unique name of the actuator."""
    uid: MsgUIDType
    """The unique identifier for the actuator. Defaults to the `config.id` of the actuator."""
    comms: CommsManagerType
    """The comms manager for the actuator. Handles all low-level communication with the actuator."""
    system: 'Optional[ActuatorSystem[TActuatorSystemConfig]]'
    """The actuator system that this actuator belongs to."""

    def __init__(self, config: TActuatorConfig, system: 'Optional[ActuatorSystem[TActuatorSystemConfig]]'):
        self.name = self.config.name
        self.uid = MsgUIDType(self.config.id)
        self.comms = get_comms_manager()
        self.system = system
    
    @abstractmethod
    def enable(self, **kwargs: Any) -> None:
        """Enable the actuator."""
        ...
    
    @abstractmethod
    def disable(self, **kwargs: Any) -> None:
        """Disable the actuator."""
        ...

    @abstractmethod
    def _calibrate(self, allow_load: bool = False, only_load: bool = False, home: bool = True) -> None:
        """Calibrate the actuator.
        
        Args:
            allow_load: If True, allow the actuator to load calibration state from file instead of recalibrating.
            only_load: If True, only load calibration state from file, do not recalibrate. `allow_load` must be True.
            home: If True, home the actuator after calibration.
        """
        ...
    
    @abstractmethod
    def _probe_endpoint(self, endpoint: str) -> bool:
        """Should be implemented by subclasses. Probe the endpoint for the actuator. Should return True if the actuator
           was found on the endpoint, False otherwise."""
        ...
    
    @abstractmethod
    def _on_endpoint_found(self) -> None:
        """Should be implemented by subclasses. Called when the actuator is found on an endpoint."""
        ...
    
    def _safe_stop_init(self, policy: SafeStopPolicy) -> None:
        """Should be implemented by subclasses. Do not call directly.
           Called by the ActuatorSystem to initialize safe stop for the actuator."""
        if policy == SafeStopPolicy.DO_NOTHING:
            return
        elif policy == SafeStopPolicy.DISABLE_ACTUATORS:
            self.disable()
        elif policy == SafeStopPolicy.COMPLIANCE_MODE:
            self._safe_stop_compliance_mode_init()
    
    def _safe_stop_step(self, policy: SafeStopPolicy) -> None:
        """Should be implemented by subclasses. Do not call directly. 
           Called by the ActuatorSystem to do a single step update while in safe stop."""
        if policy == SafeStopPolicy.DO_NOTHING:
            return
        elif policy == SafeStopPolicy.DISABLE_ACTUATORS:
            self.disable()
        elif policy == SafeStopPolicy.COMPLIANCE_MODE:
            self._safe_stop_compliance_mode_step()
    
    def _safe_stop_compliance_mode_init(self) -> None:
        """Should be implemented by subclasses. Do not call directly.
           Called by the ActuatorSystem to initialize compliance mode for the actuator."""
        raise NotImplementedError(f"Compliance mode is not supported for actuator: `{self.config.name}`")
    
    def _safe_stop_compliance_mode_step(self) -> None:
        """Should be implemented by subclasses. Do not call directly.
           Called by the ActuatorSystem to do a single step update while in compliance mode."""
        raise NotImplementedError(f"Compliance mode is not supported for actuator: `{self.config.name}`")

    def _calibration_state_path(self, extension: str = ".json") -> Path:
        """Get the path to the calibration state file."""
        return get_calibration_state_dir() / f"{self.config.name}{extension}"
    
    def in_safe_stop(self) -> bool:
        """Check if the actuator is in safe stop."""
        return self.system is not None and self.system.in_safe_stop()
    
    def trigger_safe_stop(self) -> None:
        """Trigger safe stop for the actuator system that this actuator belongs to."""
        if self.system is None:
            raise ValueError(f"Actuator {self.config.name} is not part of an actuator system")
        self.system.trigger_safe_stop()


class ActuatorCalibrationError(Exception):
    """Raised when an error occurs during actuator calibration."""


def calibrate_actuator_group(
    actuators: List[Actuator[TActuatorConfig]], 
    allow_load: bool = False, 
    only_load: bool = False, 
    home: bool = True,
    multithreaded: bool = True,
) -> None:
    """Recalibrate a group of actuators.
    
    Args:
        actuators: The list of actuators to calibrate.
        allow_load: If True, allow the actuators to load calibration state from file instead of recalibrating.
        only_load: If True, only load calibration state from file, do not recalibrate. `allow_load` must be True.
        home: If True, home the actuators after calibration.
        multithreaded: If True, calibrate the actuators all at once in multiple threads. Otherwise, one at a time.
    """
    if only_load:
        if not allow_load:
            raise ValueError("Cannot only load calibration state without allowing load")
        for act in actuators:
            act._calibrate(allow_load=True, only_load=True, home=home)
        return
    
    if not multithreaded:
        for act in actuators:
            act._calibrate(allow_load=allow_load, home=home)
        return
    
    # Start all the calibration threads
    threads: List[Tuple[FeatherThread, Actuator[TActuatorConfig]]] = []
    for act in actuators:
        name = f"calibrate_{act.config.name}"
        kwargs = {'allow_load': allow_load, 'home': home}
        threads.append(
            (FeatherThread(step_target=act._calibrate, args=(), kwargs=kwargs, run_once=True, name=name).start(), act)
        )
    
    # Wait for threads to finish, then check for any calibration errors
    timeout = max(act.config.calibration_timeout for act in actuators)
    exponential_timeout(timeout, await_false=lambda: any(thread.is_alive() for thread, _ in threads))
    
    errors = []
    for thread, act in threads:
        if thread.raised_error():
            errors.append(thread.get_error())
    
    if len(errors) > 0:
        for thread, act in threads:
            thread.terminate(block=False)
        errs_str = '\n\n'.join(errors)
        raise ActuatorCalibrationError(f"Error(s) calibrating actuators:\n{errs_str}")
