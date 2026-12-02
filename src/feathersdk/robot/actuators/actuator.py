from feathersdk.configs import Configurable, PyDBaseModel, PyDField, TEST_DEFAULT
from feathersdk.logging import warning
from feathersdk.robot.actuators.telemetry import (
    ObjectTelemetry, TelemetryParam, TTelemetryParameters, TTelemetryParamValue, _TelemetryParameters
)
from feathersdk.utils import get_calibration_state_dir, FeatherThread, ensure
from feathersdk.utils.feathertypes import (
    Generic, TypeVar, Any, Optional, Union, List, Tuple, TYPE_CHECKING, abstractmethod, Path, ABC, Sequence,
)
from feathersdk.utils.time import exponential_timeout, timediff, currtime


if TYPE_CHECKING:
    from feathersdk.robot.actuator_systems.actuator_system import ActuatorSystem, TActuatorSystemConfig
    from feathersdk.robot.robot import FeatherRobot


_NO_ENDPOINT = 255


class ActuatorConfig(PyDBaseModel):
    """Base class for all actuator configs."""
    name: str = PyDField(min_length=1, max_length=255, json_schema_extra={TEST_DEFAULT: "test_actuator"})
    """The name of the actuator. Should be unique (ignoring case) within the robot."""
    id: int = PyDField(json_schema_extra={TEST_DEFAULT: 0})
    """The ID of the actuator. Should be unique within the robot."""
    endpoint: int = PyDField(ge=0, le=_NO_ENDPOINT, default=_NO_ENDPOINT, init=False)
    """The endpoint to use for the communication. Will be set automatically by the manager."""
    shares_endpoint_with: Optional[Union[str, List[str]]] = PyDField(default=None)
    """Name of an actuator or multiple actuators that share the same endpoint with this actuator. If set, we will probe
       for this actuator's endpoint after all other actuators have been found. We check only endpoints of existing
       actuator names in this list. If no actuators in this list exist, we probe as normal. Otherwise, the endpoint
       for this actuator must be the same as the first shared actuator found in the list. This is useful for speeding
       up actuator endpoint detection, especially for slow-detecting actuators like the EZMotion motors."""
    requires_calibration: bool = PyDField(json_schema_extra={TEST_DEFAULT: False})
    """Whether the actuator requires calibration."""
    load_calibration: bool = PyDField(default=True)
    """If True, attempt to load a saved calibration state from file instead of recalibrating. If it can't be loaded,
       then recalibrate as normal."""
    calibration_timeout: float = PyDField(gt=0, le=120.0, default=10.0)
    """The timeout for the calibration process in seconds."""
    feedback_delay_threshold: float = PyDField(default=0.1)
    """The threshold in seconds for feedback delay. If we do not receive an updated value for a parameter within this
       threshold, we will consider the actuator to have feedback delay."""
    feedback_delay_warning_interval: float = PyDField(default=10.0)
    """The interval in seconds between feedback delay warnings. Will only warn once every this interval at most."""
    urdf_joint_name: str = PyDField(default='')
    """The name of the joint in the URDF that this actuator corresponds to. Ignored if motor is not in a system that
       requires URDF joint names."""
    urdf_link_name: str = PyDField(default='')
    """The name of an important link this actuator is attached to. Mainly used for wheel geometry extraction."""
    
    def has_endpoint(self) -> bool:
        """Check if the motor has a communication endpoint."""
        return self.endpoint != _NO_ENDPOINT
    
    def set_endpoint(self, endpoint: int) -> None:
        """Set the communication endpoint for the motor."""
        object.__setattr__(self, "endpoint", endpoint)
    
    def clear_endpoint(self) -> None:
        """Clear the communication endpoint for the motor."""
        object.__setattr__(self, "endpoint", _NO_ENDPOINT)


TActuatorConfig = TypeVar("TActuatorConfig", bound=ActuatorConfig)
"""Typevar bound to ActuatorConfig"""


class Actuator(Configurable[TActuatorConfig], ABC, Generic[TActuatorConfig, TTelemetryParameters]):
    """Base class for all actuators.
    
    Hashable by name as all names are required to be unique. Will also be equal to the string name for use as dict key.
    """

    PARAMS: TTelemetryParameters
    """The telemetry parameters for the actuator."""

    def __init__(self, config: TActuatorConfig, system: 'ActuatorSystem[TActuatorSystemConfig, TActuator]'):
        super().__init__(config)
        
        self.name = self.config.name
        """The unique name of the actuator."""
        self.id = self.config.id
        """The unique identifier for the actuator."""
        self.system = system
        """The actuator system that this actuator belongs to."""
        self.robot: FeatherRobot = ensure(self.system.robot)
        """The robot that this actuator's system belongs to."""
        self.comms = ensure(self.robot.comms_manager)
        """The comms manager for the actuator. Handles all low-level communication with the actuator."""
        self.telemetry = ObjectTelemetry(self, self.name)
        """The telemetry manager for the actuator. Handles all telemetry collection and storage."""

        self._last_feedback_delay_warning_time: float = 0.0
    
    def __hash__(self) -> int:
        return hash(self.name)
    
    def __eq__(self, other: Any) -> bool:
        if isinstance(other, str):
            return self.name == other
        raise TypeError(f"Cannot compare Actuator to {type(other)}")
    
    def __str__(self) -> str:
        return f"{type(self).__name__}(name=\"{self.name}\", uid={self.id:02X})"
    
    def __repr__(self) -> str:
        return self.__str__()
    
    ####################
    # Abstract Methods #
    ####################
    
    @abstractmethod
    def enable(self, **kwargs: Any) -> None:
        """Enable the actuator."""
        ...
    
    @abstractmethod
    def disable(self, **kwargs: Any) -> None:
        """Disable the actuator."""
        ...

    @abstractmethod
    def _calibrate(self, load_calibration: Optional[bool] = None, only_load: bool = False, home: bool = True) -> None:
        """Calibrate the actuator.
        
        Args:
            load_calibration: If True, load calibration state from file instead of recalibrating. None uses
                ``config.load_calibration``.
            only_load: If True, only load calibration state, do not recalibrate. `load_calibration` must be True.
            home: If True, home the actuator after calibration.
        """
        ...
    
    @abstractmethod
    def _probe_endpoint(self, endpoint: int) -> bool:
        """Should be implemented by subclasses. Probe the endpoint for the actuator. Should return True if the actuator
           was found on the endpoint, False otherwise."""
        ...
    
    @abstractmethod
    def _on_endpoint_found(self) -> None:
        """Should be implemented by subclasses. Called when the actuator is found on an endpoint."""
        ...
    
    def _calibration_state_path(self, extension: str = ".json") -> Path:
        """Get the path to the calibration state file."""
        return get_calibration_state_dir() / f"{self.config.name}{extension}"
    
    #####################
    # Telemetry Helpers #
    #####################
    
    def has_feedback_delay(self, key: TelemetryParam[TTelemetryParamValue], threshold: Optional[float] = None) -> bool:
        """Check if the actuator has feedback delay for a given parameter.
        
        Returns False until the robot has finished initializing. After that, returns True if the param has no value
        in the telemetry manager.

        Args:
            key: The name of the telemetry channel to check feedback delay for.
            threshold: The threshold for feedback delay. If None, will use the default threshold from the configs.
        """
        if not self.robot.is_initialized:
            return False
        latest_timestamp = self.telemetry.get_latest_timestamp(key, default=None)
        threshold = self.config.feedback_delay_threshold if threshold is None else threshold
        return latest_timestamp is None or timediff(float(latest_timestamp)) > threshold
    
    def check_warn_on_feedback_delay(
        self, key: TelemetryParam[TTelemetryParamValue], threshold: Optional[float] = None
    ) -> None:
        """Check if the actuator has feedback delay for a given parameter and warn if so.

        Will only warn once every `self.config.feedback_delay_warning_interval` seconds at most. Does nothing until
        the robot has finished initializing, so startup does not warn while later systems are still coming up.
        
        Args:
            key: The name of the telemetry channel to check feedback delay for.
            threshold: The threshold for feedback delay. If None, will use the default threshold from the configs.
        """
        if not self.robot.is_initialized:
            return
        latest_timestamp = self.telemetry.get_latest_timestamp(key, default=None)
        threshold = self.config.feedback_delay_threshold if threshold is None else threshold

        if latest_timestamp is None or timediff(latest_timestamp) > threshold:
            if timediff(self._last_feedback_delay_warning_time) < self.config.feedback_delay_warning_interval:
                return
            
            delay_str = f"Parameter is None" if latest_timestamp is None else f"Delay: {timediff(latest_timestamp)}s"
            warning(f"Actuator {self.config.name} has feedback delay for parameter {key} "
                    f"(threshold: {threshold}s): {delay_str}")
            self._last_feedback_delay_warning_time = currtime()


TActuator = TypeVar("TActuator", bound=Actuator[Any, Any])
"""Typevar bound to Actuator"""


class ActuatorCalibrationError(Exception):
    """Raised when an error occurs during actuator calibration."""


def calibrate_actuator_group(
    actuators: Sequence[Actuator[TActuatorConfig, TTelemetryParameters]], 
    load_calibration: Optional[bool] = None, 
    only_load: bool = False, 
    home: bool = True,
    multithreaded: bool = True,
) -> None:
    """Recalibrate a group of actuators.
    
    Args:
        actuators: The list of actuators to calibrate.
        load_calibration: If True, load calibration state from file instead of recalibrating. None uses each actuator's
            ``config.load_calibration``.
        only_load: If True, only load calibration state from file, do not recalibrate. `load_calibration` must be True.
        home: If True, home the actuators after calibration.
        multithreaded: If True, calibrate the actuators all at once in multiple threads. Otherwise, one at a time.
    """
    if only_load:
        if load_calibration is False:
            raise ValueError("Cannot only load calibration state without allowing load")
        for act in actuators:
            act._calibrate(load_calibration=True, only_load=True, home=home)
        return
    
    if not multithreaded:
        for act in actuators:
            act._calibrate(load_calibration=load_calibration, only_load=only_load, home=home)
        return
    
    # Start all the calibration threads
    threads: List[Tuple[FeatherThread[None], Actuator[TActuatorConfig, TTelemetryParameters]]] = []
    for act in actuators:
        name = f"calibrate_{act.config.name}"
        kwargs = {"load_calibration": load_calibration, "only_load": only_load, "home": home}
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
