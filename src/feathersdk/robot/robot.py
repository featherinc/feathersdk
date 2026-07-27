import atexit, signal, os
from feathersdk.utils import format_exc, no_dupe_dict, try_log_exc, PyDFrozenBaseModel, Version, Abortable, suppress
from feathersdk.utils.time import currtime, timediff
from feathersdk.utils.constants import _build_directories
from feathersdk.utils.featherthreads import _FeatherExecutable
from feathersdk.configs import Configurable, create_from_config, PyDField, testdef, load_configs
from feathersdk.logging import error, debug, info, flush_logs, LoggingConfig, init_logging
from feathersdk.robot.instance_lock import get_robot_instance_lock, release_robot_instance_lock
from feathersdk.utils.feathertypes import Optional, Iterable, Union, Path, TYPE_CHECKING, Any, cast
from feathersdk.robot.robot_module import RobotModule, TRobotModuleConfig
from feathersdk.robot.services import DataMonitorService, BatteryService, DataMonitorServiceConfig, \
    BatteryServiceConfig, PowerEvent
from feathersdk.robot.actuator_systems import NeckSystem, NeckSystemConfig, TorsoSystem, TorsoSystemConfig, \
    NavigationSystem, NavigationSystemConfig, ActuatorSystem, TActuatorSystemConfig, ArmsSystem, ArmsSystemConfig, \
    ManipulationSystem, ManipulationSystemConfig
from feathersdk.robot.actuators import Actuator, TActuatorConfig, EZMotionMotor
from feathersdk.comms import get_comms_manager, CommsManagerConfig, get_all_enabled_can_interfaces, \
    maybe_enable_all_can_interfaces, disable_can_interface, CommsManagerType, initialize_comms_manager, \
    is_comms_manager_initialized
from feathersdk.robot.message_router import MessageRouter


if TYPE_CHECKING:
    from feathersdk.ipc.client import FeatherClient


class ActuatorNotFoundError(Exception):
    """Raised when accessing a non-existent actuator, or when an actuator cannot be found on any CAN interfaces."""


class FeatherRobotConfig(PyDFrozenBaseModel):
    """Configuration for a full FeatherRobot."""
    # FeatherRobot configs
    version: Version
    """The version of the Feather system."""
    set_atexit_handler: bool = PyDField(default=True)
    """Whether to set the atexit handler for the robot."""
    set_signal_handlers: bool = PyDField(default=True)
    """Whether to set the signal handlers for the robot."""
    enable_cans_during_find: bool = PyDField(default=False)
    """Whether to enable all CAN interfaces when attempting to find motors. Requires sudo privileges."""
    kill_on_failed_abort: bool = PyDField(default=True)
    """Whether to kill the process if the robot fails to abort cleanly, to avoid hanging processes."""
    skip_initialization: bool = PyDField(default=False)
    """Whether to skip the initialization of the robot. This is useful for debugging purposes, flashing the motor
       firmware, etc. The robot will stop initialization after finding all motors, but not initializing them."""

    # Infrastructure configs
    logging_config: Optional[LoggingConfig] = PyDField(**testdef(None))
    """The configuration for logging."""
    comms_manager_config: Optional[CommsManagerConfig] = PyDField(**testdef(None))
    """The configuration for the comms manager."""

    # Service configs
    data_monitor_service_config: Optional[DataMonitorServiceConfig] = PyDField(**testdef(None))
    """The configuration for the data monitor service, or None to disable"""
    battery_service_config: Optional[BatteryServiceConfig] = PyDField(**testdef(None))
    """The configuration for the battery service, or None to disable"""

    # Actuator system configs
    neck_system_config: Optional[NeckSystemConfig] = PyDField(**testdef(None))
    """The configuration for the neck system, or None to disable"""
    torso_system_config: Optional[TorsoSystemConfig] = PyDField(**testdef(None))
    """The configuration for the torso system, or None to disable"""
    navigation_system_config: Optional[NavigationSystemConfig] = PyDField(**testdef(None))
    """The configuration for the navigation system, or None to disable"""
    arms_system_config: Optional[ArmsSystemConfig] = PyDField(**testdef(None))
    """The configuration for the arms system, or None to disable"""
    manipulation_system_config: Optional[ManipulationSystemConfig] = PyDField(**testdef(None))
    """The configuration for the manipulation system, or None to disable"""


class FeatherRobot(Abortable, Configurable[FeatherRobotConfig]):
    """A Feather robot.
    
    Parameters
    ----------
    config: FeatherRobotConfig
        The configuration for the robot.
    _client: Optional["FeatherClient"] = None
        Do not set manually! Only used internally by the FeatherClient. Initializes the robot instance assuming it is
        just meant for data storage and API interfacing instead of controlling the physical robot.
    """
    comms_manager: CommsManagerType
    """Handles lower-level communication within the robot."""
    modules: dict[str, RobotModule[TRobotModuleConfig]]
    """Dictionary of module name to module."""
    actuator_systems: dict[str, ActuatorSystem[TActuatorSystemConfig]]
    """Dictionary of actuator system name to actuator system."""
    actuators_by_id: dict[int, Actuator[TActuatorConfig]]
    """Dictionary of actuator integer ID to actuator."""
    message_router: MessageRouter
    """Routes socket result messages to the appropriate actuator handlers."""

    data_monitor_service: Optional[DataMonitorService]
    """Manages the data monitoring and robot telemetry gathering, if using."""
    battery_service: Optional[BatteryService]
    """Manages the battery state and detects power events like hitting the estop, if using."""

    neck_system: Optional[NeckSystem]
    """Manages the neck, if using."""
    torso_system: Optional[TorsoSystem]
    """Manages the torso lift, if using."""
    navigation_system: Optional[NavigationSystem]
    """Manages the navigation, if using."""
    arms_system: Optional[ArmsSystem]
    """Manages the arms, if using."""
    manipulation_system: Optional[ManipulationSystem]
    """Manages the manipulation, if using."""

    def __init__(self, config: FeatherRobotConfig, _client: Optional["FeatherClient"] = None):
        # Base intitialization for attributes in case we have an error during initialization, abort() works fine
        self.data_monitor_service = self.battery_service = None
        self.neck_system = self.torso_system = self.navigation_system = self.arms_system = None
        self.manipulation_system = None
        self.modules, self.actuator_systems, self.actuators_by_id = {}, {}, {}
        self._client = _client

        Abortable.__init__(self)

        # Actual initialization. See design doc for why we intialize in this order.
        try:
            info(f"Initializing FeatherRobot with config: {config.model_dump_json(indent=2)}")
            _build_directories()

            if self.config.logging_config is not None:
                init_logging(self.config.logging_config)
            
            if self._client is None:
                get_robot_instance_lock(override_lock=False, strict=False)
            
            self._init_comms_manager()
            self._create_services_and_actuator_systems()

            if self._client is None:
                self.message_router = MessageRouter(self)
                self._find_actuators(self.actuators_by_id.values())
                if self.config.skip_initialization:
                    info(f"Skipping initialization of actuators and systems")
                    return
                
                self._init_actuators_and_actuator_systems()
                
                if self.battery_service is not None:
                    self.battery_service.add_power_event_listener(self._power_event_callback)
            
            # Set the exit handlers only after everything has been initialized, otherwise they may capture signals
            # during critical initialization, and shutdown the comms manager, before returning. If this happens during
            # critical sections like the arms being calibrated, we won't be able to send any commands to the motors
            # to freeze them safely.
            self._set_exit_handlers()
        except:
            error(f"Error initializing FeatherRobot:\n{format_exc()}")
            self.abort()
            raise
        
        info(f"FeatherRobot initialized successfully")

    def _set_exit_handlers(self) -> None:
        """Set the exit handlers for the robot."""
        if self.config.set_atexit_handler:
            atexit.register(self.abort)
        if self.config.set_signal_handlers:
            for sig in [signal.SIGTERM, signal.SIGINT]:
                signal.signal(sig, lambda signum, frame: self.abort())
    
    def _init_comms_manager(self) -> None:
        """Initialize the comms manager (as needed)."""
        # If we are the client, we don't need comms manager. Either initialize as disabled, or disable it.
        if self._client is not None:
            if is_comms_manager_initialized():
                self.comms_manager = get_comms_manager()
                self.comms_manager._disable_comms_manager()
            else:
                self.comms_manager = initialize_comms_manager(CommsManagerConfig(disable=True))
            return
        
        # We are the main controller, so we need the comms manager to be initialized.
        # If it's already been initialized, check to make sure the config is the same, or we have no config.
        if is_comms_manager_initialized():
            if self.config.comms_manager_config is not None:
                if self.config.comms_manager_config != get_comms_manager().config:
                    raise RuntimeError("CommsManager is already initialized with a different config. It must not be "
                                       "pre-initialized if the `comms_manager_config` is provided.")
            self.comms_manager = get_comms_manager()
            return
        
        # Otherwise, initialize with either our config, or a default config.
        if self.config.comms_manager_config is not None:
            self.comms_manager = initialize_comms_manager(self.config.comms_manager_config)
        else:
            self.comms_manager = initialize_comms_manager(CommsManagerConfig())
    
    def _init_actuators_and_actuator_systems(self) -> None:
        """Initialize the actuators and actuator systems after they have been created."""
        for actuator in self.actuators_by_id.values():
            actuator._on_endpoint_found()
        for system in self.actuator_systems.values():
            debug(f"Initializing {system.__class__.__name__}")
            system._initialize()
    
    def _create_services_and_actuator_systems(self) -> None:
        """Create the services and actuator systems."""
        # Use different configs if we are a client talking to a server
        dms_config = self.config.data_monitor_service_config if self._client is None else None
        bs_config = self.config.battery_service_config if self._client is None else None

        # Construct all the services and actuator systems
        self.data_monitor_service = create_from_config(DataMonitorService, dms_config)
        self.battery_service = create_from_config(BatteryService, bs_config)

        self.neck_system = create_from_config(NeckSystem, self.config.neck_system_config)
        self.torso_system = create_from_config(TorsoSystem, self.config.torso_system_config)
        self.navigation_system = create_from_config(NavigationSystem, self.config.navigation_system_config)
        self.arms_system = create_from_config(ArmsSystem, self.config.arms_system_config)
        self.manipulation_system = create_from_config(ManipulationSystem, self.config.manipulation_system_config)

        # Add all modules, actuator systems, and actuators to the robot dictionaries
        dvs = self.__dict__.values()
        self.modules = no_dupe_dict((v.config.module_name, v) for v in dvs if isinstance(v, RobotModule))
        for module in self.modules.values():
            module.robot = self
        
        self.actuator_systems = no_dupe_dict((v.config.module_name, v) for v in dvs if isinstance(v, ActuatorSystem))
        self.actuators_by_id, self.actuators_by_name = self._check_actuators_unique()

        # TODO: Rework this so I don't have to do this here
        for actuator in self.actuators_by_id.values():
            if isinstance(actuator, EZMotionMotor):
                actuator._monitor = self.data_monitor_service.ezmotion_monitor
    
    def _check_actuators_unique(
        self
    ) -> tuple[dict[int, Actuator[TActuatorConfig]], dict[str, Actuator[TActuatorConfig]]]:
        """Check that the actuators are unique by their ID and name, and return a dictionary mapping ID to actuator."""
        names = no_dupe_dict((a.name, a) for s in self.actuator_systems.values() for a in s.actuators_by_name.values())
        ids = [(a.config.id, a) for s in self.actuator_systems.values() for a in s.actuators_by_name.values()]
        return no_dupe_dict(ids), names
    
    def _power_event_callback(self, event: PowerEvent):
        """Callback function for power events."""
        for module in self.modules.values():
            module.on_power_event(event)

    def _find_actuators(self, actuators: Iterable[Actuator[TActuatorConfig]], allow_not_found: bool = False) -> None:
        """Find the actuators on the physical CAN interfaces.

        Args:
            actuators: The actuators to find.
            allow_not_found: If True, do not raise an error if an actuator is not found.
        """
        # Keep track of previously enabled CAN interfaces to re-enable them after finding actuators.
        previously_enabled = get_all_enabled_can_interfaces()
        can_eps = maybe_enable_all_can_interfaces() if self.config.enable_cans_during_find else previously_enabled
        self.comms_manager.add_endpoint(can_eps)
        info(f"Searching for actuators on available CAN interfaces: {can_eps}")

        actuator_order = [a for a in actuators if a.config.shares_endpoint_with is None] + \
            [a for a in actuators if a.config.shares_endpoint_with is not None]

        missing_actuators = []
        for act in actuator_order:
            # If this actuator shares an endpoint with another actuator, attempt to copy that endpoint.
            shared = act.config.shares_endpoint_with
            if shared is not None:
                shared = [shared] if isinstance(shared, str) else shared
                shared_missing = False

                # Go through each shared actuator checking that it exists, and copying its endpoint if it does.
                for name in shared:
                    if name not in self.actuators_by_name:
                        debug(f"Actuator `{act.config.name}` shares endpoint with unknown act `{name}`, ignoring")
                        continue

                    other_actuator = cast(Actuator[TActuatorConfig], self.actuators_by_name[name])

                    if other_actuator.config.has_endpoint():
                        act.config.set_endpoint(other_actuator.config.endpoint)
                    else:
                        error(f"Actuator `{act.config.name}` shares endpoint with `{name}`, but `{name}` "
                              f"does not have an endpoint set")
                        shared_missing = True
                    
                    break
                
                # If an existing shared actuator is missing, then we assert this actuator is also missing.
                if shared_missing:
                    missing_actuators.append(act.config.name)
                    continue

            # If the actuator has a defined endpoint, then assert it exists there
            if act.config.has_endpoint():
                try:
                    if not act._probe_endpoint(act.config.endpoint):
                        missing_actuators.append(act.config.name)
                except Exception as e:
                    raise RuntimeError(f"Could not find actuator {act.config.name} on expected {act.config.endpoint}")
                continue
            
            # Otherwise, try to find it on any of the CAN endpoints
            for ep in can_eps:
                found = False

                try:
                    found = act._probe_endpoint(ep)
                except Exception as e:
                    debug(f"Error probing endpoint {ep} for actuator {act.config.name}: {e}")
                finally:
                    act.config.clear_endpoint()

                if found:
                    act.config.set_endpoint(ep)

                    # Set all actuators in the system to the same endpoint if not set and using. We still check that
                    # we can find them later, but this makes it faster to find them all.
                    system = act.system
                    if system.config.actuators_share_same_endpoint:
                        for other_actuator in system.actuators_by_name.values():
                            if other_actuator.config.has_endpoint() and other_actuator.config.endpoint != ep:
                                raise ValueError(f"Actuators for system {system.config.module_name} must share the same"
                                                 f" endpoint: {other_actuator.config.endpoint} != {ep}")
                            other_actuator.config.set_endpoint(ep)
                    
                    break
            
            if not act.config.has_endpoint():
                missing_actuators.append(act.config.name)
        
        if len(missing_actuators) > 0 and not allow_not_found:
            raise ActuatorNotFoundError(f"Could not find actuators {missing_actuators} on any CAN interface: {can_eps}")
        
        # Remove all untracked endpoints from the comms manager
        used_endpoints = set(actuator.config.endpoint for actuator in actuators if actuator.config.has_endpoint())
        manager_endpoints = set(self.comms_manager._name_to_ep.keys())
        self.comms_manager.remove_endpoint(list(manager_endpoints - used_endpoints))
        info(f"Found {len(actuators)} actuators on {len(used_endpoints)} endpoints: {used_endpoints}")
        
        # Disable any CAN interfaces that were not used and were disabled before finding actuators
        if self.config.enable_cans_during_find:
            used_endpoints = set(actuator.config.endpoint for actuator in actuators if actuator.config.has_endpoint())
            disable_can_interface(set(can_eps) - used_endpoints - previously_enabled)

    def _abort_impl(self) -> None:
        """Handle system abort and stop all systems. Signum and frame are only used for signal handling."""
        commit_suicide = self.config.kill_on_failed_abort

        try:
            # Modules that, if not None, will be aborted in a specific order after all other modules
            manual_ordering = [self.data_monitor_service]

            if self._client is None:
                # Call on_abort on all modules that are not in the manual ordering.
                for module in [m for m in self.modules.values() if m not in manual_ordering]:
                    with try_log_exc(f"Error in on_abort for {module.__class__.__name__}, ignoring: {format_exc()}"):
                        info(f"Aborting {module.__class__.__name__}")
                        module._abort_impl()
                
                # Abort the modules in the manual ordering.
                for module in [m for m in manual_ordering if m is not None]:
                    with try_log_exc(f"Error in on_abort for {module.__class__.__name__}, ignoring: {format_exc()}"):
                        info(f"Aborting {module.__class__.__name__}")
                        module._abort_impl()
                
                # Release the robot instance lock.
                with try_log_exc(f"Error in on_abort for release_robot_instance_lock, ignoring: {format_exc()}"):
                    release_robot_instance_lock(allow_no_lock=True, timeout=0.3)
            
            # Terminate the client's server process if needed.
            else:
                if self._client._server_proc is not None:
                    with try_log_exc(f"Error in on_abort for server process, ignoring: {format_exc()}"):
                        self._client._server_proc.abort()
            
            # Abort all running threads.
            try:
                info(f"Aborting all running executables")
                _FeatherExecutable.abort_all_and_join()
                commit_suicide = False
            except Exception as e:
                error(f"Error aborting threads: {e}. We will kill ourself to avoid hanging processes.")
            
        except Exception as e:
            error(f"Uncaught error in on_abort: {e}")
        finally:
            # No matter what, try to flush the logs.
            with suppress(Exception):
                flush_logs()
            
            # Kill ourself if we were not able to abort all threads.
            if commit_suicide:
                os.kill(os.getpid(), signal.SIGKILL)


def initialize_feather_system(
    config_or_path: Union[FeatherRobotConfig, Path, str], ros_node: Optional[Any] = None
) -> FeatherRobot:
    """Initialize the feather system from a config file.
    
    Args:
        config_or_path: The configuration for the robot, or the path to a config file.
        ros_node: If using ROS, pass the ROS node here. This is mainly used to set the ROS logger for logging.
    """
    conf = config_or_path if isinstance(config_or_path, FeatherRobotConfig) else load_configs(Path(config_or_path))
    if not isinstance(conf, FeatherRobotConfig):
        raise TypeError(f"\"{config_or_path}\" did not export a `{FeatherRobotConfig.__name__}`, got {type(conf)}")
    
    if ros_node is not None:
        if conf.kill_on_failed_abort or conf.set_atexit_handler or conf.set_signal_handlers:
            raise ValueError("Cannot set any of `kill_on_failed_abort`, `set_atexit_handler`, or `set_signal_handlers` "
                             "when using ROS, as the robot will be killed by the ROS node shutdown.")
        conf.logging_config.set_using_ros_logger(ros_node.get_logger())
    
    return FeatherRobot(conf)
