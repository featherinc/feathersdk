import time
from feathersdk.robot.robot import FeatherRobot, FeatherRobotConfig
from feathersdk.utils import Version, currtime, UniqueIntEnum, timediff, try_log_exc, exponential_timeout
from feathersdk.robot.actuators import Actuator, RobstrideMotor
from feathersdk.robot.actuators.sim.virtual_robstride import VirtualRobstride
from feathersdk.robot.actuators.sim.virtual_actuator import VirtualActuator, VirtualActuatorState
from feathersdk.robot.actuator_systems import TActuatorSystem
from feathersdk.utils.featherthreads import FeatherSubProcess, MpQueueEmptyError, MpContext
from feathersdk.utils.feathertypes import Optional, Generic, Union, Tuple, Any
from feathersdk.configs import PyDFrozenBaseModel, PyDField, create_from_config
from feathersdk.comms import get_comms_manager, is_comms_manager_initialized, initialize_comms_manager
from feathersdk.telemetry import TelemetryParameter
from feathersdk.robot.services import DataMonitorServiceConfig
from feathersdk.logging import LoggingConfig, init_logging, logging_initialized
from feathersdk.robot.actuator_systems import NeckSystem, NavigationSystem, ArmsSystem, TorsoSystem, ActuatorSystem, \
    ActuatorSystemConfig, NeckSystemConfig, NavigationSystemConfig, ArmsSystemConfig
from ...conftest import CONSOLE_LOG_LEVEL, MP_CONTEXT_METHOD


class VirtualCommands(UniqueIntEnum):
    Initialize = 0
    StepTime = 1
    SetState = 2
    GetState = 3
    UpdateTelemetry = 4
    Ping = 5
    StartTimeStepping = 6
    StopTimeStepping = 7


class StepTimeCommand(PyDFrozenBaseModel):
    """A command to step the virtual actuator system by a given time."""
    dt: float
    """The time to step the virtual actuator system by."""


class SetStateCommand(PyDFrozenBaseModel):
    """A command to set the state of the virtual actuator system."""
    state: Union[VirtualActuatorState, dict[str, VirtualActuatorState]]
    """Either a single state to set on all actuators, or a dictionary mapping actuator name to state to set."""


class GetStateCommand(PyDFrozenBaseModel):
    """A command to get the state of the virtual actuator system."""
    name: Optional[str] = None
    """The name of the actuator to get the state of. If None, get the state of all actuators as a dictionary."""


class PingCommand(PyDFrozenBaseModel):
    """A command to ping the virtual actuator system."""


class UpdateTelemetryCommand(PyDFrozenBaseModel):
    """A command to update the telemetry of the virtual actuator system."""
    name: Optional[str] = None
    """The name of the actuator to update the telemetry of. If None, update the telemetry of all actuators."""
    updates: dict[TelemetryParameter, Any]
    """A dictionary mapping telemetry parameters to values to update."""


class VirtualActuatorSystem(Generic[TActuatorSystem]):
    """A virtual actuator system.
    
    Adds endpoints to comms manager, and creates subprocess to handle virtual system. Virtual system subprocess creates
    all the virtual actuators on startup, and takes in commands to change the state of the virtual system.

    Parameters
    ----------
    system: ``TActuatorSystem``
        The system to create a virtual version of.
    start_time_stepping: ``bool``
        Whether to start time stepping the virtual actuator system immediately. This allows for calibration of motors
        to be performed by the FeatherRobot() call.
    use_data_monitor: ``bool``
        Whether to use the data monitor service.
    init_robot: ``bool``
        Whether to initialize the robot. If False, the robot will not be initialized and the user is responsible for
        initializing it manually.
    """
    def __init__(self, system: TActuatorSystem, start_time_stepping: bool = False, use_data_monitor: bool = False, init_robot: bool = True):
        self.system = system
        self.virtual_actuators: Optional[dict[str, VirtualActuator]] = None
        mp_ctx = MpContext(MP_CONTEXT_METHOD)
        self.tx_queue = mp_ctx.Queue(maxsize=100)
        self.rx_queue = mp_ctx.Queue(maxsize=100)
        self._initialized = False
        self._last_time_stepped = 0.0
        self._time_stepping = False
        self._comms_config = get_comms_manager().config

        for actuator in self.system.actuators_by_name.values():
            get_comms_manager().add_endpoint(actuator.config.endpoint)
        
        # Create the subprocess and make sure it starts up
        self.proc = FeatherSubProcess(
            step_target=self._proc_step, 
            name=f"virtual_{self.system.config.module_name}",
            operating_frequency=100.0,
            start_method=MP_CONTEXT_METHOD,
        ).start()
        exponential_timeout(timeout=2.0, await_true=self.proc.began_execution)
        self.proc.reraise_error(allow_no_error=True)
        assert self.proc.is_alive()

        self.initialize()
        if start_time_stepping:
            self.start_time_stepping()
        
        if init_robot:
            data_monitor_service_config = DataMonitorServiceConfig(
                can_message_monitor_enabled=True,
                can_message_monitor_buffer_size=100_000,
                can_message_monitor_flush_interval=5.0,
            )

            # Create the robot and initialize it
            robot_config = FeatherRobotConfig(
                version=Version("0.0.0"),
                set_atexit_handler=True,
                set_signal_handlers=True,
                enable_cans_during_find=False,
                logging_config=LoggingConfig(
                    console_level=CONSOLE_LOG_LEVEL,
                    disable_file_logging=True,
                    disable_console_logging=False,
                    log_init_info=False,
                ),
                comms_manager_config=None,
                data_monitor_service_config=data_monitor_service_config if use_data_monitor else None,
                battery_service_config=None,
                neck_system_config=None,
                torso_system_config=None,
                navigation_system_config=None,
                arms_system_config=None,
            )
            self.robot = FeatherRobot.__new__(FeatherRobot, robot_config)
            self.robot.simple_system = self.system
            FeatherRobot.__init__(self.robot, robot_config)
    
    def _create_virtual_actuator(self, actuator: Actuator) -> VirtualActuator:
        """Create a virtual actuator for the given actuator."""
        if isinstance(actuator, RobstrideMotor):
            hardstop = actuator.config.angle_range
            return VirtualRobstride(actuator.config.endpoint, actuator.config.id, actuator.config.version, hardstop)
        else:
            raise TypeError(f"Unknown actuator type: {type(actuator).__name__}")
    
    def _proc_step(self) -> None:
        """Step the virtual actuator system."""
        # Initialize logging in separate process so we can debug errors easier
        if not logging_initialized():
            init_logging(LoggingConfig(
                console_level=CONSOLE_LOG_LEVEL,
                disable_file_logging=True,
                disable_console_logging=False,
                log_init_info=False,
            ))
        
        if not is_comms_manager_initialized():
            initialize_comms_manager(self._comms_config)
        
        with try_log_exc(msg="Error in virtual actuator step", log_func=lambda level, msg: print(msg, flush=True), reraise=True):
            get_comms_manager().check_for_thread_error()

            if self._time_stepping:
                dt = timediff(self._last_time_stepped)
                for actuator in self.virtual_actuators.values():
                    actuator.step(dt)
                self._last_time_stepped = currtime()
            
            try:
                command = self.tx_queue.get(timeout=0.05)
            except MpQueueEmptyError:
                return
            
            if command[0] == VirtualCommands.Initialize:
                if self.virtual_actuators is not None:
                    for actuator in self.virtual_actuators.values():
                        actuator.close()
                self.virtual_actuators = {
                    name: self._create_virtual_actuator(act) for name, act in self.system.actuators_by_name.items()
                }

            elif command[0] == VirtualCommands.StepTime:
                for actuator in self.virtual_actuators.values():
                    actuator.step(command[1])

            elif command[0] == VirtualCommands.SetState:
                new_state = command[1]
                if isinstance(new_state, VirtualActuatorState):
                    for actuator in self.virtual_actuators.values():
                        actuator.state = new_state
                elif isinstance(new_state, dict):
                    for name, state in new_state.items():
                        self.virtual_actuators[name].state = state
                else:
                    raise TypeError(f"Invalid state type: {new_state.__class__.__name__}")
            
            elif command[0] == VirtualCommands.GetState:
                if command[1] is None:
                    self.rx_queue.put({name: actuator.state for name, actuator in self.virtual_actuators.items()})
                else:
                    self.rx_queue.put(self.virtual_actuators[command[1]].state)
            
            elif command[0] == VirtualCommands.UpdateTelemetry:
                name, updates = command[1], command[2]
                if name is None:
                    for name, actuator in self.virtual_actuators.items():
                        for param, value in updates.items():
                            actuator.state.telemetry.append(param, value, currtime())
                else:
                    for param, value in updates.items():
                        self.virtual_actuators[name].state.telemetry.append(param, value, currtime())
            
            elif command[0] == VirtualCommands.Ping:
                self.rx_queue.put(True)
            
            elif command[0] == VirtualCommands.StartTimeStepping:
                self._time_stepping = True
            
            elif command[0] == VirtualCommands.StopTimeStepping:
                self._time_stepping = False
            
            else:
                raise TypeError(f"Invalid command type: {type(command).__name__}")
    
    def initialize(self) -> None:
        """Send a command to initialize the virtual actuator system, then wait until it's completed."""
        self.tx_queue.put((VirtualCommands.Initialize,))
        self.get_full_state(timeout=3.0)

    def step_time(self, dt: float, block: bool = True) -> None:
        """Send a command to step the virtual actuator system by a given time. If ping is True, ping the system after 
           stepping to ensure the step has happened."""
        self.tx_queue.put((VirtualCommands.StepTime, dt))
        if block:
            self.ping()

    def set_state(self, state: Union[VirtualActuatorState, dict[str, VirtualActuatorState]]) -> None:
        """Set the state of the virtual actuator system. If a state, sets it for all actuators, otherwise a dict to 
           set it for specific actuators."""
        self.tx_queue.put((VirtualCommands.SetState, state))

    def get_full_state(self, timeout: float = 1.0) -> dict[str, Tuple[VirtualActuatorState, Actuator]]:
        """Get the full state of the virtual actuator system."""
        self.tx_queue.put((VirtualCommands.GetState, None))
        result = self.rx_queue.get(timeout=timeout)
        return {name: (state, self.system.actuators_by_name[name]) for name, state in result.items()}

    def get_motor_state(self, name: str, timeout: float = 1.0) -> Tuple[VirtualActuatorState, Actuator]:
        """Get the state of the given motor in the virtual actuator system."""
        self.tx_queue.put((VirtualCommands.GetState, name))
        return (self.rx_queue.get(timeout=timeout), self.system.actuators_by_name[name])
    
    def ping(self, timeout: float = 1.0) -> None:
        """Ping the virtual actuator system."""
        self.tx_queue.put((VirtualCommands.Ping,))
        self.rx_queue.get(timeout=timeout)
    
    def update_telemetry(self, name: Optional[str], updates: dict[TelemetryParameter, Any], block: bool = True) -> None:
        """Update the telemetry of the virtual actuator system. If a name is provided, update the telemetry of the 
           given actuator. If no name is provided, update the telemetry of all actuators."""
        self.tx_queue.put((VirtualCommands.UpdateTelemetry, name, updates))
        if block:
            self.ping()

    def start_time_stepping(self, block: bool = True) -> None:
        """Start time stepping the virtual actuator system."""
        self.tx_queue.put((VirtualCommands.StartTimeStepping,))
        if block:
            self.ping()
    
    def stop_time_stepping(self, block: bool = True) -> None:
        """Stop time stepping the virtual actuator system."""
        self.tx_queue.put((VirtualCommands.StopTimeStepping,))
        if block:
            self.ping()

    def close(self) -> None:
        """Close the virtual actuator system."""
        self.system.abort()
        self.proc.terminate(block=True, timeout=1.0)



class FullRobotTestSystemConfig(ActuatorSystemConfig):
    """Test-only config wrapping all three system configs."""
    module_name: str = PyDField(default="full_robot_test")
    neck_config: NeckSystemConfig
    swerve_config: NavigationSystemConfig
    arms_config: ArmsSystemConfig


class FullRobotTestSystem(ActuatorSystem[FullRobotTestSystemConfig]):
    """Test-only composite system combining neck, swerve, and arms for a single VirtualActuatorSystem."""

    neck_system: NeckSystem
    swerve_system: NavigationSystem
    arms_system: ArmsSystem

    def __init__(self, config: FullRobotTestSystemConfig):
        super().__init__(config)
        self.neck_system = create_from_config(NeckSystem, config.neck_config)
        self.swerve_system = create_from_config(NavigationSystem, config.swerve_config)
        self.arms_system = create_from_config(ArmsSystem, config.arms_config)

    def _initialize(self, allow_load: bool = False) -> None:
        self.is_initialized = True

    def recalibrate(self, allow_load: bool = False) -> None:
        raise NotImplementedError("Shouldn't be called")
