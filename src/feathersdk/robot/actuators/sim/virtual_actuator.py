from feathersdk.configs import PyDBaseModel, PyDConfigDict
from feathersdk.utils.feathertypes import Generic, TypeVar, ABC, abstractmethod
from feathersdk.comms import get_comms_manager, get_can_links, SocketResultType

class VirtualActuatorState(PyDBaseModel):
    """State of a virtual actuator."""
    model_config = PyDConfigDict(arbitrary_types_allowed=True)


TVirtualActuatorState = TypeVar("TVirtualActuatorState", bound=VirtualActuatorState)


class VirtualActuator(ABC, Generic[TVirtualActuatorState]):
    """A virtual actuator."""
    state: TVirtualActuatorState
    """The state of the virtual actuator."""

    def __init__(self, iface: str, motor_id: int, state: TVirtualActuatorState) -> None:
        self.iface = iface
        self.motor_id = motor_id
        self.state = state

        self.comms = get_comms_manager()
        self.comms.add_callback(self.handle_message)
        if iface not in get_can_links().keys():
            raise ValueError(f"Invalid interface: \"{iface}\"")
        self.comms.add_endpoint(iface)

    @abstractmethod
    def step(self, dt: float) -> None:
        """Step the virtual actuator."""
        ...

    @abstractmethod
    def close(self) -> None:
        """Close the virtual actuator."""
        ...
    
    @abstractmethod
    def handle_message(self, result: SocketResultType) -> None:
        """Handle a message from the virtual actuator."""
        ...
