from feathersdk.comms import get_comms_manager, CanSocketResult, TcpSocketResult, SocketResultType
from feathersdk.utils.feathertypes import TYPE_CHECKING, Callable
from feathersdk.robot.actuators.robstride.message_handler import handle_robstride_motor_message
from feathersdk.robot.actuators.realhand import handle_realhand_motor_message
from feathersdk.robot.actuators import RobstrideMotor, EZMotionMotor, Actuator, TActuatorConfig, RealHand


if TYPE_CHECKING:
    from feathersdk.robot.robot import FeatherRobot


class MessageRouter:
    """Helps to route socket messages to the appropriate handlers.
    
    CommsManager should have already been initialized before this class is instantiated. This will set up the callbacks
    for the CommsManager to route messages to the appropriate handlers.
    """
    actuators_by_id: dict[int, Actuator[TActuatorConfig]]
    """A dictionary of actuators keyed by their unique identifier to help functions route messages to actuators."""

    def __init__(self, robot: 'FeatherRobot'):
        self.actuators_by_id = robot.actuators_by_id

        self._can_callback = self._determine_can_callback()
        self._tcp_callback = self._determine_tcp_callback()
        get_comms_manager().add_callback(self._on_socket_result)
    
    def _on_socket_result(self, result: SocketResultType) -> None:
        """Callback to handle incoming socket messages."""
        if isinstance(result, CanSocketResult):
            self._can_callback(result)
        elif isinstance(result, TcpSocketResult):
            self._tcp_callback(result)
        else:
            raise NotImplementedError(f"Unhandled message type: {type(result).__name__}")

    def _determine_can_callback(self) -> Callable[[CanSocketResult], None]:
        """Determine the callback function for CAN messages."""
        act_types = set(type(a) for a in self.actuators_by_id.values())

        if len(act_types) == 0:
            return self._on_result_no_actuators

        if act_types.issubset({RobstrideMotor, EZMotionMotor, RealHand}):
            return self._on_can_only_robstride_motors
        
        raise NotImplementedError(f"Unknown actuator types to determine message routing function: {act_types}")

    def _determine_tcp_callback(self) -> Callable[[TcpSocketResult], None]:
        """Determine the callback function for CAN messages."""
        act_types = set(type(a) for a in self.actuators_by_id.values())

        if len(act_types) == 0:
            return self._on_result_no_actuators
        
        raise NotImplementedError(f"Unknown actuator types to determine message routing function: {act_types}")

    def _determine_tcp_callback(self) -> Callable[[TcpSocketResult], None]:
        """Determine the callback function for TCP messages."""
        return self._on_tcp_raise_not_implemented
    
    def _on_tcp_raise_not_implemented(self, result: TcpSocketResult) -> None:
        """Callback to raise an error for TCP messages."""
        raise NotImplementedError(f"TCP message handling not implemented")
    
    def _on_can_only_robstride_motors(self, result: CanSocketResult) -> None:
        """Callback to handle incoming CAN messages for Robstride motors."""
        if result.is_extended_can():
            handle_robstride_motor_message(self, result)
        else:
            handle_realhand_motor_message(self, result)
    
    def _on_result_no_actuators(self, result: SocketResultType) -> None:
        """Callback to raise an error for messages with no actuators."""
        raise ValueError("No actuators to route message to")
