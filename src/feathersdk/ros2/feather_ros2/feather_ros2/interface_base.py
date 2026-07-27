from feathersdk.utils.feathertypes import Callable, Any, Iterable, TYPE_CHECKING
from feathersdk.utils.featherthreads import FeatherThreadLock
from feathersdk.robot.actuators import Actuator, RobstrideMotor, EZMotionMotor

if TYPE_CHECKING:
    from .robot_node import FeatherRobotNode
    from .motors.robstride_motor_interface import RobstrideMotorInterface
    from .motors.ezmotion_motor_interface import EZMotionMotorInterface


class InterfaceBase:
    """Base class for all interfaces."""

    def __init__(self, node: 'FeatherRobotNode', namespace: str):
        self._node = node
        self._namespace = namespace
        self._lock = FeatherThreadLock(name=f'ros_{self.__class__.__name__}_{namespace}', timeout=0.3)

        self._services = []
        self._actuators = []
    
    def _register_service(self, service: Any, name: str, callback: Callable) -> None:
        def _cb(req, resp):
            try:
                with self._lock:
                    callback(req)
                    resp.success, resp.message = True, ''
            except Exception as exc:
                resp.success, resp.message = False, str(exc)
            
            return resp

        self._services.append(self._node.create_service(service, f'{self._namespace}/{name}', _cb))
    
    def _register_actuators(self, actuators: Iterable[Actuator]) -> None:
        for actuator in actuators:
            if isinstance(actuator, RobstrideMotor):
                self._actuators.append(RobstrideMotorInterface(self._node, actuator, self._namespace))
            elif isinstance(actuator, EZMotionMotor):
                self._actuators.append(EZMotionMotorInterface(self._node, actuator, self._namespace))
            else:
                raise ValueError(f'Unsupported actuator type: {type(actuator)}')
