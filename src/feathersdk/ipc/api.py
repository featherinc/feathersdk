from feathersdk.utils.feathertypes import UniqueIntEnum, TYPE_CHECKING, Callable, Union, Any, MethodType, Type
import pickle
from feathersdk.robot.robot import FeatherRobot, FeatherRobotConfig
from feathersdk.utils.featherthreads import disable_executable_start
from feathersdk.robot.actuators import Actuator
from feathersdk.robot.robot_module import RobotModule
if TYPE_CHECKING:
    from feathersdk.ipc.server import FeatherServer
    from feathersdk.ipc.client import FeatherClient


class FeatherAPIInstruction(UniqueIntEnum):
    """Instructions for the FeatherAPI. Keep all values positive unless you change struct packing!"""
    Error = 0
    Echo = 1
    GetConfig = 2
    CallActuatorMethod = 3
    CallRobotModuleMethod = 4


def call_actuator_method_handler(server: "FeatherServer", data: bytes) -> bytes:
    """Handle a call to an actuator method."""
    act_id, attr, args, kwargs = pickle.loads(data)
    return pickle.dumps(getattr(server.robot.actuators_by_id[act_id], attr)(*args, **kwargs))


def call_robot_module_method_handler(server: "FeatherServer", data: bytes) -> bytes:
    """Handle a call to a robot module method."""
    module_name, method_name, args, kwargs = pickle.loads(data)
    return pickle.dumps(getattr(server.robot.modules[module_name], method_name)(*args, **kwargs))


INSTRUCTION_HANDLERS: dict[FeatherAPIInstruction, Callable[['FeatherServer', bytes], bytes]] = {
    FeatherAPIInstruction.Echo: lambda server, data: data,
    FeatherAPIInstruction.GetConfig: lambda server, data: pickle.dumps(server.robot.config),
    FeatherAPIInstruction.CallActuatorMethod: call_actuator_method_handler,
    FeatherAPIInstruction.CallRobotModuleMethod: call_robot_module_method_handler,
}
"""Maps instructions to functions that handle them. Handler functions take in the server and the data, and return the 
   response data. They should raise exceptions if they encounter an error, which the FeatherServer will catch and
   return an error response to the client."""


class FeatherAPIError(Exception):
    """Error raised when the client receives an error response from the server."""


_OLD_GETATTR_METHODS: dict[Type[Any], Callable[[Any], Any]] = {}
"""Maps classes to their old __getattribute__ methods. Used for unit tests to recover after testing ipc"""


def _recover_getattr_funcs() -> None:
    """Recover the __getattribute__ methods of all classes that were modified by _convert_to_client().
       Should only be used in testing!"""
    for cls, func in _OLD_GETATTR_METHODS.items():
        cls.__getattribute__ = func


def build_client_robot(config: FeatherRobotConfig, client: "FeatherClient") -> FeatherRobot:
    """Build a FeatherRobot instance for the client.
    
    This will initialize the robot instance as a client instead of a full robot controlling the physical robot.
    """
    with disable_executable_start():
        robot = FeatherRobot(config, _client=client)
    
    # We only update the __getattribute__ method on the class itself, not the instance. The instance's isn't used by
    # python. We also have to do it after doing all the _convert_to_client() calls since they need full getattr().
    type_getattr_funcs = {}
    for actuator in robot.actuators_by_id.values():
        type_getattr_funcs[type(actuator)] = _convert_to_client(actuator, client)
    for module in robot.modules.values():
        type_getattr_funcs[type(module)] = _convert_to_client(module, client)
    for cls, func in type_getattr_funcs.items():
        _OLD_GETATTR_METHODS[cls] = cls.__getattribute__
        cls.__getattribute__ = func
    
    return robot


KEEP_ATTRIBUTES = set(["config", "uid", "name", "has_dual_encoder", "PARAM_SET"])
"""Attributes that should be kept as-is on the client object."""


def _convert_to_client(obj: Union[Actuator, RobotModule], client: "FeatherClient") -> Callable[[Any], Any]:
    """Convert an object to a client object."""
    unkept_attrs = set()

    # Set all non-method attributes to None, and create new methods for the public methods.
    for attr in dir(obj):
        # Dunder attributes are not modified
        if attr.startswith("__") and attr.endswith("__"):
            continue

        attr_obj = getattr(obj, attr)

        # If this is a method, we either ignore it if private/protected, or we create a new method that sends the 
        # request to the server and waits for the response.
        if isinstance(attr_obj, MethodType):
            if attr.startswith("_"):
                unkept_attrs.add(attr)
                continue
            
            if isinstance(obj, Actuator):
                def _method(self, *args, bound_attr: str = attr, **kwargs) -> Any:
                    return pickle.loads(client._send_recv(
                        FeatherAPIInstruction.CallActuatorMethod,
                        pickle.dumps((obj.config.id, bound_attr, args, kwargs)),
                    ))
            elif isinstance(obj, RobotModule):
                def _method(self, *args, bound_attr: str = attr, **kwargs) -> Any:
                    return pickle.loads(client._send_recv(
                        FeatherAPIInstruction.CallRobotModuleMethod,
                        pickle.dumps((obj.config.module_name, bound_attr, args, kwargs)),
                    ))
            else:
                raise ValueError(f"Unimplemented conversion type: `{type(obj).__name__}`")

            setattr(obj, attr, MethodType(_method, obj))
        
        # Otherwise this is some kind of attribute. If it's a property, actuator, or a kept attribute, we keep it as-is.
        # Otherwise we set it to None and add it to the unkept attributes set to warn on getattr() later.
        else:
            if not isinstance(attr_obj, (property, Actuator)) and attr not in KEEP_ATTRIBUTES:
                setattr(obj, attr, None)
                unkept_attrs.add(attr)
    
    # Set the new __getattr__ method to only allow getting non-private methods.
    # NOTE: we have to set the __getattribute__ on the class itself, not the instance. The instance's isn't used
    def _getattribute(self, attr: str) -> Any:
        if attr in unkept_attrs:
            raise AttributeError(f"Cannot get attribute `{attr}` on client object")
        return object.__getattribute__(self, attr)
    return _getattribute
