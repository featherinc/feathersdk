import contextlib
import sys
import numpy as np
from .can_system import is_can_link_enabled, get_can_links, get_iface_uid, get_can_link_bitrate, CanSystemError, \
    is_can_link_vcan
from .socketcan_tcp import _cansend, _tcpsend_modbus, _clear_all_sockets, _add_endpoint, _remove_endpoint, \
        _get_current_result_buffer_generator, SocketResultType, ErrorSocketResult, _ensure_lib, CanSocketResult, \
        _on_fork_reset
from feathersdk.logging import warning, debug, error, ERROR
from feathersdk.configs import Configurable, PyDFrozenBaseModel, PyDField

from feathersdk.utils.exceptions import make_exception_pickleable, try_log_exc, suppress, format_exc, transform_error
from feathersdk.utils.feathertypes import Optional, Callable, Union, Self, Generator, R, Literal, Any, TYPE_CHECKING, \
    Type
from feathersdk.utils import exponential_timeout, EventThrottler, EventOverloadError, Path, currtime_ns
from feathersdk.utils.featherthreads import FeatherThread, FeatherThreadLock, register_reset_system_function, FeatherThreadEvent
import canopen
import ctypes
from numpy.ctypeslib import as_array


if TYPE_CHECKING:
    from feathersdk.telemetry.data_monitor import ParquetDataMonitor


MsgUIDType = str
"""Type of the unique identifier of a message."""

SingleMsgCheckerFuncType = Callable[[SocketResultType], Optional[MsgUIDType]]
"""Type of a function that checks for expected responses in single message mode."""


class SocketCANLibError(Exception):
    """Error raised when the socketcan library returns a non-zero error code."""
    pass

class EndpointOverloadError(Exception):
    """Error raised when the CAN bus is overloaded."""
    pass

@make_exception_pickleable
class UnknownEndpointError(Exception):
    """Error raised when the interface is not an interface, or is not being tracked by CommsManager."""
    def __init__(self, *, endpoint: str, type: str):
        super().__init__(f"{type} \"{endpoint}\" is not being tracked by CommsManager")

class CommsManagerDisabledError(Exception):
    """Error raised when the comms manager is disabled."""

@make_exception_pickleable
class MissingMsgUIDError(Exception):
    """Error raised when a message UID is required but not provided."""
    def __init__(self):
        super().__init__(f"`uid` is required in single message mode")

@make_exception_pickleable
class PendingReceiveMessageError(Exception):
    """Error raised when a message is to be sent when we are awaiting a response in single message mode."""
    def __init__(self, *, uid: MsgUIDType):
        super().__init__(f"Message with UID \"{uid}\" is pending, cannot send more until response is received")


class CommsManagerConfig(PyDFrozenBaseModel):
    """Configuration for the comms manager."""
    max_can_rate: float = PyDField(default=3000.0, ge=1.0, le=3500.0)
    """The maximum messages per second that can be send on a CAN interface. If the rate is exceeded, an error will be 
       raised. See `EventThrottler` for more information."""
    can_leniency: float = PyDField(default=100.0, ge=1.0, le=1500.0)
    """The amount of leniency allowed when checking for CAN bus overload. We allow `max_can_rate / can_leniency` 
       messages to be sent in a burst before throttling occurs. See `EventThrottler` for more information."""
    max_ip_rate: float = PyDField(default=10000.0, ge=1.0, le=50000.0)
    """The maximum messages per second that can be send on an IP interface. If the rate is exceeded, an error will be 
       raised. See `EventThrottler` for more information."""
    ip_leniency: float = PyDField(default=1000.0, ge=1.0, le=1500.0)
    """The amount of leniency allowed when checking for IP bus overload. We allow `max_ip_rate / ip_leniency` 
       messages to be sent in a burst before throttling occurs. See `EventThrottler` for more information."""
    result_operating_frequency: float = PyDField(default=200.0, ge=1.0, le=1000.0)
    """The frequency at which the comms manager result processing thread will attempt to process results from the 
       socket result buffer."""
    await_thread_start_timeout: float = PyDField(default=1.0, ge=0.1, le=60.0)
    """The timeout in seconds to wait for the processing thread to start."""
    processing_toggle_timeout: float = PyDField(default=0.3, ge=0.01, le=3.0)
    """The timeout in seconds to wait for the processing thread to toggle processing when making changes to the
       processing state."""
    show_all_sdo_errors: bool = PyDField(default=False)
    """CANOpen often logs unneeded SDO messages, so we can disable them by default. Set to True to re-enable them."""
    disable: bool = PyDField(default=False)
    """Disable the comms manager. Used internally for clients talking to server to avoid duplicate comms manager."""
    DANGEROUS_disable_overload_checks: bool = PyDField(default=False)
    """Disable the overload checks for the comms manager. This is dangerous and should only be used for testing!"""


class Endpoint(PyDFrozenBaseModel):
    """An endpoint to send and receive messages from."""
    name: str = PyDField(min_length=1, max_length=255)
    """The name of the endpoint."""
    type: Literal["can", "ip"] = PyDField(default="can")
    """The type of the endpoint."""
    socket_idx: int
    """The socket index of the endpoint."""
    iface_uid: int
    """The unique identifier of the interface."""


class CanopenNetwork:
    """A CANopen network."""
    endpoint: str
    """The endpoint of the network."""
    network: canopen.Network
    """The CANopen network."""
    nodes: dict[int, canopen.Node]
    """All currently open canopen nodes on the network."""

    def __init__(self, endpoint: str, bitrate: int = 1_000_000) -> None:
        self.endpoint = endpoint
        self.network = canopen.Network()
        self.network.connect(channel=endpoint, interface="socketcan", bitrate=bitrate)
        self.nodes = {}

    def read(self, node_id: int, idx: int, subidx: Optional[int] = None) -> Any:
        """Read a CANopen value."""
        if node_id not in self.nodes:
            raise UnknownEndpointError(endpoint=f"{self.endpoint}:{node_id}", type="canopen node")
        
        if subidx is None:
            return self.nodes[node_id].sdo[idx].raw
        else:
            return self.nodes[node_id].sdo[idx][subidx].raw
    
    def write(self, node_id: int, value: int, idx: int, subidx: Optional[int] = None) -> None:
        """Write a CANopen value."""
        if node_id not in self.nodes:
            raise UnknownEndpointError(endpoint=f"{self.endpoint}:{node_id}", type="canopen node")
        
        if subidx is None:
            self.nodes[node_id].sdo[idx].raw = value
        else:
            self.nodes[node_id].sdo[idx][subidx].raw = value
    
    def add_node(self, node_id: int, obj_dict: Union[str, canopen.ObjectDictionary, None] = None) -> canopen.RemoteNode:
        """Add a CANopen node to the network. If the node already exists, returns the existing node."""
        if node_id not in self.nodes:
            obj_dict = str(obj_dict) if isinstance(obj_dict, Path) else obj_dict
            self.nodes[node_id] = self.network.add_node(node_id, obj_dict)
        return self.nodes[node_id]
    
    def remove_node(self, node_id: int) -> None:
        """Remove a CANopen node from the network."""
        if node_id not in self.nodes:
            raise UnknownEndpointError(endpoint=f"{self.endpoint}:{node_id}", type="canopen node")
        self.network.nodes[node_id].remove_network()
        del self.nodes[node_id]
    
    def disconnect(self) -> None:
        """Disconnect the network."""
        self.network.disconnect()


class _CommsManager(Configurable[CommsManagerConfig]):
    """Handles sending and receiving messages over CAN and TCP. Initialize with initialize_comms_manager().
    """
    __comms_lock: FeatherThreadLock = FeatherThreadLock("CommsManager")

    _can_message_monitor_recv: Optional['ParquetDataMonitor'] = None
    """The CAN message monitor for received messages. Will be set by the data monitor service if using."""
    _can_message_monitor_sent: Optional['ParquetDataMonitor'] = None
    """The CAN message monitor for sent messages. Will be set by the data monitor service if using."""
    _n_can_msg_cols: int
    """The number of columns in the CAN message data monitor (not including timestamp)."""

    def __init__(self: Self, config: CommsManagerConfig) -> None:
        super().__init__(config)

        if self.config.disable:
            return

        _ensure_lib()  # Make sure the library is loaded and compiled
        self.__init(start_handler_thread=True)
        register_reset_system_function(self.__on_system_reset)

        self._n_can_msg_cols = ctypes.sizeof(CanSocketResult)
    
    def __on_system_reset(self, forked: bool) -> None:
        """Reset the comms manager to empty initial state after system reset, and reset the lock."""
        self.__comms_lock = FeatherThreadLock("CommsManager")

        if forked:
            _ensure_lib()
            _on_fork_reset()
        else:
            _ensure_lib()
            _clear_all_sockets()
        
        self.__init(start_handler_thread=True)
    
    def _disable_comms_manager(self) -> None:
        """Disable the comms manager. You will no longer be able to send or receive messages."""
        if self.config.disable:
            return
        self.reset()
        object.__setattr__(self.config, "disable", True)
    
    def __init(self, start_handler_thread: bool) -> None:
        """Initialize the comms manager. Assumes you have the lock already."""
        self._callbacks: list[Callable[[SocketResultType], None]] = []

        self._name_to_ep: dict[str, Endpoint] = {}
        self._idx_to_ep: dict[int, Endpoint] = {}
        self._msg_loads: dict[int, EventThrottler] = {}
        self._canopen_networks: dict[str, CanopenNetwork] = {}

        self._pending_msgs: dict[int, set[MsgUIDType]] = {}
        self._single_msg_checkers: dict[int, SingleMsgCheckerFuncType] = {}
        self._in_single_msg_mode: bool = False
        self._post_setup_testing: bool = False

        # No CRITICAL logging messages in canopen 2.4.1, so this should disable all sdo.client/server messages.
        import logging
        sdo_level = logging.INFO if self.config.show_all_sdo_errors else logging.CRITICAL
        logging.getLogger("canopen.sdo.client").setLevel(sdo_level)
        logging.getLogger("canopen.sdo.server").setLevel(sdo_level)

        if start_handler_thread:
            self._toggle_processing = FeatherThreadEvent()
            self._processing_paused = False

            self.thread = FeatherThread(
                step_target=self._process_results, 
                run_once=False,
                name="CommsManager_ResultProcessor",
                on_abort=self.reset,  # Mainly to close canopen networks
                operating_frequency=self.config.result_operating_frequency,
                sleep_between_steps=True,
            ).start()

            exponential_timeout(self.config.await_thread_start_timeout, await_true=self.thread.is_alive)
    
    @contextlib.contextmanager
    def _pause_processing_and_lock(self) -> Generator[None, None, None]:
        """Context manager to pause processing of results from the socket result buffer, and acquire instance lock."""
        if self.config.disable:
            raise CommsManagerDisabledError("The comms manager is disabled")
        
        self.check_for_thread_error()

        def _toggle_processing(start_paused: bool) -> None:
            assert start_paused == self._processing_paused

            # If we are in the thread, we don't have to toggle processing and can just return
            if self.thread.is_current_thread():
                return False
            
            self._toggle_processing.set()

            with suppress(TimeoutError, AssertionError):
                exponential_timeout(self.config.processing_toggle_timeout, await_false=self._toggle_processing.is_set)
                assert start_paused != self._processing_paused
                return True
            
            self.check_for_thread_error()
            raise TimeoutError(f"Failed to toggle processing within {self.config.processing_toggle_timeout} seconds")

        toggled = False
        try:
            self.__comms_lock.__enter__()
            toggled = _toggle_processing(False)
            yield
        finally:
            if toggled:
                _toggle_processing(True)
            self.__comms_lock.__exit__(None, None, None)
    
    def _set_post_setup_testing(self) -> None:
        with self._pause_processing_and_lock():
            self._post_setup_testing = True

    def reset(self) -> Self:
        """Reset the comms manager to empty initial state."""
        with self._pause_processing_and_lock():
            _ensure_lib()
            for network in self._canopen_networks.values():
                network.disconnect()
            _clear_all_sockets()
            self.__init(start_handler_thread=False)
        return self
    
    def set_single_message_mode(self, single_message_mode: bool) -> None:
        """Set comms manager to single message mode, in which only one message can be sent to any motor at a time."""
        with self._pause_processing_and_lock():
            self._in_single_msg_mode = single_message_mode
    
    def add_endpoint(
        self, 
        endpoint: Union[str, list[str]], 
        type: Optional[Literal["can", "ip", "canopen"]] = None,
        bitrate: int = 1_000_000,
    ) -> None:
        """Add an endpoint to the comms manager.

        If the endpoint already exists, does nothing. If the endpoing is a CAN interface, it must already be enabled.
        
        Args:
            endpoint: The endpoint to add. Can be a single endpoint or a list of endpoints. If CAN endpoint, then it
                must already be enabled/up.
            type: The type of the endpoint. If not provided, will be inferred from the endpoint name.
            bitrate: The bitrate to set for the endpoint. Only used for CAN interfaces, ignored for IP interfaces.
        
        Raises:
            CanSystemError: If the endpoint is a CAN interface and it is not enabled, or has the wrong bitrate.
            SCTError: If an error occurs while adding the endpoint within the socketcan_tcp library.
        """
        if isinstance(endpoint, str):
            endpoint = [endpoint]
        
        with self._pause_processing_and_lock():
            for ep in endpoint:
                # Check to make sure the endpoint exists and has correct bitrate if it is a CAN interface
                if type is None or type in ["can", "canopen"]:
                    links = get_can_links()
                    type = type if type is not None else "can" if ep in links or 'can' in ep else "ip"

                    if type in ["can", "canopen"]:
                        if ep not in links or not is_can_link_enabled(links[ep]):
                            raise CanSystemError(f"CAN iface \"{ep}\" is not enabled")
                        if not is_can_link_vcan(links[ep]):  # Check bitrate for CANs, not vCANs
                            rate = get_can_link_bitrate(links[ep])
                            if rate != bitrate:
                                raise CanSystemError(f"CAN iface \"{ep}\" has wrong bitrate: {rate} != {bitrate}")

                # Add the endpoint to the comms manager if it doesn't exist already
                if ep not in self._name_to_ep:
                    added_ep = _add_endpoint(ep)
                    uid = get_iface_uid(ep, type)

                    et = "can" if type in ["can", "canopen"] else "ip"
                    self._name_to_ep[ep] = Endpoint(name=ep, type=et, socket_idx=added_ep, iface_uid=uid)
                    self._idx_to_ep[added_ep] = self._name_to_ep[ep]

                    max_rate = self.config.max_can_rate if type in ["can", "canopen"] else self.config.max_ip_rate
                    leniency = self.config.can_leniency if type in ["can", "canopen"] else self.config.ip_leniency
                    self._msg_loads[added_ep] = EventThrottler(max_rate, leniency)
                
                if type == "canopen" and ep not in self._canopen_networks:
                    self._canopen_networks[ep] = CanopenNetwork(ep, bitrate=1_000_000)

    def remove_endpoint(self, endpoint: Union[str, list[str]]) -> None:
        """Remove an endpoint from the comms manager."""
        if isinstance(endpoint, str):
            endpoint = [endpoint]

        with self._pause_processing_and_lock():
            for ep in endpoint:
                if ep not in self._name_to_ep:
                    raise UnknownEndpointError(endpoint=ep, type="can")
                
                socket_idx = self._name_to_ep[ep].socket_idx
                del self._name_to_ep[ep]
                del self._idx_to_ep[socket_idx]
                del self._msg_loads[socket_idx]

                if ep in self._canopen_networks:
                    self._canopen_networks[ep].disconnect()
                    del self._canopen_networks[ep]
                
                _remove_endpoint(socket_idx)
    
    def add_canopen_node(
        self, endpoint: str, node_id: int, obj_dict: Union[str, canopen.ObjectDictionary, None] = None
    ) -> canopen.RemoteNode:
        """Add a CANopen node to an open CANopen network.

        If the node already exists, returns the existing node.
        
        Args:
            endpoint: The endpoint to add the node to.
            node_id: The node ID to add.
            obj_dict: The object dictionary to use for the node. Can be string path to an EDS file, or a 
                canopen.ObjectDictionary object, or None to not use an object dictionary.

        Returns:
            The remote node that was added.
        """
        if endpoint not in self._canopen_networks:
            self._canopen_networks[endpoint] = CanopenNetwork(endpoint, bitrate=1_000_000)
        return self._canopen_networks[endpoint].add_node(node_id, obj_dict)
    
    def remove_canopen_node(self, endpoint: str, node_id: int) -> None:
        """Remove a CANopen node from an open CANopen network.
        
        Args:
            endpoint: The endpoint to remove the node from.
            node_id: The node ID to remove.
        """
        if endpoint not in self._canopen_networks:
            raise UnknownEndpointError(endpoint=endpoint, type="canopen network")
        self._canopen_networks[endpoint].remove_node(node_id)

        if len(self._canopen_networks[endpoint].nodes) == 0:
            self._canopen_networks[endpoint].disconnect()
            del self._canopen_networks[endpoint]
    
    def add_callback(self, callback: Callable[[SocketResultType], None]) -> None:
        """Add a callback to be called for each message. Does nothing if the callback is already registered."""
        with self._pause_processing_and_lock():
            if callback not in self._callbacks:
                self._callbacks.append(callback)
    
    def remove_callback(self, callback: Callable[[SocketResultType], None]) -> None:
        """Remove a callback from being called for each message. Does nothing if the callback is not registered."""
        with self._pause_processing_and_lock():
            if callback in self._callbacks:
                self._callbacks.remove(callback)
    
    def register_single_msg_checker(self, endpoint: str, func: SingleMsgCheckerFuncType) -> None:
        """Register a function to check for expected responses in single message mode.
        
        Args:
            endpoint: The endpoint to register the checker for. Will overwrite any existing checker for this endpoint.
            func: A function that takes a SocketResult and returns a string unique to the message,
                or None if the message is not expected and should be ignored.
        """
        with self._pause_processing_and_lock():
            if endpoint not in self._name_to_ep:
                raise UnknownEndpointError(endpoint=endpoint, type="can")
            self._single_msg_checkers[self._name_to_ep[endpoint].socket_idx] = func
            self._pending_msgs[self._name_to_ep[endpoint].socket_idx] = set()
    
    def __main_callback(self, result: SocketResultType, socket_idx: int) -> None:
        """Calls all single_message_mode checkers and calls all callbacks."""
        if isinstance(result, ErrorSocketResult):
            error(f"Error in comms manager callback: {result.err_type} - {result.err_msg}")
            return
        
        # Add in the socket index and socket name to the result
        result.socket_idx = socket_idx
        result.socket_name = self._idx_to_ep[socket_idx].name
        
        # Check for expected responses in single message mode.
        if self._in_single_msg_mode:
            if socket_idx in self._pending_msgs:
                if socket_idx not in self._single_msg_checkers:
                    debug(f"No single message checker registered for socket {socket_idx}")
                try:
                    res = self._single_msg_checkers[socket_idx](result)
                    if isinstance(res, MsgUIDType):
                        self._pending_msgs[socket_idx].discard(res)
                    elif res is not None:
                        warning(f"Expected MsgUIDType or None, got {type(res)} for socket {socket_idx}")
                except Exception:
                    warning(f"Error in single message checker for socket {socket_idx}: {format_exc()}")
            else:
                warning(f"No pending messages registered for socket {socket_idx}")
        
        # Add the message to the CAN message monitor if it is enabled
        # We add the timestamp normally, then do a direct memory copy of the full result to speed up the append.
        if self._can_message_monitor_recv is not None:
            p = ctypes.cast(ctypes.byref(result), ctypes.POINTER(ctypes.c_uint8 * self._n_can_msg_cols))
            self._can_message_monitor_recv.append([as_array(p.contents)])

        for callback in self._callbacks:
            callback(result)
    
    def _process_results(self) -> None:
        """Process all results from the socket result buffer."""
        if self._toggle_processing.is_set():
            self._processing_paused = not self._processing_paused
            self._toggle_processing.clear()
        
        if self._processing_paused:
            return
        
        for name, ep in self._name_to_ep.items():
            for get_error in [False, True]:
                for result in _get_current_result_buffer_generator(ep.socket_idx, get_error=get_error):
                    with try_log_exc(f"Failed comms manager result callback for endpoint \"{name}\"", log_level=ERROR):
                        self.__main_callback(result, ep.socket_idx)
            
    def cansend(self, endpoint: str, extended: bool, can_id: int, data: bytes, uid: Optional[MsgUIDType] = None) -> None:
        """Send a CAN message.
        
        Args:
            endpoint: The endpoint to send the message on.
            extended: Whether the message is an extended (29-bit) CAN message, or a standard (11-bit) CAN message.
            can_id: The CAN ID of the message. Must be in the range [0-0x1FFFFFFF] for extended, [0-0x7FF] for standard.
            data: The data to send in the message. Must be between 1 and 8 bytes long (inclusive).
            uid: The unique identifier of the message. Only needed in single message mode.
        """
        socket_idx = self._ensure_endpoint(endpoint).socket_idx

        # Make sure we are not in single message mode and have a pending message for this interface
        if self._in_single_msg_mode:
            if socket_idx not in self._pending_msgs:
                self._pending_msgs[socket_idx] = set()
            if uid is None:
                raise MissingMsgUIDError()
            if not isinstance(uid, MsgUIDType):
                raise TypeError(f"Expected MsgUIDType for `uid`, got {type(uid).__name__}")
            if uid in self._pending_msgs[socket_idx]:
                raise PendingReceiveMessageError(uid=uid)
            
            # We are good to send this message, mark it as pending
            self._pending_msgs[socket_idx].add(uid)
        
        if not self.config.DANGEROUS_disable_overload_checks:
            with transform_error(EventOverloadError, EndpointOverloadError, f"Endpoint {endpoint} is overloaded"):
                self._msg_loads[socket_idx].new_event()
        
        # Add the message to the CAN message monitor if it is enabled
        if self._can_message_monitor_sent is not None:
            ts = currtime_ns()
            pad_data = data.ljust(8, b'\0')
            b_data = ts.to_bytes(8, sys.byteorder) + bytes([len(data)]) + can_id.to_bytes(4, sys.byteorder) + pad_data
            self._can_message_monitor_sent.append([np.frombuffer(b_data, dtype=np.uint8)])
    
        _cansend(socket_idx, extended, can_id, data)
    
    def cansend_await(
        self, 
        endpoint: str, 
        extended: bool, 
        can_id: int, 
        data: bytes, 
        uid: Optional[MsgUIDType], 
        detect_resp_func: Callable[[], Optional[R]], 
        attempts: int = 1, 
        timeout: float = 0.2
    ) -> R:
        """Send a CAN message and await a response.
        
        Args:
            endpoint: The endpoint to send the message on.
            extended: Whether the message is an extended (29-bit) CAN message, or a standard (11-bit) CAN message.
            can_id: The CAN ID of the message. Must be in the range [0-0x1FFFFFFF] for extended, [0-0x7FF] for standard.
            data: The data to send in the message. Must be 8 bytes long.
            uid: The unique identifier of the message. Only needed in single message mode. Set to None otherwise.
            detect_resp_func: A function that takes no arguments and when called, will return None if the message
                hasn't been received yet, or the expected return value if it has been received. Most likely, this will
                check a telemetry manager to see if we've received a response by looking at the most recent timestamp.
            attempts: The number of times to attempt the send, retrying if no response is detected. If > 1, then each 
                attempt will timeout after `timeout / attempts` seconds so the total is about `timeout` seconds.
            timeout: The total timeout for the send.
        """
        for _try in range(attempts):
            self.cansend(endpoint, extended, can_id, data, uid)
            with suppress(TimeoutError):
                return exponential_timeout(timeout / attempts, await_nonnull=detect_resp_func)
        raise TimeoutError(f"No response received after {attempts} attempts")
    
    def canopen_write(self, endpoint: str, node_id: int, value: int, idx: int, subidx: Optional[int] = None) -> None:
        """Write a CANopen value.
        
        Args:
            endpoint: The endpoint to write the value on.
            node_id: The canopen node ID to write the value to.
            value: The value to write.
            idx: The index to write the value to.
            subidx: The subindex to write the value to (if applicable).
        """
        self._ensure_endpoint(endpoint)
        self._canopen_networks[endpoint].write(node_id, value, idx, subidx)
    
    def canopen_read_await(self, endpoint: str, node_id: int, idx: int, subidx: Optional[int] = None) -> Any:
        """Read a CANopen value and await a response.
        
        Args:
            endpoint: The endpoint to read the value from.
            node_id: The canopen node ID to read the value from.
            idx: The index to read the value from.
            subidx: The subindex to read the value from (if applicable).

        Returns:
            The value read from the CANopen node.
        """
        self._ensure_endpoint(endpoint)
        return self._canopen_networks[endpoint].read(node_id, idx, subidx)

    def tcpsend_modbus(self, ip: str, tid: int, uid: int, fcode: int, reg_addr: int, reg_val: int) -> None:
        """Send a Modbus TCP message."""
        _tcpsend_modbus(self._name_to_ep[ip].socket_idx, tid, uid, fcode, reg_addr, reg_val)
    
    def is_running(self) -> bool:
        """Check if the comms manager is running."""
        return self.thread.is_alive()
    
    def check_for_thread_error(self) -> None:
        """Check for an error in the handler thread and raise an exception if one exists."""
        if self.thread.raised_error():
            self.thread.reraise_error()
    
    def _ensure_endpoint(self, endpoint: str) -> Endpoint:
        """Ensure an endpoint is added to the comms manager."""
        if endpoint not in self._name_to_ep:
            raise UnknownEndpointError(endpoint=endpoint, type="ensured")
        return self._name_to_ep[endpoint]


_COMMS_MANAGER_INSTANCE: Optional[_CommsManager] = None
"""The singleton instance of the comms manager."""


def initialize_comms_manager(config: CommsManagerConfig) -> _CommsManager:
    """Initialize the CommsManager. Should only be called once."""
    global _COMMS_MANAGER_INSTANCE
    if _COMMS_MANAGER_INSTANCE is not None:
        raise RuntimeError("CommsManager already initialized")
    _COMMS_MANAGER_INSTANCE = _CommsManager(config)
    return _COMMS_MANAGER_INSTANCE


def get_comms_manager() -> _CommsManager:
    """Get the CommsManager instance. Should only be called after initialize_comms_manager has been called."""
    global _COMMS_MANAGER_INSTANCE
    if _COMMS_MANAGER_INSTANCE is None:
        raise RuntimeError("CommsManager not initialized")
    return _COMMS_MANAGER_INSTANCE


def is_comms_manager_initialized() -> bool:
    """Check if the CommsManager is initialized."""
    global _COMMS_MANAGER_INSTANCE
    return _COMMS_MANAGER_INSTANCE is not None


CommsManagerType = Type[_CommsManager]
"""Type of the CommsManager instance."""
