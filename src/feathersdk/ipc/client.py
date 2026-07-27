import socket
from .server import start_feather_server, recv_message, send_message
from .api import FeatherAPIInstruction, FeatherAPIError, build_client_robot
from feathersdk.utils.feathertypes import Optional, Union, Path
from feathersdk.utils import exponential_timeout, get_feather_server_ip, get_feather_server_port, FeatherSubProcess
import time
import pickle
from feathersdk.robot.robot import FeatherRobot, FeatherRobotConfig
from feathersdk.logging.log import info


class FeatherClient:
    """Client that communicates with the FeatherServer and controls the FeatherRobot.
    
    Args:
        host: The host to connect to.
        port: The port to connect to.
        msg_timeout: Max seconds to wait for a message to be received, or None for no limit (blocking).
    """

    robot: Optional[FeatherRobot]
    """The FeatherRobot instance. Function calls on actuators/systems will be communicated to the server. We
       periodically update the robot instance with the latest state from the server."""

    def __init__(self, host: str, port: int, msg_timeout: Optional[float] = None):
        self._host = host
        self._port = port
        self._msg_timeout = msg_timeout
        self._sock: Optional[socket.socket] = None
        self._server_proc: Optional[FeatherSubProcess] = None

        self.robot: Optional[FeatherRobot] = None

    def connect(self) -> 'FeatherClient':
        if self._server_proc is not None and self._server_proc.raised_error():
            raise RuntimeError(f"FeatherServer raised an error: {self._server_proc.get_error()}")

        info(f"Connecting to FeatherServer at {self._host}:{self._port}")
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)

        # Attempt to connect to the server
        try:
            self._sock.settimeout(3.0)
            self._sock.connect((self._host, self._port))
        except Exception as e:
            self._sock.close()
            raise

        # Set timeout for send/recv after connect (independent of connect timeout).
        self._sock.settimeout(self._msg_timeout)
        info(f"Successfully connected to FeatherServer at {self._host}:{self._port}")

        robot_config = pickle.loads(self._send_recv(FeatherAPIInstruction.GetConfig, ""))
        self.robot = build_client_robot(robot_config, self)
        return self

    def disconnect(self):
        if self._sock is not None:
            self._sock.close()
            self._sock = None
    
    def __del__(self):
        self.disconnect()
    
    def _send_recv(self, inst: FeatherAPIInstruction, data: Union[bytes, str]) -> bytes:
        if self._sock is None:
            raise RuntimeError("FeatherClient is not connected — call connect() first")
        if self._server_proc is not None and self._server_proc.raised_error():
            raise RuntimeError(f"FeatherServer raised an error: {self._server_proc.get_error()}")
        
        try:
            send_message(self._sock, inst, data)
            inst, data = recv_message(self._sock)

            if inst == FeatherAPIInstruction.Error:
                raise FeatherAPIError(data.decode("utf-8"))
            
            return data
        except ConnectionError:
            self.disconnect()
            raise
    
    def echo(self, data: str) -> str:
        """Debug function to echo back the data sent to the server."""
        return self._send_recv(FeatherAPIInstruction.Echo, data).decode("utf-8")


def initialize_feather_client(
    host: Optional[str] = None,
    port: Optional[int] = None,
    spawn_server_with_config: Optional[Union[Path, str]] = None,
    connect_timeout: Optional[float] = 120.0,
    msg_timeout: Optional[float] = 0.5,
) -> FeatherClient:
    """Create a FeatherClient, optionally spawning the server in a subprocess first.
    
    Args:
        host: The host to connect to. If not provided, will use the default server IP.
        port: The port to connect to. If not provided, will use the default server port.
        spawn_server_with_config: If None, it is assumed that the server is already running and the client will connect
            to it. Otherwise this should be the path to the config file for the FeatherRobot, and we will spawn the
            server in a subprocess.
        connect_timeout: Max seconds to wait to connect to the robot. If you are starting the server in a subprocess
            now, then this should be long enough to allow the server to initialize/calibrate the robot as we won't be
            able to connect until the robot is fully initialized.
        msg_timeout: Max seconds to wait for a message to be received, or None for no limit. Passed to `FeatherClient`.
    """
    host = host if host is not None else get_feather_server_ip()
    port = port if port is not None else get_feather_server_port()
    server_proc: Optional[FeatherSubProcess] = None

    if spawn_server_with_config is not None:
        server_proc = FeatherSubProcess(
            step_target=start_feather_server,
            args=(host, port, spawn_server_with_config),
            run_once=True,
            daemon=True,
        ).start()
        
    client = FeatherClient(host, port, msg_timeout=msg_timeout)
    client._server_proc = server_proc

    # Attempt to connect to the server
    def _try_connect():
        try:
            client.connect()
            return True
        except ConnectionRefusedError:
            if client._server_proc is not None and client._server_proc.raised_error():
                raise RuntimeError(f"FeatherServer raised an error: {client._server_proc.get_error()}")
            return False
    
    exponential_timeout(connect_timeout, await_true=_try_connect, max_delay=2.0, start_delay=0.1)

    return client
