import socket
import struct
import argparse

from feathersdk.logging import info, CRITICAL, ERROR, warning
from feathersdk.robot.robot import FeatherRobot, initialize_feather_system
from feathersdk.utils import try_log_exc
from feathersdk.utils.feathertypes import Optional, Union, Path, Tuple
from feathersdk.utils.constants import get_feather_server_ip, get_feather_server_port
from .api import INSTRUCTION_HANDLERS, FeatherAPIInstruction
from feathersdk.utils.exceptions import format_exc


class FeatherServer:
    """Server that controls the FeatherRobot and communicates with the client when using process isolation.
    
    Args:
        host: The host to bind the server to.
        port: The port to bind the server to.
        config_path: The config or path to the config for the FeatherRobot.
    """

    def __init__(self, host: str, port: int, config_path: Union[Path, str]):
        self.host = host
        self.port = port
        self.running = True

        self.robot = initialize_feather_system(config_path)

        # Only listen for connections after the robot is initialized.
        self.socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        self.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.socket.bind((self.host, self.port))
        self.socket.listen(1)

        self.serve_forever()

    @try_log_exc(msg="Error in FeatherServer.serve_forever()", reraise=True, log_level=ERROR)
    def serve_forever(self):
        """Start and block until the server is stopped."""
        info(f"FeatherServer started, serving on {self.host}:{self.port}")

        while self.running:
            try:
                conn, _ = self.socket.accept()
                info(f"New connection from client: {conn.getpeername()}")
            except OSError:  # TODO: figure out what errors can occur here and what we want to do about them
                warning(f"Error accepting connection: {format_exc()}")
                continue

            # Handle continuous communication with the client until the connection is closed
            try:
                with conn:
                    while True:
                        inst, data = recv_message(conn)
                        if inst not in INSTRUCTION_HANDLERS:
                            send_message(conn, FeatherAPIInstruction.Error, f"Unknown instruction: {inst}")
                            continue
                        
                        try:
                            response = INSTRUCTION_HANDLERS[inst](self, data)
                        except Exception:
                            send_message(conn, FeatherAPIInstruction.Error, format_exc())
                            continue
                        
                        send_message(conn, inst, response)
            except ConnectionError:
                info("Connection closed by client")
                conn.close()
                continue

    def __del__(self):
        self.socket.close()


def send_message(conn: socket.socket, instruction: FeatherAPIInstruction, data: Union[bytes, str]):
    """Send a response message to the connection."""
    data = data.encode("utf-8") if isinstance(data, str) else data
    conn.sendall(struct.pack(">II", instruction, len(data)) + data)


def recv_message(conn: socket.socket) -> Tuple[int, bytes]:
    """Receive a message from the connection. Returns (instruction, data).
    
    Raises:
        ConnectionError: If the connection is closed unexpectedly.
    """
    header = _recv_exactly(conn, 8)
    if header is None:
        raise ConnectionError("Server closed connection unexpectedly")
    
    instruction, length = struct.unpack(">II", header)
    data = _recv_exactly(conn, length)
    if data is None:
        raise ConnectionError("Server closed connection unexpectedly")
    
    return instruction, data


def _recv_exactly(conn: socket.socket, n: int) -> Optional[bytes]:
    """Receive exactly n bytes from the connection."""
    buf = b""
    while len(buf) < n:
        chunk = conn.recv(n - len(buf))
        if not chunk:
            return None
        buf += chunk
    return buf


def start_feather_server(host: str, port: int, config_path: Union[Path, str]) -> None:
    """Start the FeatherServer."""
    with try_log_exc(msg="Error creating FeatherServer", reraise=True, log_level=CRITICAL):
        server = FeatherServer(host, port, config_path)
    server.serve_forever()


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("config", type=str, required=True, help="Path to the config file for FeatherRobot.")
    parser.add_argument("--host", type=str, default=None, help="The IP address to bind the server to. If not provided, "
                                                               "will use the default server IP.")
    parser.add_argument("--port", type=int, default=None, help="The port to bind the server to. If not provided, will "
                                                               "use the default server port.")
    args = parser.parse_args()

    host = args.host if args.host is not None else get_feather_server_ip()
    port = args.port if args.port is not None else get_feather_server_port()
    start_feather_server(host, port, args.config)
