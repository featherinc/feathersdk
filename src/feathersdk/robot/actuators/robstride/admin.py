import numpy as np
from feathersdk.utils.feathertypes import Optional, Callable, Any, TYPE_CHECKING, Dict, Tuple
from feathersdk.comms import SocketResultType, MsgUIDType, CanSocketResult
from .params import RobstrideMotorMsg as MotorMsg, RobstrideRunMode, RPS, parse_robstride_can_id
from feathersdk.utils import timediff, currtime
from feathersdk.logging import info
import time
from feathersdk.utils.featherthreads import FeatherThreadLock

if TYPE_CHECKING:
    from .robstride_motor import RobstrideMotor


# The location in firmware file where the version number is stored.
_BIN_VERSION_LOC = 2062


def prepare_robstride_admin_command(func: Callable) -> Callable:
    """Decorator to make robstride admin function get their self lock before running, and set single message mode"""
    def wrapper(self: 'RobstrideAdminControl', *args: Any, **kwargs: Any) -> Any:
        with self.lock:
            old_host_id, self.motor.host_id = self.motor.host_id, self.main_host_id

            try:
                self.comms.register_single_msg_checker(self.ep, self._msg_checker)
                self.comms.set_single_message_mode(True)
                result = func(self, *args, **kwargs)
                self.comms.set_single_message_mode(False)
            finally:
                self.motor.host_id = old_host_id

            return result
    return wrapper


class RobstrideAdminControl:
    """Used to perform administrative tasks on a Robstride motor. EG: setting motor's ID, flashing firmware, etc."""

    def __init__(self, motor: 'RobstrideMotor'):
        self.motor, self.comms = motor, motor.comms
        self.motor_name, self.motor_id, self.version = motor.config.name, motor.config.id, motor.config.version

        self.main_host_id = 0xFD
        self.last_response = None
        self.lock = FeatherThreadLock(f"RobstrideAdminControl-{motor.config.name}")

        self._checking_op = MotorMsg.ReadParam  # Empty default
        self._checking_motor_id = None
    
    @property
    def ep(self) -> str:
        """Get the endpoint of the motor."""
        return self.motor.config.endpoint

    def _msg_checker(self, result: SocketResultType) -> Optional[MsgUIDType]:
        """Check the incomming message to see if it is a response to one of our commands"""
        if not isinstance(result, CanSocketResult) or not result.is_extended_can():
            return None
        
        msg_op, motor_id, host_id, extra_byte = parse_robstride_can_id(result.can_id)
        if msg_op == self._checking_op and motor_id == self._checking_motor_id and host_id == self.exp_host:
            self.last_response = result
            return MsgUIDType(self.motor.uid)
        
        return None

    def _send_await(self, exp_msg: MotorMsg, func: Callable, *args: Any, exp_id: Optional[int] = None, 
                    timeout: float = 1.0, exp_byte: int = 0, **kwargs: Any) -> SocketResultType:
        """Send a command (by calling func(*args, **kwargs)) and await a response."""
        if self.last_response is not None:
            raise RuntimeError(f"Called _send_await() while already processing a response: {self.last_response}")
        
        self.exp_host = self.main_host_id if exp_msg not in [MotorMsg.SetID, MotorMsg.GetDeviceId] else 0xFE
        self._checking_motor_id = exp_id if exp_id is not None else self.motor_id
        self._checking_op = exp_msg

        func(*args, **kwargs)

        start_time = currtime()
        while self.last_response is None:
            time.sleep(0.001)
            if timediff(start_time) > timeout:
                raise TimeoutError(f"Waiting for {exp_msg} response after {timediff(start_time)} seconds")
        time.sleep(0.01)  # Give the message a chance to be processed

        response, self.last_response = self.last_response, None

        sock_idx = self.comms._name_to_ep[self.ep].socket_idx
        assert len(self.comms._pending_msgs[sock_idx]) == 0, \
            f"Expected no pending messages on `{self.ep}`, got: {self.comms._pending_msgs[sock_idx]}"

        # Check we got a good response from the motor.
        msg_op, motor_id, host_id, e_byte = parse_robstride_can_id(response.can_id)
        assert msg_op == exp_msg and motor_id == self._checking_motor_id and host_id == self.exp_host, \
            f"Got bad {exp_msg} response: msg_op={msg_op} motor_id={motor_id} host_id={host_id}," \
            f" expected: {exp_msg} {self._checking_motor_id} {self.exp_host}"
        assert e_byte == exp_byte, f"Expected {exp_msg} extra byte {exp_byte}, got: {e_byte}. Data: {response.data}"

        return response
    
    @prepare_robstride_admin_command
    def set_id(self, new_id: int, timeout: float = 1.0) -> None:
        """Set a new ID on the motor. Make sure it doesn't clash with any other motor's ID!"""
        if new_id < 0 or new_id >= 0xFE:
            raise ValueError("Motor ID must be in range [0, 0xFD]")

        can_id = self.motor._msg_can_id(MotorMsg.SetID, host_id=self.main_host_id, e_byte=new_id)
        msg_args = [self.ep, True, can_id, bytes([0] * 8), MsgUIDType(new_id)]
        self._send_await(MotorMsg.GetDeviceId, self.motor.comms.cansend, *msg_args, exp_id=new_id, timeout=timeout)
        
        object.__setattr__(self.motor.config, "id", new_id)  # We allow this change even if frozen
        self.motor_id = new_id
    
    @prepare_robstride_admin_command
    def flash_firmware(self, firmware_path: str, force_flash: bool = False, progressbar: bool = False) -> None:
        """Flash firmware from a .bin file to the motor.
        
        Args:
            firmware_path: The path to the firmware file to flash.
            force_flash: If True, flash the firmware even if the motor's current firmware version matches the new 
                firmware version.
            progressbar: If True, show a progress bar for the flash operation. Requires tqdm library to be installed.
        """
        if progressbar:
            from tqdm import tqdm
        
        m_uid = MsgUIDType(self.motor.uid)

        # Check the motor's current firmware version
        version_vals = tuple(map(int, self._read_firmware_version().split(".")))
        info(f"Current firmware version: {'.'.join(map(str, version_vals))}")

        # Read in the firmware file and make sure it matches the motor version
        with open(firmware_path, 'rb') as f:
            firmware_data = f.read()
        bin_version = tuple(firmware_data[_BIN_VERSION_LOC:_BIN_VERSION_LOC + 8])

        assert bin_version[:3] == (0, 0, ord('V')) and bin_version[-1] == 7, \
            f"Invalid firmware file version format in {(_BIN_VERSION_LOC, _BIN_VERSION_LOC + 8)}: {bin_version}"
        assert version_vals[0:2] == bin_version[3:5], \
            f"Firmware file version \"{'.'.join(map(str, bin_version[3:5]))}\"" \
            f" does not match motor version \"{'.'.join(map(str, version_vals[0:2]))}\""
        
        if not force_flash and version_vals == bin_version[3:-1]:
            info(f"Firmware version {'.'.join(map(str, bin_version[3:-1]))} already matches motor version "
                 f"{'.'.join(map(str, version_vals))}, skipping flash")
            return
        
        info(f"Flashing new firmware version: {'.'.join(map(str, bin_version[3:-1]))}")

        # Check the file size and calculate the number of packets we will send
        file_size = len(firmware_data)
        if file_size == 0:
            raise ValueError("Firmware file is empty")
        if file_size >= 0x80001:  # 512KB + 1
            raise ValueError(f"Firmware file too large: {file_size} bytes (max 512KB)")
        
        num_packets = (file_size + 7) // 8  # 8 bytes per packet
        info(f"Read firmware file: {firmware_path} - size: {file_size} bytes, will send {num_packets} CAN packets")

        # Get the device ID of the motor
        self._send_await(MotorMsg.GetDeviceId, self.motor.get_device_id)
        device_id = self.motor.get_param(RPS.device_id)
        assert device_id is not None, "Failed to get device ID"
        info(f"Got motor Device ID: {device_id}")

        # Send the BeginFlash command.
        info(f"Sending BeginFlash command...")
        can_id = self.motor._msg_can_id(MotorMsg.BeginFlash, self.main_host_id)
        msg_args = [self.ep, True, can_id, device_id.to_bytes(8, "big"), m_uid]
        self._send_await(MotorMsg.BeginFlash, self.comms.cansend, *msg_args, timeout=10.0)

        # Send the FileInfo command.
        info(f"BeginFlash command sent successfully, sending file info...")
        can_id = self.motor._msg_can_id(MotorMsg.FlashFileInfo, self.main_host_id)
        data = file_size.to_bytes(4, "little") + num_packets.to_bytes(4, "little")
        self._send_await(MotorMsg.FlashFileInfo, self.comms.cansend, self.ep, True, can_id, data, m_uid)

        # Send the file data packets.
        info(f"Sending {num_packets} file data packets...")
        if progressbar:
            it_ = tqdm(range(num_packets))
        else:
            it_ = range(num_packets)
        
        for i in it_:
            # Get the next 8 bytes of the firmware data, and pad with 0xff if necessary.
            data = firmware_data[i * 8:(i + 1) * 8]
            if len(data) != 8:
                assert i == num_packets - 1, f"bad num bytes: {i} != {num_packets - 1}, {len(data)} != 8"
                data += bytes([0xff] * (8 - len(data)))
            
            idx_bytes = i.to_bytes(2, "big")  # Pack as big endian, but host/extra bytes are also reversed below
            can_id = self.motor._msg_can_id(MotorMsg.FlashData, idx_bytes[1:], e_byte=idx_bytes[0])
            self._send_await(MotorMsg.FlashData, self.comms.cansend, self.ep, True, can_id, data, m_uid)

        # Send the EndFlash command.
        info(f"File data packets sent successfully, sending EndFlash command...")
        can_id = self.motor._msg_can_id(MotorMsg.EndFlash, host_id=0x00)
        msg_args = [self.ep, True, can_id, num_packets.to_bytes(4, "little") + bytes([0] * 4), m_uid]
        self._send_await(MotorMsg.EndFlash, self.comms.cansend, *msg_args)

        info(f"Firmware flash completed!")
    
    @prepare_robstride_admin_command
    def get_limits(self) -> Dict[str, Tuple[float, float]]:
        """Get a dictionary of the (min, max) limits for each robstride param for this motor."""
        max_val = float('inf')
        params = {p.name: [None, None] for p in RPS if p.writable and issubclass(p.dtype, np.floating)}

        # Put into operation mode so we don't accidentally move the motor
        self._send_await(MotorMsg.MotorFeedback, self.motor.disable)
        self._send_await(MotorMsg.MotorFeedback, self.motor.set_run_mode, RobstrideRunMode.Operation)
        self._send_await(MotorMsg.ReadParam, self.motor.read_param, RPS.run_mode)
        assert self.motor.get_param(RPS.run_mode) == RobstrideRunMode.Operation

        for pname in params.keys():
            p = RPS.get_param_from_name(pname)
            info(f"Getting limits for {p.name}")

            for max_mult, idx in [(1, 1), (-1, 0)]:
                val = max_mult * max_val

                # Get bounded value. Use skip param checks since values will be out of range
                self.motor._skip_write_param_checks = True
                self._send_await(MotorMsg.MotorFeedback, self.motor.write_param, p, val, block=True)
                self.motor._skip_write_param_checks = False
                self._send_await(MotorMsg.ReadParam, self.motor.read_param, p)  # This will only return upon recv
                params[p.name][idx] = self.motor.get_param(p)
                
            # Reset to default
            default = p.default[self.version]
            self.motor._skip_write_param_checks = True
            self._send_await(MotorMsg.MotorFeedback, self.motor.write_param, p, default, block=True)
            self.motor._skip_write_param_checks = False
        
        return params
    
    @prepare_robstride_admin_command
    def read_current_firmware_version(self) -> str:
        """Read the current firmware version of the motor."""
        return self._read_firmware_version()
    
    def _read_firmware_version(self) -> str:
        """Helper method since we also call this for flashing"""
        can_id = self.motor._msg_can_id(MotorMsg.Disable, host_id=self.main_host_id)
        msg_args = [self.ep, True, can_id, b'\x00\xC4\x00\x00\x00\x00\x00\x00', MsgUIDType(self.motor.uid)]
        result = self._send_await(MotorMsg.MotorFeedback, self.comms.cansend, *msg_args)

        assert result.data[:3] == b'\x00\xC4V', f"Expected first three bytes b'\\x00\\xC4V', got: {result.data[:3]}"

        # The last byte looks like it's just always '7', also the case in firmware binaries. Guessing this command just
        # reads 8 consecutive bytes and that '7' is used for something else
        return f"{result.data[3]}.{result.data[4]}.{result.data[5]}.{result.data[6]}"
    
    @prepare_robstride_admin_command
    def write_all_param_defaults(self) -> None:
        """Write default values for all parameters to the motor. Will disable the motor and set operation mode first."""
        # Disable the motor and set operation mode to avoid accidentally moving it
        self._send_await(MotorMsg.MotorFeedback, self.motor.disable)
        self._send_await(MotorMsg.MotorFeedback, self.motor.set_run_mode, RobstrideRunMode.Operation)
        self._send_await(MotorMsg.ReadParam, self.motor.read_param, RPS.run_mode)
        assert self.motor.get_param(RPS.run_mode) == RobstrideRunMode.Operation

        for p in [p for p in RPS if p.writable]:
            self._send_await(MotorMsg.MotorFeedback, self.motor.write_param, p, p.default[self.version])


__constant_hash__ = [_BIN_VERSION_LOC]
