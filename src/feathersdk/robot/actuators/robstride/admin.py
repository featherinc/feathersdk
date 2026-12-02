from feathersdk.utils.feathertypes import TYPE_CHECKING
from feathersdk.quill_defs.python_qdefs.robstride_qdef import (
    RobBeginFlashPayload, RobEndFlashPayload, RobFlashDataPayload, RobFlashFileInfoPayload, RobSetIdPayload,
    RobOperation, ROB_PARAMS,
)
from feathersdk.quill_defs.python_qdefs.teensy_commands_qdef import MAX_NUM_ACTUATORS, TeensyCommandOpcode
from feathersdk.logging import info
from feathersdk.utils import exponential_timeout

if TYPE_CHECKING:
    from .robstride_motor import RobstrideMotor


# The location in firmware file where the version number is stored.
_BIN_VERSION_LOC = 2062


class RobstrideAdminControl:
    """Used to perform administrative tasks on a Robstride motor. EG: setting motor's ID, flashing firmware, etc."""

    def __init__(self, motor: 'RobstrideMotor'):
        self.motor = motor
    
    def set_id(self, new_id: int) -> None:
        """Set a new ID on the motor. Make sure it doesn't clash with any other motor's ID! This motor will no longer 
           work after setting and you'll have to rebuild the motor object."""
        if isinstance(new_id, bool) or not isinstance(new_id, int) or new_id < 0 or new_id >= MAX_NUM_ACTUATORS:
            raise ValueError(f"Motor id {new_id!r} is outside range [0, {MAX_NUM_ACTUATORS - 1}]")
        if new_id == self.motor.id:
            return

        payload = RobSetIdPayload._STRUCT.pack(self.motor.id, self.motor.config.endpoint, new_id)
        self.motor.comms.send_teensy_message(TeensyCommandOpcode.CMD_ROB_SET_ID, payload, block=True, timeout=0.4)
    
    def flash_firmware(self, firmware_path: str, force_flash: bool = False, progressbar: bool = False) -> bool:
        """Flash firmware from a .bin file to the motor.
        
        Args:
            firmware_path: The path to the firmware file to flash.
            force_flash: If True, flash the firmware even if the motor's current firmware version matches the new 
                firmware version.
            progressbar: If True, show a progress bar for the flash operation. Requires tqdm library to be installed.
        
        Returns:
            True if the firmware was flashed successfully, False if the firmware was already at the correct version
            and thus flashing was skipped.
        """
        # Check the motor's current firmware version
        version_vals = tuple(map(int, self.motor.get_firmware_version().split(".")))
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
            return False
        
        info(f"Flashing new firmware version: {'.'.join(map(str, bin_version[3:-1]))}")

        # Check the file size and calculate the number of packets we will send
        file_size = len(firmware_data)
        if file_size == 0:
            raise ValueError("Firmware file is empty")
        if file_size >= 0x80001:  # 512KB + 1
            raise ValueError(f"Firmware file too large: {file_size} bytes (max 512KB)")
        
        num_packets = (file_size + 7) // 8  # 8 bytes per packet
        info(f"Read firmware file: {firmware_path} - size: {file_size} bytes, will send {num_packets} CAN packets")

        # Get the device ID of the motor. Stored as a big-endian integer of the 8 CAN data bytes.
        device_id = self.motor.read_device_id(block=True)
        assert device_id is not None, "Returned before reading device ID"
        info(f"Got motor Device ID: {device_id}")

        motor_id = self.motor.id
        can_bus = self.motor.config.endpoint

        # Each send blocks until the Teensy has seen the motor's reply (or reports a timeout).
        def _flash_send(opcode: TeensyCommandOpcode, rob_op: RobOperation, payload: bytes, timeout: float) -> None:
            start_time = self.motor.telemetry.get_latest_timestamp(ROB_PARAMS.FLASH_INFO, default=0.0)
            self.motor.comms.send_teensy_message(opcode, payload, block=True, timeout=timeout)

            _chk = lambda: self.motor.telemetry.get_latest_timestamp(ROB_PARAMS.FLASH_INFO, default=start_time) > start_time
            msg = f"Flash command {opcode.name} received no response"
            exponential_timeout(timeout, await_true=_chk, start_delay=0.001, msg=msg)

            resp = self.motor.telemetry.get_latest_value(ROB_PARAMS.FLASH_INFO, default=RobOperation.DISABLE.value)
            if resp != rob_op:
                raise ValueError(f"Flash cmd {opcode.name} received bad response: {resp} != {rob_op.name}")

        # Send the BeginFlash command. The motor can take several seconds to enter the bootloader.
        info(f"Sending BeginFlash command...")
        payload = RobBeginFlashPayload._STRUCT.pack(motor_id, can_bus, *int(device_id).to_bytes(8, "big"))
        _flash_send(TeensyCommandOpcode.CMD_ROB_BEGIN_FLASH, RobOperation.BEGIN_FLASH, payload, 12.0)

        # Send the FileInfo command.
        info(f"BeginFlash command sent successfully, sending file info...")
        payload = RobFlashFileInfoPayload._STRUCT.pack(motor_id, can_bus, file_size, num_packets)
        _flash_send(TeensyCommandOpcode.CMD_ROB_FLASH_FILE_INFO, RobOperation.FLASH_FILE_INFO, payload, 2.0)

        # Send the file data packets.
        info(f"Sending {num_packets} file data packets...")
        if progressbar:
            from tqdm import tqdm
            it_ = tqdm(range(num_packets))
        else:
            it_ = range(num_packets)
        
        for i in it_:
            # Get the next 8 bytes of the firmware data, and pad with 0xff if necessary.
            data = firmware_data[i * 8:(i + 1) * 8]
            if len(data) != 8:
                assert i == num_packets - 1, f"bad num bytes: {i} != {num_packets - 1}, {len(data)} != 8"
                data += bytes([0xff] * (8 - len(data)))

            # Teensy splits packet_index into the CAN extra byte and host byte.
            payload = RobFlashDataPayload._STRUCT.pack(motor_id, can_bus, i, *data)
            _flash_send(TeensyCommandOpcode.CMD_ROB_FLASH_DATA, RobOperation.FLASH_DATA, payload, 2.0)

        # Send the EndFlash command.
        info(f"File data packets sent successfully, sending EndFlash command...")
        payload = RobEndFlashPayload._STRUCT.pack(motor_id, can_bus, num_packets)
        _flash_send(TeensyCommandOpcode.CMD_ROB_END_FLASH, RobOperation.END_FLASH, payload, 2.0)

        info(f"Firmware flash completed!")
        return True
