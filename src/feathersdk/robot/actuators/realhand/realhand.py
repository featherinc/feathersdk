"""RealHand O6 dexterous hand driver for FeatherSDK.

Protocol (reverse-engineered from ``RealHand/core/can/real_hand_o6_can.py``):

* Standard (11-bit) CAN frames.
* Arbitration id is the hand id: ``0x27`` for the right hand, ``0x28`` for the left.
* ``data[0]`` is the "frame property" (the command/register), ``data[1:]`` is the
  payload. Sending a frame property with an empty payload is a *query*; the hand
  replies with a frame whose ``data[0]`` echoes the frame property.

Frame properties used here:

============  =========================================  ====================
Property      Meaning                                    Direction
============  =========================================  ====================
``0x01``      joint positions (6 x 0-255)                set / query
``0x02``      torque limits (6 x 0-255)                  set / query
``0x05``      speeds (6 x 0-255)                         set / query
``0x20``      normal pressure                            query
``0x21``      tangential pressure                        query
``0x22``      tangential pressure direction              query
``0x23``      proximity / approach induction             query
``0x33``      motor temperatures                         query
``0x35``      motor fault codes                          query
``0x36``      motor currents                             query
``0x64``      firmware/embedded version (alt ``0xC2``)   query
============  =========================================  ====================

Joint order (per RealHand docs) is::

    [thumb_flexion, thumb_abduction, index, middle, ring, pinky]

All joint/speed/torque values are 0-255 where, for positions, ``255`` is fully
open and ``0`` is fully closed.
"""

import numpy as np
from feathersdk.robot.actuators.motor import Motor, MotorConfig
from feathersdk.configs import PyDField, testdef
from feathersdk.utils import UniqueEnum, FrozenEnumKeyedDict, currtime, exponential_timeout, suppress
from feathersdk.utils.feathertypes import TYPE_CHECKING, Optional, Union, Iterable
from feathersdk.telemetry import TelemetryParameter, TelemetryParameterSet
from feathersdk.comms import CanSocketResult


if TYPE_CHECKING:
    from feathersdk.robot.actuator_systems.actuator_system import ActuatorSystem, TActuatorSystemConfig
    from feathersdk.robot.message_router import MessageRouter


class RealHandVersion(UniqueEnum):
    O6 = 6


class RealHandParam(TelemetryParameter[int]):
    id: int = PyDField(ge=0x01, le=0xFF)
    """Parameter ID."""
    default: FrozenEnumKeyedDict[RealHandVersion, int]
    """The default value for the parameter."""


def _vdef(value: int) -> FrozenEnumKeyedDict[RealHandVersion, int]:
    return FrozenEnumKeyedDict(RealHandVersion, {RealHandVersion.O6: value})


class RealHandParamSet(TelemetryParameterSet[RealHandParam, int]):
    """Collection of all RealHand parameters. Each value is 8-bytes storing the 6 values (1 per finger) as single bytes
       in the lower 6-bytes of the value."""
    position: RealHandParam = RealHandParam(mode="rw", dtype=np.uint64, id=0x01, default=_vdef(0))
    """Joint positions."""
    torque_limit: RealHandParam = RealHandParam(mode="rw", dtype=np.uint64, id=0x02, default=_vdef(100))
    """Torque limits."""
    speed: RealHandParam = RealHandParam(mode="rw", dtype=np.uint64, id=0x05, default=_vdef(255))
    """Finger speeds."""
    normal_force: RealHandParam = RealHandParam(mode="r", dtype=np.uint64, id=0x20, default=_vdef(0))
    """Normal force."""
    tangential_force: RealHandParam = RealHandParam(mode="r", dtype=np.uint64, id=0x21, default=_vdef(0))
    """Tangential force."""
    tangential_dir: RealHandParam = RealHandParam(mode="r", dtype=np.uint64, id=0x22, default=_vdef(0))
    """Tangential force direction."""
    approach: RealHandParam = RealHandParam(mode="r", dtype=np.uint64, id=0x23, default=_vdef(0))
    """Approach."""
    temperature: RealHandParam = RealHandParam(mode="r", dtype=np.uint64, id=0x33, default=_vdef(0))
    """Motor temperatures."""
    errors: RealHandParam = RealHandParam(mode="r", dtype=np.uint64, id=0x35, default=_vdef(0))
    """Motor error codes."""
    current: RealHandParam = RealHandParam(mode="r", dtype=np.uint64, id=0x36, default=_vdef(0))
    """Motor currents."""
    version: RealHandParam = RealHandParam(mode="r", dtype=np.uint64, id=0x64, default=_vdef(0))
    """Firmware version."""

    def get_param_from_id(self, id: int) -> RealHandParam:
        """Get the parameter from the given ID."""
        if not hasattr(self, "_id_to_param"):
            object.__setattr__(self, "_id_to_param", {p.id: p for p in self})
        if id not in self._id_to_param:
            raise ValueError(f"Unknown RealHand parameter ID: {id}")
        return self._id_to_param[id]
    

class RealHandConfig(MotorConfig):
    """Configuration for a RealHand O6 hand."""
    requires_calibration: bool = False
    """RealHands do not require calibration."""
    version: RealHandVersion = PyDField(**testdef(RealHandVersion.O6))
    """The version of the hand."""
    default_speed: int = PyDField(ge=0, le=255, default=150)
    """The default speed of the hand."""
    default_torque: int = PyDField(ge=0, le=255, default=180)
    """The default torque of the hand."""
    message_block_timeout: float = PyDField(gt=0.0, le=10.0, default=0.3)
    """The timeout in seconds to wait for a message to be sent to the motor when blocking."""
    message_send_attempts: int = PyDField(gt=0, default=2)
    """The number of attempts to send a message to the motor when awaiting a response."""


_ZB6 = bytes([0] * 6)


class RealHand(Motor[RealHandConfig, RealHandParamSet, RealHandParam, int]):
    """A single RealHand hand.
    
    All values are integers in range 0-255. 255 is 'max' value, and is 'fully open' for positions.

    Finger order: [thumb, thumb_abduction, index, middle, ring, pinky]
    """

    PARAM_SET: RealHandParamSet = RealHandParamSet()
    """The parameter set for the hand."""

    def __init__(self, config: RealHandConfig, system: Optional['ActuatorSystem[TActuatorSystemConfig]']):
        super().__init__(config, system)
    
    def enable(self) -> None:
        """Does nothing, hand is always enabled"""
        pass
    
    def disable(self) -> None:
        """Does nothing, hand is always enabled"""
        pass

    def _calibrate(self, allow_load: bool = False, only_load: bool = False, home: bool = True) -> None:
        """Does nothing, hand always calibrates on powerup"""
        pass
    
    def _probe_endpoint(self, endpoint: str, timeout: float = 0.05) -> bool:
        """Probes the endpoint for the hand. Returns True if the hand was found on the endpoint, False otherwise."""
        old_timeout, old_send_attempts = self.config.message_block_timeout, self.config.message_send_attempts

        # Temporarily use a smaller timeout/send attempts for probing
        try:
            object.__setattr__(self.config, "message_block_timeout", 0.01)
            object.__setattr__(self.config, "message_send_attempts", 1)
            self.config.set_endpoint(endpoint)
            
            def _found():
                with suppress(TimeoutError):
                    self.read_param(self.PARAM_SET.position, block=True)
                    return True
                return False
            
            with suppress(TimeoutError):
                exponential_timeout(timeout, await_true=_found)
                return True
            
            self.config.clear_endpoint()
            return False
        finally:
            object.__setattr__(self.config, "message_block_timeout", old_timeout)
            object.__setattr__(self.config, "message_send_attempts", old_send_attempts)
    
    def _on_endpoint_found(self) -> None:
        """Called when the hand is found on an endpoint."""
        self.set_speed(self.config.default_speed)
        self.set_torque(self.config.default_torque)

        for param in [self.PARAM_SET.position, self.PARAM_SET.torque_limit, self.PARAM_SET.speed]:
            self.read_param(param, block=True)
    
    def _send_await(self, param: RealHandParam, data: Optional[bytes] = None, block: bool = False) -> Optional[int]:
        """Send a message to the motor and possibly await a response for a telemetry parameter.
        
        Args:
            param: The parameter to send the message for.
            data: The data to send in the message. Must be 6 bytes long, one byte per finger.
            block: If True, block until the response is received and return it.
        """
        if data is not None and len(data) != 6:
            raise ValueError(f"data must have 6 values, got {len(data)}")
        data = bytes([param.id]) if data is None else (bytes([param.id]) + data)

        if not block:
            self.comms.cansend(self.config.endpoint, extended=False, can_id=self.config.id, data=data)
            return None
        
        start_time = self.telemetry.get_latest_timestamp(param, default=currtime() * 1_000_000_000)
        
        def _f():
            if self.telemetry.get_latest_timestamp(param, default=start_time) > start_time:
                return self.telemetry.get_latest_value(param)
            return None
        
        timeout = self.config.message_block_timeout
        attempts = self.config.message_send_attempts
        return self.comms.cansend_await(
            self.config.endpoint, False, self.config.id, data, self.uid, _f, timeout=timeout, attempts=attempts
        )
    
    def read_param(self, param: RealHandParam, block: bool = False) -> Optional[int]:
        """Read a parameter from the hand."""
        if not param.readable:
            raise ValueError(f"Parameter {param.name} is not readable")
        return self._send_await(param, None, block=block)

    def write_param_all(self, param: RealHandParam, values: Iterable[int], block: bool = False) -> None:
        """Write a parameter to the hand for all fingers."""
        if not param.writable:
            raise ValueError(f"Parameter {param.name} is not writable")
        if len(values) != 6:
            raise ValueError(f"values must have 6 values, got {len(values)}")
        if any(v < 0 or v > 255 for v in values):
            raise ValueError(f"values must be in range 0-255, got {values}")
        return self._send_await(param, bytes(values), block=block)
    
    def set_speed(self, speed: Union[int, Iterable[int]], block: bool = False) -> None:
        """Set the speed for all fingers.
        
        Args:
            speed: The speed to set for all fingers. Can be a scalar (applied to all) or a list of 6 values.
            block: If True, block until the response is received and we've checked the value was successfully written.
        """
        speeds = [speed] * 6 if isinstance(speed, int) else list(speed)
        if len(speeds) != 6:
            raise ValueError(f"speeds must have 6 values, got {len(speeds)}")
        self.write_param_all(self.PARAM_SET.speed, speeds, block=block)
    
    def set_torque(self, torque: Union[int, Iterable[int]], block: bool = False) -> None:
        """Set the torque for all fingers.
        
        Args:
            torque: The torque to set for all fingers. Can be a scalar (applied to all) or a list of 6 values.
            block: If True, block until the response is received and we've checked the value was successfully written.
        """
        torques = [torque] * 6 if isinstance(torque, int) else list(torque)
        if len(torques) != 6:
            raise ValueError(f"torques must have 6 values, got {len(torques)}")
        self.write_param_all(self.PARAM_SET.torque_limit, torques, block=block)
    
    def set_position(self, position: Union[int, Iterable[int]], block: bool = False) -> None:
        """Set the position for all fingers.
        
        Args:
            position: The position to set for all fingers. Can be a scalar (applied to all) or a list of 6 values.
            block: If True, block until the response is received and we've checked the value was successfully written.
        """
        positions = [position] * 6 if isinstance(position, int) else list(position)
        if len(positions) != 6:
            raise ValueError(f"positions must have 6 values, got {len(positions)}")
        self.write_param_all(self.PARAM_SET.position, positions, block=block)


def handle_realhand_motor_message(router: 'MessageRouter', result: CanSocketResult) -> None:
    """Handle an incoming RealHand motor message."""
    motor = router.actuators_by_id[result.can_id & 0x7F]
    if not isinstance(motor, RealHand):
        return
    
    if result.data[:5] == b"ERROR":
        error_code = int.from_bytes(result.data[5:], "big")
        raise RealHandError(f"RealHand error: 0x{error_code:06X}")
    
    value = int.from_bytes(result.data[1:], "big")
    motor.telemetry.append(motor.PARAM_SET.get_param_from_id(result.data[0]), value, result.timestamp)


class RealHandError(Exception):
    """Raised when a RealHand error occurs."""