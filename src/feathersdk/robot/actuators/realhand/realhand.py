"""RealHand hand.

Finger order is ``[thumb_flexion, thumb_abduction, index, middle, ring, pinky]``. Each finger is one byte,
``0`` fully closed and ``255`` fully open. A parameter value packs those six bytes big-endian into the low
48 bits of an int, with thumb flexion as the highest byte.

The hand's CAN id is ``config.id``, which is also the Teensy actuator slot.
"""

import time
from contextlib import suppress

from feathersdk.configs import PyDField, pyd_model_validator
from feathersdk.quill_defs.python_qdefs.realhand_qdef import (
    REALHAND_FINGER_COUNT, REALHAND_PARAMS, RealHandMotorInitPayload, RealHandParam, RealHandReadParamPayload,
    RealHandWriteParamPayload, _RealHandParameters, RealHandVersion
)
from feathersdk.quill_defs.python_qdefs.teensy_commands_qdef import MAX_NUM_ACTUATORS, TeensyCommandOpcode
from feathersdk.robot.actuators.actuator import Actuator, ActuatorConfig
from feathersdk.utils import assert_in_range, exponential_timeout
from feathersdk.utils.feathertypes import (
    TYPE_CHECKING, Any, Dict, Iterable, List, Optional, Self, TNum, Tuple, Union, UniqueEnum, ensure,
)


if TYPE_CHECKING:
    from feathersdk.robot.actuator_systems.actuator_system import ActuatorSystem, ActuatorSystemConfig


NUM_FINGERS = REALHAND_FINGER_COUNT
"""Fingers in one RealHand frame."""

FINGER_NAMES = ("thumb_flexion", "thumb_abduction", "index", "middle", "ring", "pinky")
"""Finger names, in the same order as a packed RealHand frame."""


class RealHandOnAbortAction(UniqueEnum):
    """What a RealHand does when the robot aborts."""
    OPEN = "open"
    """Open every finger."""
    CLOSE = "close"
    """Close every finger."""
    FREEZE = "freeze"
    """Leave the fingers where they are."""

_MSG_SPAM_DELAY_S = 0.010
"""Pause between back-to-back hand commands so the bus is not flooded."""


def pack_fingers(values: Iterable[int]) -> int:
    """Pack six finger bytes into the integer the hand telemetry stores.

    Args:
        values: Six integers in ``0..255``, in finger order.
    """
    fingers = list(values)
    if len(fingers) != NUM_FINGERS:
        raise ValueError(f"expected {NUM_FINGERS} finger values, got {len(fingers)}")
    packed = 0
    for finger in fingers:
        if finger < 0 or finger > 255:
            raise ValueError(f"finger values must be in range 0-255, got {fingers}")
        packed = (packed << 8) | int(finger)
    return packed


def unpack_fingers(value: int) -> List[int]:
    """Split a packed finger value into six bytes, thumb flexion first."""
    return [(value >> (8 * (NUM_FINGERS - 1 - index))) & 0xFF for index in range(NUM_FINGERS)]


def _as_fingers(value: Union[int, Iterable[int]]) -> List[int]:
    """A scalar applies to every finger. A sequence must already hold six values."""
    if isinstance(value, int):
        return [value] * NUM_FINGERS
    return list(value)


def _pct_to_byte(pct: float) -> int:
    """0% closed maps to 0. 100% open maps to 255."""
    assert_in_range(pct, (0.0, 100.0), obj_name="open percent")
    return int(round(pct / 100.0 * 255))


class RealHandConfig(ActuatorConfig):
    """Configuration for a RealHand."""
    requires_calibration: bool = False
    """The hand calibrates itself when it powers on."""
    version: RealHandVersion = PyDField(default=RealHandVersion.O6)
    """The hand generation."""
    on_abort_action: RealHandOnAbortAction = PyDField(default=RealHandOnAbortAction.FREEZE)
    """What the hand does when the robot aborts."""
    default_speed: int = PyDField(ge=0, le=255, default=150)
    """Speed written to every finger once the hand is found."""
    default_torque: int = PyDField(ge=0, le=255, default=180)
    """Torque limit written to every finger once the hand is found."""
    teensy_telemetry_max_size: int = PyDField(gt=0, le=0xFFFF, default=300)
    """Cap sent to the Teensy for each parameter ring. The allocated depth may be smaller."""
    message_block_timeout: float = PyDField(gt=0.0, le=10.0, default=0.3)
    """Seconds to wait for a hand reply when a call blocks."""
    message_send_attempts: int = PyDField(gt=0, default=2)
    """How many times to send a blocking read or write before giving up."""

    @pyd_model_validator(mode="after")
    def validate_hand_id(self) -> Self:
        """``id`` is the CAN arbitration id, so it has to fit in the Teensy actuator table."""
        assert_in_range(self.id, (0x01, MAX_NUM_ACTUATORS - 1), obj_name="id")
        return self


class RealHand(Actuator[RealHandConfig, _RealHandParameters]):
    """One RealHand. The hand is powered whenever the bus is, so enable and disable are no-ops."""

    PARAMS = REALHAND_PARAMS
    """Telemetry and read/write parameters for a RealHand."""

    def __init__(
        self, config: RealHandConfig, system: "ActuatorSystem[ActuatorSystemConfig, RealHand]"
    ) -> None:
        super().__init__(config, system)
        payload = RealHandMotorInitPayload._STRUCT.pack(
            self.id, False, 0, *self.telemetry.telem_inds, self.config.teensy_telemetry_max_size,
        )
        self.comms.send_teensy_message(
            TeensyCommandOpcode.CMD_REALHAND_INITIALIZE_MOTOR, payload, block=True, timeout=1
        )

    def enable(self, **kwargs: Any) -> None:
        """The hand has no enable command."""

    def disable(self, **kwargs: Any) -> None:
        """The hand has no disable command."""

    def _calibrate(
        self, load_calibration: Optional[bool] = None, only_load: bool = False, home: bool = True
    ) -> None:
        """The hand calibrates itself on power-up. There is no host calibration sequence.

        Args:
            load_calibration: Kept for the actuator interface. The hand has no calibration file.
            only_load: Rejected unless loading is allowed, matching the other actuators.
            home: Unused. The hand homes itself.
        """
        load_calibration = self.config.load_calibration if load_calibration is None else load_calibration
        if only_load and not load_calibration:
            raise ValueError(f"[{self.config.name}] Cannot only load calibration state without allowing load")

    def _probe_endpoint(self, endpoint: int, timeout: float = 0.05) -> bool:
        """True when a position query on this CAN bus gets a reply."""
        old_timeout = self.config.message_block_timeout
        old_attempts = self.config.message_send_attempts
        try:
            object.__setattr__(self.config, "message_block_timeout", 0.02)
            object.__setattr__(self.config, "message_send_attempts", 1)
            self.config.set_endpoint(endpoint)

            def _found() -> bool:
                with suppress(TimeoutError):
                    self.read_param(REALHAND_PARAMS.POSITION, block=True)
                    return True
                return False

            with suppress(TimeoutError):
                exponential_timeout(timeout, await_true=_found)
                return True

            self.config.clear_endpoint()
            return False
        finally:
            object.__setattr__(self.config, "message_block_timeout", old_timeout)
            object.__setattr__(self.config, "message_send_attempts", old_attempts)

    def _on_endpoint_found(self) -> None:
        """Apply the configured speed and torque, then read every parameter this hand version answers.

        Reads are sent without waiting. Commands are spaced, then we wait until each read has landed in telemetry.
        """
        self.set_speed(self.config.default_speed, block=False)
        time.sleep(_MSG_SPAM_DELAY_S)
        self.set_torque(self.config.default_torque, block=False)
        time.sleep(_MSG_SPAM_DELAY_S)

        version = int(self.config.version)
        readable = [param for param in REALHAND_PARAMS if param.readable and param.available_on[version]]
        started = [self.telemetry.get_latest_timestamp(param, default=0.0) for param in readable]
        for param in readable:
            self.read_param(param, block=False)
            time.sleep(_MSG_SPAM_DELAY_S)

        def _pending() -> List[str]:
            pending = []
            for param, start in zip(readable, started):
                if self.telemetry.get_latest_timestamp(param, default=start) <= start:
                    name = param.param_name
                    pending.append(name.decode() if isinstance(name, bytes) else str(name))
            return pending

        try:
            exponential_timeout(2.0, await_true=lambda: not _pending(), start_delay=0.005, max_delay=0.01)
        except TimeoutError:
            raise TimeoutError(f"[{self.config.name}] Failed to read: {', '.join(_pending())}") from None

    def read_param(self, param: RealHandParam[TNum], block: bool = False) -> Optional[TNum]:
        """Query a parameter. A blocking call returns the packed reply.

        Args:
            param: The parameter to query.
            block: Wait for the hand's reply and return it.
        """
        if not param.readable:
            raise ValueError(f"Parameter {param.param_name!r} is not readable")
        if not param.available_on[int(self.config.version)]:
            raise ValueError(f"Parameter {param.param_name!r} is not available on this hand version")

        payload = RealHandReadParamPayload._STRUCT.pack(self.id, self.config.endpoint, param.pcode)
        if not block:
            self.comms.send_teensy_message(TeensyCommandOpcode.CMD_REALHAND_READ_PARAM, payload)
            return None

        start = self.telemetry.get_latest_timestamp(param, default=0.0)

        def _done() -> bool:
            return self.telemetry.get_latest_timestamp(param, default=start) > start

        for _attempt in range(self.config.message_send_attempts):
            self.comms.send_teensy_message(TeensyCommandOpcode.CMD_REALHAND_READ_PARAM, payload)
            try:
                exponential_timeout(self.config.message_block_timeout, await_true=_done, start_delay=0.001)
                return self.telemetry[param, -1]
            except TimeoutError:
                continue
        raise TimeoutError(
            f"[{self.config.name}] Failed to read {param.param_name!r} after {self.config.message_send_attempts} attempts"
        )

    def read_param_await(self, param: RealHandParam[TNum]) -> TNum:
        """Query a parameter and return the packed reply."""
        return ensure(self.read_param(param, block=True))

    def write_param(self, param: RealHandParam[int], values: Iterable[int], block: bool = False) -> None:
        """Write six finger bytes. A blocking call waits until the hand echoes the parameter.

        Args:
            param: The parameter to write.
            values: Six integers in ``0..255``, in finger order.
            block: Wait for the echoed value to land in telemetry.
        """
        if not param.writable:
            raise ValueError(f"Parameter {param.param_name!r} is not writable")
        payload = RealHandWriteParamPayload._STRUCT.pack(
            self.id, self.config.endpoint, param.pcode, pack_fingers(values),
        )
        if not block:
            self.comms.send_teensy_message(TeensyCommandOpcode.CMD_REALHAND_WRITE_PARAM, payload)
            return

        start = self.telemetry.get_latest_timestamp(param, default=0.0)

        def _done() -> bool:
            return self.telemetry.get_latest_timestamp(param, default=start) > start

        for _attempt in range(self.config.message_send_attempts):
            self.comms.send_teensy_message(
                TeensyCommandOpcode.CMD_REALHAND_WRITE_PARAM, payload,
                block=True, timeout=self.config.message_block_timeout,
            )
            try:
                exponential_timeout(self.config.message_block_timeout, await_true=_done, start_delay=0.001)
                return
            except TimeoutError:
                continue
        raise TimeoutError(
            f"[{self.config.name}] Failed to write {param.param_name!r} after {self.config.message_send_attempts} attempts"
        )

    def set_position(self, position: Union[int, Iterable[int]], block: bool = False) -> None:
        """Set every finger position. A scalar is applied to all six fingers."""
        self.write_param(REALHAND_PARAMS.POSITION, _as_fingers(position), block=block)

    def set_open_pcts(
        self, open_pct: Union[float, Tuple[float, float, float, float, float, float]], block: bool = False
    ) -> None:
        """Set how open each finger is. 0 is closed, 100 is fully open.

        A single number sets every finger. Six numbers set thumb flexion, thumb abduction, index, middle, ring, then
        pinky.

        Args:
            open_pct: One percent, or one percent per finger.
            block: Wait until the hand echoes the new position.
        """
        if isinstance(open_pct, (int, float)):
            self.set_position(_pct_to_byte(open_pct), block=block)
            return

        values = tuple(open_pct)
        if len(values) != NUM_FINGERS:
            raise ValueError(f"expected {NUM_FINGERS} finger percents, got {len(values)}")
        self.set_position([_pct_to_byte(value) for value in values], block=block)

    def on_abort(self) -> None:
        """Open, close, or leave the fingers where they are, following ``config.on_abort_action``."""
        pcts = {RealHandOnAbortAction.OPEN: 100, RealHandOnAbortAction.CLOSE: 0}
        if self.config.has_endpoint() and self.config.on_abort_action in pcts:
            self.set_open_pcts(pcts[self.config.on_abort_action], block=True)

    def get_open_pcts(self) -> Dict[str, float]:
        """Latest open percent per finger. 0 is closed, 100 is fully open. Keys are ``FINGER_NAMES``."""
        packed = int(self.telemetry.get_latest_value(REALHAND_PARAMS.POSITION))
        return {name: byte / 255.0 * 100.0 for name, byte in zip(FINGER_NAMES, unpack_fingers(packed))}

    def set_speed(self, speed: Union[int, Iterable[int]], block: bool = False) -> None:
        """Set every finger speed. A scalar is applied to all six fingers."""
        self.write_param(REALHAND_PARAMS.SPEED, _as_fingers(speed), block=block)

    def set_torque(self, torque: Union[int, Iterable[int]], block: bool = False) -> None:
        """Set every finger torque limit. A scalar is applied to all six fingers."""
        self.write_param(REALHAND_PARAMS.TORQUE_LIMIT, _as_fingers(torque), block=block)

