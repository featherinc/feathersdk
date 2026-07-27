from feathersdk.comms import CanSocketResult
from feathersdk.robot.actuators.robstride.params import *
from feathersdk.utils.feathertypes import TYPE_CHECKING
from feathersdk.logging import warning, error
from feathersdk.robot.actuators.actuator import SafeStopPolicy
from .robstride_motor import RobstrideMotor

if TYPE_CHECKING:
    from feathersdk.robot.message_router import MessageRouter


_SKIPPED_MESSAGES = [RobstrideMotorMsg.BeginFlash, RobstrideMotorMsg.FlashData, RobstrideMotorMsg.EndFlash,
                     RobstrideMotorMsg.FlashFileInfo]


_VELOCITY_MAP = {k.value: ((v[1] - v[0]) / 65535.0, v[0]) for k, v in RobstrideFeedbackMessageBounds.VELOCITY_MAP.items()}
_TORQUE_MAP = {k.value: ((v[1] - v[0]) / 65535.0, v[0]) for k, v in RobstrideFeedbackMessageBounds.TORQUE_MAP.items()}
_ANGLE_DIST, _ANGLE_MIN = 8 * math.pi / 65535.0, -4 * math.pi


def _handle_feedback_message(motor: RobstrideMotor, data: bytes, e_byte: int, _msg_op: RobstrideMotorMsg, timestamp: float):
    old_mode = motor.get_param(RPS.mode, default=RobstrideMotorMode.Reset)

    # Update the motor's feedback values
    version = motor.config.version.value

    vel_dist, vel_min = _VELOCITY_MAP[version]
    torque_dist, torque_min = _TORQUE_MAP[version]

    # Big endian for feedback messages
    angle = (data[0] << 8 | data[1]) * _ANGLE_DIST + _ANGLE_MIN
    velocity = (data[2] << 8 | data[3]) * vel_dist + vel_min
    torque = (data[4] << 8 | data[5]) * torque_dist + torque_min
    temp = (data[6] << 8 | data[7]) / 10.0
    errors = e_byte & 0x3F # RobstrideMotorError.parse_motor_feedback_errors(e_byte & 0x3F)
    mode = (e_byte & 0b1100_0000) >> 6 # RobstrideMotorMode.parse_mode(e_byte)

    motor._update_param(RPS.mech_pos, angle, timestamp=timestamp)
    motor._update_param(RPS.mech_vel, velocity, timestamp=timestamp)
    motor._update_param(RPS.torque, torque, timestamp=timestamp)
    motor._update_param(RPS.temp, temp, timestamp=timestamp)
    motor._update_param(RPS.errors, errors, timestamp=timestamp)
    motor._update_param(RPS.mode, mode, timestamp=timestamp)

    # Trigger compliance mode if necessary
    #if should_trigger_safe_stop(motor) and old_mode != RobstrideMotorMode.Reset:
    #    motor.trigger_safe_stop()


def _handle_read_param_message(motor: RobstrideMotor, data: bytes, timestamp: float):
    """Parse the value and update the motor's property."""
    p_info = RPS.get_param_from_id(int.from_bytes(data[:2], "little"))
    ver = motor.config.version
    val = p_info.extract(data)
    if not p_info.is_within_range(val, ver):
        warning(f"Read param value {val} out of range for {p_info.name}, version {ver}: {p_info.range[ver]}")
    motor._update_param(p_info, val, timestamp=timestamp)


def _handle_get_device_id_message(motor: RobstrideMotor, data: bytes, timestamp: float):
    """Parse the device id and update the motor's property."""
    motor._update_param(RPS.device_id, int.from_bytes(data, "big"), timestamp=timestamp)


def _handle_fault_feedback_message(motor: RobstrideMotor, data: bytes, timestamp: float):
    """Parse the fault feedback and update the motor's property."""
    fault_bytes = int.from_bytes(data[:4], "little") & 0x00FF_FFFF  # Only 3 bytes are used for fault bits
    err_bits = RobstrideMotorError.parse_fault_feedback_errors(fault_bytes)
    motor.telemetry.append(RPS.errors, err_bits, timestamp=timestamp)


def handle_robstride_motor_message(router: 'MessageRouter', result: CanSocketResult) -> None:
    """Handle an incoming Robstride motor message."""
    try:
        #msg_op, motor_id, _, e_byte = parse_robstride_can_id(result.can_id, motor_to_host=True)
        msg_op = RobstrideMotorMsg((result.can_id & 0x1F00_0000) >> 24)
        motor_id = (result.can_id & 0x0000_FF00) >> 8
        e_byte = (result.can_id & 0x00FF_0000) >> 16

        # Skip if motor is not in our map (might be from an unknown motor, or loopback on vcan)
        if motor_id not in router.actuators_by_id:
            return
        motor = router.actuators_by_id[motor_id]
        if not isinstance(motor, RobstrideMotor):
            # TODO: Check if we actually need this warning here, or if it's expected to happen sometimes
            warning(f"Received message matching robstride format from non-Robstride motor: {motor_id}")
            return
        
        if msg_op == RobstrideMotorMsg.GetDeviceId:
            _handle_get_device_id_message(motor, result.data, result.timestamp)
        elif msg_op in [RobstrideMotorMsg.MotorFeedback, RobstrideMotorMsg.SetMotorActiveReporting]:
            _handle_feedback_message(motor, result.data, e_byte, msg_op, result.timestamp)
        elif msg_op == RobstrideMotorMsg.ReadParam:
            _handle_read_param_message(motor, result.data, result.timestamp)
        elif msg_op == RobstrideMotorMsg.FaultFeedback:
            _handle_fault_feedback_message(motor, result.data, result.timestamp)
        elif msg_op in _SKIPPED_MESSAGES:
            pass
        else:
            raise NotImplementedError(f"Unhandled Robstride motor message type: {msg_op}")
    except Exception as e:
        error(f"Failed to handle Robstride motor message: {e}")
        raise e


def _log_compliance_mode(
    motor_name: str, param: Union[RobstrideParam[float], str], value: float, _min: float, _max: float
) -> None:
    name = param.name if isinstance(param, RobstrideParam) else param
    error(f"Compliance mode triggered. Motor \"{motor_name}\" parameter {name} value `{value}` is " 
            f"outside range [{_min}, {_max}]")


def _out_of_range(
    motor: 'RobstrideMotor', 
    param: Union[RobstrideParam[float], str], 
    _range: tuple[float, float], 
    value: Optional[float] = None
) -> bool:
    """Returns true if the value is outside the range (or False if range is None), and logs a warning if so.
    If value is None, then we use the latest stored value for the parameter in our telemetry buffer"""
    value = value if value is not None else motor.get_param(param, default=0)
    if any(x is None for x in _range + (_range,)) or (_range[0] <= value <= _range[1]):  # Check inclusive range
        return False
    if not motor.system.in_safe_stop() and not motor._in_calibration and \
        motor.system.config.safe_stop_policy != SafeStopPolicy.CANNOT_ENTER_SAFE_STOP:
        _log_compliance_mode(motor.config.name, param, value, _range[0], _range[1])
    return True


def should_trigger_safe_stop(motor: 'RobstrideMotor') -> bool:
    """Returns true if the motor should trigger compliance mode, and logs a warning if so"""
    if motor.system is None or motor.system.in_safe_stop() or motor._in_calibration or \
        motor.get_param(RPS.mode, default=RobstrideMotorMode.Reset) != RobstrideMotorMode.Run:
        return False

    raise NotImplementedError("Not implemented")
