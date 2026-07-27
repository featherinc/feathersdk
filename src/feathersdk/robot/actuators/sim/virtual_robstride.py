"""Virtual Robstride motor simulator."""
from feathersdk.robot.actuators.robstride import RobstrideRunMode, RobstrideMotorMsg as MotorMsg, RobstrideMotorMode, \
    RobstrideMotorError, RobstrideVersionType
from feathersdk.robot.actuators.robstride.params import RobstrideFeedbackMessageBounds as FB_BOUNDS, \
    RobstrideOperationCommand as OP_CMD, RobstrideParam, RobstrideParamSet, TRobParamVal, RPS
from feathersdk.robot.actuators.robstride.params import get_robstride_version
from feathersdk.robot.actuators.robstride.message_handler import parse_robstride_can_id
from feathersdk.comms import CanSocketResult, SocketResultType
from feathersdk.configs import PyDField
from feathersdk.utils.feathertypes import Optional, Set, Any
from feathersdk.utils import currtime, timediff, NumericRange, inf
from feathersdk.telemetry import TelemetryManager
from feathersdk.robot.actuators.sim.virtual_actuator import VirtualActuatorState, VirtualActuator


class VirtualRobstrideState(VirtualActuatorState):
    """State of a virtual Robstride motor."""
    errors: Set[RobstrideMotorError] = PyDField(default_factory=set)
    active_reporting: bool = PyDField(default=False)
    last_active_reporting_time: float = PyDField(default=0.0)
    telemetry: TelemetryManager[RobstrideParamSet, RobstrideParam[TRobParamVal], TRobParamVal]

    max_torque: float = PyDField(default=0.0)
    target_angle: float = PyDField(default=0.0)
    max_velocity: float = PyDField(default=0.0)
    op_kp: float = PyDField(default=40.0)
    op_kd: float = PyDField(default=20.0)  # 5.0
    
    ki: float = PyDField(default=4.0)

    sent_first_broadcast_frame: bool = PyDField(default=False)
    sent_fault_feedback: bool = PyDField(default=False)

    last_host_id: int = PyDField(default=0xAA)

    external_torque: float = PyDField(default=0.0)
    """External torque applied to the motor."""
    integrals_window: list[float] = PyDField(default_factory=list)
    integrals_window_size: int = PyDField(default=20)
    last_error: Optional[float] = PyDField(default=None)
    d_filt: Optional[float] = PyDField(default=None)
    d_alpha: float = PyDField(default=0.3)
    moment_of_inertia: float = PyDField(default=0.2)
    
    hard_stop_range: NumericRange = PyDField(default=NumericRange(-inf, inf))

    def update_operation_state(self, torque: float, angle: float, velocity: float, kp: float, kd: float) -> None:
        """Update the operation state with the given values."""
        self.max_torque = torque
        self.target_angle = angle
        self.max_velocity = velocity
        self.op_kp = kp
        self.op_kd = kd

    def get_feedback_extra_byte(self) -> int:
        """Build the extra byte for the feedback message. First 2 bit for motor mode, then 6 bit for errors."""
        error_to_bit = {v: k for k, v in RobstrideMotorError._motor_error_bits().items()}
        return self.telemetry.get_latest_value(RPS.mode) << 6 | sum(error_to_bit.get(e, 0) for e in self.errors)
    
    def get_fault_feedback_bytes(self) -> bytes:
        """Get the fault feedback bytes for the fault feedback message.
        
        Note: I'm not exactly sure this is correct endianness since it's hard to trigger a fault manually, but based on
        some previous fault feedback messages we got once, it seems to be little endian.
        """
        error_to_bit = {v: k for k, v in RobstrideMotorError._fault_error_bits().items()}
        return sum(error_to_bit.get(e, 0) for e in self.errors).to_bytes(4, "little")
    
    @staticmethod
    def default(version: RobstrideVersionType, **kwargs: Any) -> "VirtualRobstrideState":
        """Get the default state for a virtual Robstride motor."""
        telemetry = TelemetryManager("virtual_robstride", RPS)
        for param in RPS:  # Fill in the telemetry manager with all the default values
            telemetry.append(param, param.default[version], currtime())
        return VirtualRobstrideState(telemetry=telemetry, **kwargs)


def default_firmware_version(version: RobstrideVersionType) -> str:
    """Get the default firmware version a virtual motor should have for the given version."""
    version = get_robstride_version(version)
    return f"0.{version.value}.0.0"


def default_broadcast_id(version: RobstrideVersionType, motor_id: int) -> bytes:
    """Get the default broadcast ID for a virtual motor."""
    version = get_robstride_version(version)
    return bytes([0xDE, 0xAD, 0xBE, 0xEF, 0x00, version.value, 0x00, motor_id])


class VirtualRobstride(VirtualActuator[VirtualRobstrideState]):
    """Virtual Robstride motor simulator.

    Args:
        motor_id: The motor ID to simulate. Should be in range [0x00, 0xFF].
        version: The version of the Robstride motor to simulate.
        iface: The interface to use for the communication.
        hard_stop_range: If provided, the motor will simulate hard stops at the range boundaries.
            When the simulated angle reaches a boundary, velocity is zeroed and max torque for the
            version is reported. Used to enable virtual calibration.
    """
    def __init__(self, iface: str, motor_id: int, version: RobstrideVersionType,
                 hard_stop_range: Optional[NumericRange] = None):
        super().__init__(iface=iface, motor_id=motor_id, state=VirtualRobstrideState.default(version))
        self.version = get_robstride_version(version)
        self.firmware_version = default_firmware_version(self.version)
        self.state.hard_stop_range = hard_stop_range if hard_stop_range is not None else NumericRange(-inf, inf)
    
    def _vmsg_can_id(self, op: MotorMsg, motor_id: int, host_id: Optional[int] = None, e_byte: int = 0) -> int:
        """e_byte is the extra_byte value for the message."""
        host_id = self.state.last_host_id if host_id is None else host_id
        return (op.value << 24) | (e_byte << 16) | (motor_id << 8) | host_id
    
    def _get_param(self, param: RobstrideParam[TRobParamVal]) -> TRobParamVal:
        """Get the value of the given parameter from the telemetry manager."""
        return self.state.telemetry.get_latest_value(param)
    
    def _update_param(self, param: RobstrideParam[TRobParamVal], value: TRobParamVal) -> None:
        """Update the value of the given parameter in the telemetry manager."""
        self.state.telemetry.append(param, value, currtime())

    def send_motor_feedback(self, msg_op: Optional[MotorMsg] = MotorMsg.MotorFeedback, send_ver: bool = False) -> None:
        """Send a motor feedback message. If `send_ver` is True, will send the firmware version number instead"""
        if send_ver:
            data = bytes([0, 0xC4, ord('V')] + list(map(int, self.firmware_version.split('.'))) + [7])
        else:
            mech_pos_mult, mech_pos_min = _POS_MAP_PACK[self.version]
            mech_vel_mult, mech_vel_min = _VEL_MAP_PACK[self.version]
            torque_mult, torque_min = _TORQUE_MAP_PACK[self.version]

            data = int((self._get_param(RPS.mech_pos) - mech_pos_min) * mech_pos_mult).to_bytes(2, "big") + \
                int((self._get_param(RPS.mech_vel) - mech_vel_min) * mech_vel_mult).to_bytes(2, "big") + \
                int((self._get_param(RPS.torque) - torque_min) * torque_mult).to_bytes(2, "big") + \
                int(self._get_param(RPS.temp) * FB_BOUNDS.TEMP_DIVISOR).to_bytes(2, "big")
        
        can_id = self._vmsg_can_id(msg_op, self.motor_id, e_byte=self.state.get_feedback_extra_byte())
        self.comms.cansend(self.iface, True, can_id, data)
    
    def send_broadcast_frame(self) -> None:
        """Send a broadcast frame. Done after things like GetDeviceId and SetID."""
        can_id = self._vmsg_can_id(MotorMsg.GetDeviceId, self.motor_id, 0xFE)
        self.comms.cansend(self.iface, True, can_id, default_broadcast_id(self.version, self.motor_id))
    
    def handle_message(self, result: SocketResultType):
        """Handle a message from the Robstride motor."""
        # Make sure this is a can message intended for this motor
        if not isinstance(result, CanSocketResult) or not result.is_extended_can():
            return
    
        msg_op, motor_id, host_id, e_byte = parse_robstride_can_id(result.can_id_no_flags, motor_to_host=False)
        if motor_id != self.motor_id:
            return

        self.state.last_host_id = host_id

        # Handle the given operation
        if msg_op == MotorMsg.GetDeviceId:
            self.send_broadcast_frame()

        elif msg_op == MotorMsg.OperationControl:
            torque_mult, torque_min = _TORQUE_MAP_UNPACK[self.version]
            angle_mult, angle_min = _POS_MAP_UNPACK[self.version]
            velocity_mult, velocity_min = _VEL_MAP_UNPACK[self.version]
            kp_mult, kp_min = _KP_MAP_UNPACK[self.version]
            kd_mult, kd_min = _KD_MAP_UNPACK[self.version]

            # Note: these values can never be out of range because we use the entire 65535 range for each value
            self.state.update_operation_state(
                torque=int.from_bytes([e_byte, host_id], "big") * torque_mult + torque_min,
                angle=int.from_bytes(result.data[:2], "big") * angle_mult + angle_min,
                velocity=int.from_bytes(result.data[2:4], "big") * velocity_mult + velocity_min,
                kp=int.from_bytes(result.data[4:6], "big") * kp_mult + kp_min,
                kd=int.from_bytes(result.data[6:8], "big") * kd_mult + kd_min,
            )

        elif msg_op == MotorMsg.Enable:
            self._update_param(RPS.mode, RobstrideMotorMode.Run)
            self.send_motor_feedback()
        
        elif msg_op == MotorMsg.Disable:
            self._update_param(RPS.mode, RobstrideMotorMode.Reset)

            if result.data == bytes([1] + [0] * 7):  # Clear faults if we're told to
                self.state.errors.clear()
                self.state.sent_fault_feedback = False
            
            # Shift the position after disabling the motor
            self._update_param(RPS.mech_pos, self._get_param(RPS.mech_pos))

            # Check if we should send the firmware version number back or not
            self.send_motor_feedback(send_ver=result.data[:2] == bytes([0, 0xC4]))
        
        elif msg_op == MotorMsg.ZeroPos:
            if result.data != bytes([0x01, 0, 0, 0, 0, 0, 0, 0]):
                raise ValueError(f"Invalid zero position command bytes: {result.data}")
            self._update_param(RPS.mech_pos, 0.0)
            self.send_motor_feedback()
        
        elif msg_op == MotorMsg.SetID:
            self.motor_id = e_byte
            self.send_broadcast_frame()
        
        elif msg_op == MotorMsg.ReadParam:
            p_info = RPS.get_param_from_id(int.from_bytes(result.data[:2], "little"))
            can_id = self._vmsg_can_id(MotorMsg.ReadParam, self.motor_id, host_id, e_byte=0)
            self.comms.cansend(self.iface, True, can_id, p_info.build(self._get_param(p_info)))
        
        elif msg_op == MotorMsg.WriteParam:
            p_info = RPS.get_param_from_id(int.from_bytes(result.data[:2], "little"))
            if not p_info.writable:
                raise ValueError(f"Param not writable: {p_info.name}")

            self._update_param(p_info, p_info.unpack_and_clamp(result.data, self.version))

            # Reset the PID control on new position
            if self._get_param(RPS.run_mode) == RobstrideRunMode.Position and p_info == RPS.loc_ref:
                self.state.integrals_window.clear()
                self.state.last_error = None
                self.state.d_filt = None

            self.send_motor_feedback()
        
        elif msg_op == MotorMsg.SaveMotorData:
            if result.data != bytes([1, 2, 3, 4, 5, 6, 7, 8]):
                raise ValueError(f"Invalid save motor data command bytes: {result.data}")
            self.send_motor_feedback()
        
        elif msg_op == MotorMsg.SetMotorBaudRate:
            if result.data[:-2] != bytes([1, 2, 3, 4, 5, 6]) or result.data[-2] not in [1, 2, 3, 4]:
                raise ValueError(f"Invalid set motor baud rate command bytes: {result.data}")
            print("Will ignore set motor baud rate command")
            self.send_broadcast_frame()
        
        elif msg_op == MotorMsg.SetMotorActiveReporting:
            if result.data[:-2] != bytes([1, 2, 3, 4, 5, 6]) or result.data[-2] not in [0, 1]:
                raise ValueError(f"Invalid set motor active reporting command bytes: {result.data}")
            self.state.active_reporting = result.data[-2] == 1
            self.send_motor_feedback(msg_op=MotorMsg.SetMotorActiveReporting)
            self.state.last_active_reporting_time = currtime()

        elif msg_op == MotorMsg.SetMotorProtocol:
            if result.data[:-2] != bytes([1, 2, 3, 4, 5, 6]) or result.data[-2] not in [0, 1, 2]:
                raise ValueError(f"Invalid set motor protocol command bytes: {result.data}")
            print("Will ignore set motor protocol command")
            self.send_broadcast_frame()
                
        else:
            pass
    
    def step(self, dt: float) -> None:
        """Step the motor simulation."""
        if not self.state.sent_first_broadcast_frame:
            self.send_broadcast_frame()
            self.state.sent_first_broadcast_frame = True

        # Determine the new torque we want to apply
        if self._get_param(RPS.mode) == RobstrideMotorMode.Run:
            if self._get_param(RPS.run_mode) == RobstrideRunMode.Position:
                torque = self._simulate_position_mode(dt)
            elif self._get_param(RPS.run_mode) == RobstrideRunMode.Velocity:
                if abs(self._get_param(RPS.spd_ref)) > 1e-6:
                    print(f"Running motor {self.motor_id} in velocity mode with non-zero speed reference: {self._get_param(RPS.spd_ref)}", flush=True)
                    raise NotImplementedError(f"Unimplemented {self.motor_id} run mode: {self._get_param(RPS.run_mode)}")
                torque = 0.0
            elif self._get_param(RPS.run_mode) == RobstrideRunMode.Operation:
                raise NotImplementedError(f"Unimplemented {self.motor_id} run mode: {self._get_param(RPS.run_mode)}")
            else:
                raise NotImplementedError(f"Unimplemented {self.motor_id} run mode: {self._get_param(RPS.run_mode)}")
        
            # Attempt to apply the torque to the motor
            self._apply_torque(torque, dt)
        
        # Send active reporting message if applicable
        st = self._get_param(RPS.epscan_time)
        at_interval_secs = 0 if st == 0 else (st + 1) * 0.005
        
        if self.state.active_reporting and timediff(self.state.last_active_reporting_time) > at_interval_secs:
            # TODO: check if the motor uses the SetActiveReporting op or the MotorFeedback op
            self.send_motor_feedback()
            self.state.last_active_reporting_time = currtime()
        
        # Check for and send fault feedback message if applicable
        self._check_send_fault_feedback()
    
    def _apply_torque(self, torque: float, dt: float) -> None:
        """Attempt to apply the given torque to the motor."""
        # Motor can only apply a certain max torque
        max_physical_torque = abs(FB_BOUNDS.TORQUE_MAP[self.version].max)
        torque = NumericRange(-max_physical_torque, max_physical_torque).clamp(torque)
        external_torque = self.state.external_torque

        # If we have reached a hard stop and are applying torque towards it, fully cancel it out
        if self._get_param(RPS.mech_pos) >= self.state.hard_stop_range.max and torque > 0:
            external_torque = min(external_torque, -torque)
        elif self._get_param(RPS.mech_pos) <= self.state.hard_stop_range.min and torque < 0:
            external_torque = max(external_torque, -torque)

        # Apply the torque to the motor
        acc = (torque + external_torque) / self.state.moment_of_inertia
        velocity = self._get_param(RPS.mech_vel) + acc * dt

        # Can only apply a max velocity
        if self._get_param(RPS.run_mode) == RobstrideRunMode.Position:
            max_velocity = self._get_param(RPS.vel_max)
        elif self._get_param(RPS.run_mode) == RobstrideRunMode.Velocity:
            max_velocity = self._get_param(RPS.spd_ref)
        else:
            raise NotImplementedError(f"Unimplemented _apply_torque vel limit: {self._get_param(RPS.run_mode)}")
        
        max_velocity = max(max_velocity, FB_BOUNDS.VELOCITY_MAP[self.version].max)
        if velocity > max_velocity:
            velocity = max_velocity
        elif velocity < -max_velocity:
            velocity = -max_velocity
        
        # Update the position and torque
        new_pos = self._get_param(RPS.mech_pos) + velocity * dt
        update_torque = torque

        if not self.state.hard_stop_range.min < new_pos < self.state.hard_stop_range.max:
            new_pos = self.state.hard_stop_range.clamp(new_pos)
            velocity = 0.0
            update_torque = max_physical_torque if torque > 0 else -max_physical_torque
        
        self._update_param(RPS.torque, update_torque)
        self._update_param(RPS.mech_vel, velocity)
        self._update_param(RPS.mech_pos, new_pos)
    
    def _check_send_fault_feedback(self) -> None:
        """Check if we should send a fault feedback message."""
        if len(self.state.errors) == 0 or self.state.sent_fault_feedback:
            return
        
        can_id = self._vmsg_can_id(MotorMsg.FaultFeedback, self.motor_id, self.state.last_host_id, e_byte=0)
        data = self.state.get_fault_feedback_bytes() + bytes([0, 0, 0, 0])
        self.comms.cansend(self.iface, True, can_id, data)
        self.state.sent_fault_feedback = True

    def _simulate_position_mode(self, dt: float) -> float:
        """Simulate position mode and return the new torque to apply"""
        target_angle = self._get_param(RPS.loc_ref)
        current_angle = self._get_param(RPS.mech_pos)

        # P
        error = target_angle - current_angle
        if self.state.last_error is None:
            self.state.last_error = error
        
        self.state.integrals_window.append(error * dt)
        if len(self.state.integrals_window) > self.state.integrals_window_size:
            self.state.integrals_window = self.state.integrals_window[1:]
        p = self._get_param(RPS.loc_kp) * error

        # I
        i = self.state.ki * sum(self.state.integrals_window)

        # D
        d_raw = (error - self.state.last_error) / dt
        if self.state.d_filt is None:
            self.state.d_filt = d_raw
        
        self.state.d_filt = d_raw * self.state.d_alpha + self.state.d_filt * (1 - self.state.d_alpha)
        d = self.state.op_kd * self.state.d_filt

        self.state.last_error = error

        # Total torque
        total_torque = p + i + d
        max_torque = min(
            abs(self._get_param(RPS.limit_torque)), 
            abs(self._get_param(RPS.acc_set)) * self.state.moment_of_inertia
        )
        return NumericRange(-max_torque, max_torque).clamp(total_torque)
    
    def close(self) -> None:
        """Close the virtual Robstride motor."""
        self.comms.remove_callback(self.handle_message)


# These are pre-computed for doing operation control command and feedback message mapping. Makes it noticeably faster.
_POS_MAP_PACK = {k: (65535.0 / (v[1] - v[0]), v[0]) for k, v in FB_BOUNDS.ANGLE_MAP.items()}
_VEL_MAP_PACK = {k: (65535.0 / (v[1] - v[0]), v[0]) for k, v in FB_BOUNDS.VELOCITY_MAP.items()}
_TORQUE_MAP_PACK = {k: (65535.0 / (v[1] - v[0]), v[0]) for k, v in FB_BOUNDS.TORQUE_MAP.items()}

_POS_MAP_UNPACK = {k: (1.0 / v[0], v[1]) for k, v in _POS_MAP_PACK.items()}
_VEL_MAP_UNPACK = {k: (1.0 / v[0], v[1]) for k, v in _VEL_MAP_PACK.items()}
_TORQUE_MAP_UNPACK = {k: (1.0 / v[0], v[1]) for k, v in _TORQUE_MAP_PACK.items()}

_KP_MAP_UNPACK = {k: ((v[1] - v[0]) / 65535.0, v[0]) for k, v in OP_CMD.KP_BOUNDS_MAP.items()}
_KD_MAP_UNPACK = {k: ((v[1] - v[0]) / 65535.0, v[0]) for k, v in OP_CMD.KD_BOUNDS_MAP.items()}
