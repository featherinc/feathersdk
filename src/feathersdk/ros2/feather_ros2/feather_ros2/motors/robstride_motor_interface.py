from feather_ros2_msgs.srv import RobstrideEnableMotor, RobstrideDisableMotor, RobstrideSetMotorRunMode, \
    RobstrideSetMotorPosition, RobstrideSetMotorVelocity, RobstrideSetMotorCurrent, RobstrideSetMotorTorqueLimit, \
    RobstrideMotorOperationCommand

from feathersdk.robot.actuators.robstride import RobstrideRunMode
from feathersdk.robot.actuators.robstride.robstride_motor import RobstrideMotor
from feathersdk.utils.feathertypes import TYPE_CHECKING

if TYPE_CHECKING:
    from feather_ros2.robot_node import FeatherRobotNode
    from feather_ros2.interface_base import InterfaceBase


class RobstrideMotorInterface(InterfaceBase):
    """Creates ROS 2 services and a telemetry publisher for a single Robstride motor."""

    def __init__(self, node: 'FeatherRobotNode', motor: RobstrideMotor, namespace: str) -> None:
        super().__init__(node, namespace)
        self._motor = motor
        self._register_service(RobstrideEnableMotor, 'enable', 
            lambda req: self._motor.enable(block=req.block))
        self._register_service(RobstrideDisableMotor, 'disable', 
            lambda req: self._motor.disable(clear_faults=req.clear_faults, block=req.block))
        self._register_service(RobstrideSetMotorRunMode, 'set_run_mode', 
            lambda req: self._motor.set_run_mode(RobstrideRunMode(req.run_mode), block=req.block))
        self._register_service(RobstrideSetMotorPosition, 'set_target_position', 
            lambda req: self._motor.set_target_position(req.position, block=req.block))
        self._register_service(RobstrideSetMotorVelocity, 'set_target_velocity', 
            lambda req: self._motor.set_target_velocity(req.velocity, block=req.block))
        self._register_service(RobstrideSetMotorCurrent, 'set_target_current', 
            lambda req: self._motor.set_target_current(req.current, block=req.block))
        self._register_service(RobstrideSetMotorTorqueLimit, 'set_limit_torque', 
            lambda req: self._motor.set_limit_torque(req.torque_limit, block=req.block))
        self._register_service(RobstrideMotorOperationCommand, 'operation_command', 
            lambda req: self._motor.operation_command(req.torque, req.angle, req.velocity, req.kp, req.kd))

