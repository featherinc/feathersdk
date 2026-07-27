from feather_ros2_msgs.srv import EZMotionEnableMotor, EZMotionDisableMotor

from feathersdk.utils.feathertypes import TYPE_CHECKING
from feathersdk.robot.actuators.ezmotion.ezmotion import EZMotionMotor

if TYPE_CHECKING:
    from feather_ros2.robot_node import FeatherRobotNode
    from feather_ros2.interface_base import InterfaceBase


class EZMotionMotorInterface(InterfaceBase):
    """Creates ROS 2 services and a telemetry publisher for a single EZMotion motor.

    EZMotion motors have a limited control surface compared to Robstride — only enable/disable
    are exposed at the motor level. High-level control goes through the TorsoInterface.
    """

    def __init__(self, node: 'FeatherRobotNode', motor: EZMotionMotor, namespace: str):
        super().__init__(node, namespace)
        self._motor = motor
        self._register_service(EZMotionEnableMotor, 'enable', lambda req: self._motor.enable())
        self._register_service(EZMotionDisableMotor, 'disable', lambda req: self._motor.disable())
