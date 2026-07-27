import math

from rclpy.action import ActionServer, CancelResponse, GoalResponse

from feather_ros2_msgs.srv import NeckGoTo, NeckSetSpeed, TriggerSafeStop
from feather_ros2_msgs.action import RecalibrateSystem
from std_srvs.srv import Trigger

from feather_ros2.motors.robstride_motor_interface import RobstrideMotorInterface
from feathersdk.robot.robot import FeatherRobot
from feather_ros2.interface_base import InterfaceBase

from feathersdk.utils.feathertypes import TYPE_CHECKING

if TYPE_CHECKING:
    from feather_ros2.robot_node import FeatherRobotNode


class NeckInterface(InterfaceBase):
    """ROS 2 services and actions for the RobstrideNeckSystem."""

    def __init__(self, node: 'FeatherRobotNode', robot: FeatherRobot) -> None:
        super().__init__(node, 'neck')
        self._node = node
        self._robot = robot
        self._neck = robot.neck_system
        self._is_calibrating = False

        # Set up motor interfaces and services
        self._register_actuators(self._neck.actuators_by_name.values())
        self._register_service(NeckGoTo, 'go_to', 
            lambda req: self._neck.go_to(pitch=req.pitch, yaw=req.yaw, block=req.block))
        self._register_service(NeckSetSpeed, 'set_speed', 
            lambda req: self._neck.set_speed(pitch_speed=req.pitch_speed, yaw_speed=req.yaw_speed, block=req.block))

        # Set up recalibration action
        self._recal_action = ActionServer(
            self._node,
            RecalibrateSystem,
            f'{self._namespace}/recalibrate',
            execute_callback=self._recal_execute,
            goal_callback=self._recal_goal_cb,
            cancel_callback=lambda _: CancelResponse.REJECT,
        )

    # --------------------------------------------------------------------- recalibrate action
    def _recal_goal_cb(self, goal_handle):
        if not self._node._active or self._is_calibrating:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _recal_execute(self, goal_handle):
        result = RecalibrateSystem.Result()
        feedback = RecalibrateSystem.Feedback()
        self._is_calibrating = True

        feedback.status_message = 'Starting neck recalibration...'
        feedback.progress = 0.0
        goal_handle.publish_feedback(feedback)

        with self._lock:
            try:
                self._neck.recalibrate(allow_load=goal_handle.request.allow_load)
                result.success = True
                result.message = ''
            except Exception as exc:
                result.success = False
                result.message = str(exc)

        self._is_calibrating = False
        feedback.status_message = 'Neck recalibration complete'
        feedback.progress = 1.0
        goal_handle.publish_feedback(feedback)
        goal_handle.succeed()
        return result

