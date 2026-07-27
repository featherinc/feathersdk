from rclpy.action import ActionServer, CancelResponse, GoalResponse

from feather_ros2_msgs.srv import TorsoGoTo, TorsoGetHeight
from feather_ros2_msgs.action import RecalibrateSystem

from feather_ros2.interface_base import InterfaceBase
from feathersdk.robot.robot import FeatherRobot
from feathersdk.utils.feathertypes import TYPE_CHECKING

if TYPE_CHECKING:
    from feather_ros2.robot_node import FeatherRobotNode

class TorsoInterface(InterfaceBase):
    """ROS 2 services and actions for the EZMotionTorsoSystem."""

    def __init__(self, node: 'FeatherRobotNode', robot: FeatherRobot) -> None:
        super().__init__(node, 'torso')
        self._torso = robot.torso_system
        self._is_calibrating = False

        # Set up motor interfaces and services
        self._register_actuators(self._torso.actuators_by_name.values())
        self._register_service(TorsoGoTo, 'go_to', 
            lambda req: self._torso.go_to(height=req.height_mm, velocity=req.velocity_mm_per_s))
        self._register_service(TorsoGetHeight, 'get_height', lambda req: self._torso.get_height())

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

        feedback.status_message = 'Starting torso recalibration...'
        feedback.progress = 0.0
        goal_handle.publish_feedback(feedback)

        with self._lock:
            try:
                self._torso.recalibrate(allow_load=goal_handle.request.allow_load, block=True)
                result.success = True
                result.message = ''
            except Exception as exc:
                result.success = False
                result.message = str(exc)

        self._is_calibrating = False
        feedback.status_message = 'Torso recalibration complete'
        feedback.progress = 1.0
        goal_handle.publish_feedback(feedback)
        goal_handle.succeed()
        return result