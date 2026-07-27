from rclpy.action import ActionServer, CancelResponse, GoalResponse

from feather_ros2_msgs.srv import NavigationOrientAndMove, NavigationRotateInPlace, NavigationSetSpeed
from feather_ros2_msgs.action import RecalibrateSystem
from feather_ros2.interface_base import InterfaceBase
from feathersdk.utils.feathertypes import TYPE_CHECKING
from feathersdk.robot.robot import FeatherRobot

if TYPE_CHECKING:
    from feather_ros2.robot_node import FeatherRobotNode


class NavigationInterface(InterfaceBase):
    """ROS 2 services, actions, and cmd_vel subscriber for the ThreeWheelSwerveSystem."""

    def __init__(self, node: 'FeatherRobotNode', robot: FeatherRobot) -> None:
        super().__init__(node, 'navigation')
        self._nav = robot.navigation_system
        self._is_calibrating = False

        # Set up motor interfaces and services
        self._register_actuators(self._nav.actuators_by_name.values())
        self._register_service(NavigationOrientAndMove, 'orient_and_move', 
            lambda req: self._nav.orient_and_move(angle=req.angle, motor_velocity=req.motor_velocity, block=req.block))
        self._register_service(NavigationRotateInPlace, 'rotate_in_place', 
            lambda req: self._nav.rotate_in_place(motor_velocity=req.motor_velocity, block=req.block))
        self._register_service(NavigationSetSpeed, 'set_speed', 
            lambda req: self._nav.set_speed(motor_velocity=req.motor_velocity, block=req.block))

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

        feedback.status_message = 'Starting navigation recalibration...'
        feedback.progress = 0.0
        goal_handle.publish_feedback(feedback)

        with self._lock:
            try:
                self._nav.recalibrate(allow_load=goal_handle.request.allow_load)
                result.success = True
                result.message = ''
            except Exception as exc:
                result.success = False
                result.message = str(exc)

        self._is_calibrating = False
        feedback.status_message = 'Navigation recalibration complete'
        feedback.progress = 1.0
        goal_handle.publish_feedback(feedback)
        goal_handle.succeed()
        return result
