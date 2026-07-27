import threading

from rclpy.action import ActionServer, CancelResponse, GoalResponse

from feather_ros2_msgs.srv import SetArmPosition, GetArmPosition, TriggerSafeStop
from feather_ros2_msgs.action import RecalibrateSystem
from std_srvs.srv import Trigger

from feather_ros2.motors.robstride_motor_interface import RobstrideMotorInterface
from feathersdk.robot.robot import FeatherRobot
from feathersdk.utils.feathertypes import TYPE_CHECKING

if TYPE_CHECKING:
    from feather_ros2.robot_node import FeatherRobotNode


class ArmsInterface:
    """ROS 2 services and actions for the Robstride7MArmSystem."""

    def __init__(self, node: 'FeatherRobotNode', robot: FeatherRobot) -> None:
        self._node = node
        self._robot = robot
        self._arms = robot.arms_system
        self._is_calibrating = False

        # Set up motor interfaces
        ns = 'arms'
        self._motor_ifaces = [RobstrideMotorInterface(node, m, ns) for m in self._arms.actuators_by_name.values()]

        # Set up services
        self._services = []
        for side in ('right', 'left'):
            self._services += [
                node.create_service(SetArmPosition,  f'{ns}/{side}/set_position',      self._make_set_pos_cb(side)),
                node.create_service(GetArmPosition,  f'{ns}/{side}/get_position',      self._make_get_pos_cb(side)),
            ]

        # Set up recalibration action
        self._recal_action = ActionServer(
            self._node,
            RecalibrateSystem,
            f'{ns}/recalibrate',
            execute_callback=self._recal_execute,
            goal_callback=self._recal_goal_cb,
            cancel_callback=lambda _: CancelResponse.REJECT,
        )

    def _make_set_pos_cb(self, side):
        def _cb(req, resp):
            position_dict = dict(zip(req.joint_names, req.positions))
            kwargs = {f'{side}_arm': position_dict, f'{"left" if side == "right" else "right"}_arm': {}}
            return self._call(lambda: self._arms.set_position(**kwargs), resp)
        return _cb

    def _make_get_pos_cb(self, side):
        def _cb(req, resp):
            if not self._node._active:
                resp.success = False; resp.message = 'Node not active'; return resp
            if not self._node._lock.acquire(blocking=False):
                resp.success = False; resp.message = 'Robot busy'; return resp
            try:
                all_positions = self._arms.capture_position()
                arm_positions = all_positions.get(f'{side}_arm') or {}
                resp.joint_names = list(arm_positions.keys())
                resp.positions   = [float(v) for v in arm_positions.values()]
                resp.success = True
                resp.message = ''
            except Exception as exc:
                resp.success = False; resp.message = str(exc)
            finally:
                self._node._lock.release()
            return resp
        return _cb

    def _safe_stop_cb(self, req, resp):
        return self._call(lambda: self._arms.trigger_safe_stop(), resp)

    def _exit_safe_stop_cb(self, req, resp):
        return self._call(lambda: self._arms.exit_safe_stop(), resp)

    # --------------------------------------------------------------------- recalibrate action
    def _recal_goal_cb(self, goal_handle):
        if not self._node._active or self._is_calibrating:
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _recal_execute(self, goal_handle):
        result = RecalibrateSystem.Result()
        feedback = RecalibrateSystem.Feedback()
        self._is_calibrating = True

        feedback.status_message = 'Starting arm recalibration...'
        feedback.progress = 0.0
        goal_handle.publish_feedback(feedback)

        with self._node._lock:
            try:
                self._arms.recalibrate(allow_load=goal_handle.request.allow_load)
                result.success = True
                result.message = ''
            except Exception as exc:
                result.success = False
                result.message = str(exc)

        self._is_calibrating = False
        feedback.status_message = 'Arm recalibration complete'
        feedback.progress = 1.0
        goal_handle.publish_feedback(feedback)
        goal_handle.succeed()
        return result
