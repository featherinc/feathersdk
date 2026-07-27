"""Main lifecycle node for the Feather ROS 2 wrapper.

Process model
-------------
On configure: spawn a FeatherServer subprocess (or connect to an existing one) using
  feathersdk.ipc.initialize_feather_client.  All SDK calls from ROS callbacks go through
  the IPC socket on a single threading.Lock to prevent interleaved messages.

On deactivate: cancel timers; reject all new service / action goals.

On cleanup / shutdown: disconnect and terminate the FeatherServer subprocess.
"""
from feathersdk.robot.robot import initialize_feather_system
from feathersdk.utils import FeatherThreadLock
from feathersdk.utils.feathertypes import Callable, Any

import rclpy
from rclpy.lifecycle import LifecycleNode, TransitionCallbackReturn
from rclpy.executors import MultiThreadedExecutor

from std_srvs.srv import Trigger
from feather_ros2_msgs.srv import RobotGetConfiguration
from feather_ros2.systems import ArmsInterface, NeckInterface, TorsoInterface, NavigationInterface


class FeatherRobotNode(LifecycleNode):
    """Lifecycle node that wraps the FeatherRobot."""

    def __init__(self):
        super().__init__('feather_robot_node')

        # Shared state — checked by all interface callbacks
        self._active = False
        self._lock = FeatherThreadLock(name='ros_robot_node_lock', timeout=0.2)
        self._robot = None

        # Interface objects (created in on_configure)
        self._arms_iface = None
        self._neck_iface = None
        self._torso_iface = None
        self._nav_iface = None

        # Robot-level services (abort after configure)
        self._get_configuration_srv = None
        self._abort_srv = None

        # Declare parameters
        self.declare_parameter('config_path', rclpy.Parameter.Type.STRING)

    # ------------------------------------------------------------------ lifecycle
    def on_configure(self, state):
        self.get_logger().info('Configuring FeatherRobotNode...')
        try:
            self._robot = initialize_feather_system(self.get_parameter('config_path').value, ros_node=self)
        except Exception as exc:
            self.get_logger().error(f'Failed to initialize FeatherRobot: {exc}')
            return TransitionCallbackReturn.FAILURE

        # Create robot-level services
        self._abort_srv = self.create_service(Trigger, 'robot/abort', 
            lambda req, resp: self._call(self._robot.abort, resp))
        self._get_configuration_srv = self.create_service(RobotGetConfiguration, 'robot/get_configuration', 
            lambda req, resp: self._call(self._get_configuration, resp, ret_data=True))

        # Create all lower interface services
        self._create_interfaces()

        self.get_logger().info('FeatherRobotNode configured successfully.')
        return TransitionCallbackReturn.SUCCESS

    def on_activate(self, state):
        self._active = True
        self.get_logger().info('FeatherRobotNode activated!')
        return TransitionCallbackReturn.SUCCESS

    def on_deactivate(self, state):
        self._active = False
        self.get_logger().info('Deactivated FeatherRobotNode')
        return TransitionCallbackReturn.SUCCESS

    def on_cleanup(self, state):
        self.get_logger().info('Cleaning up FeatherRobotNode...')
        self._robot.abort()
        return TransitionCallbackReturn.SUCCESS

    def on_shutdown(self, state):
        self.get_logger().info('Shutting down FeatherRobotNode...')
        self._robot.abort()
        return TransitionCallbackReturn.SUCCESS

    # ------------------------------------------------------------------ interface creation
    def _create_interfaces(self):
        self._arms_iface = ArmsInterface(self, self._robot) if self._robot.arms_system is not None else None
        self._neck_iface = NeckInterface(self, self._robot) if self._robot.neck_system is not None else None
        self._torso_iface = TorsoInterface(self, self._robot) if self._robot.torso_system is not None else None
        self._nav_iface = NavigationInterface(self, self._robot) if self._robot.navigation_system is not None else None

    # ------------------------------------------------------------------ helper methods
    def _call(self, fn: Callable, response: Any, ret_data: bool = False):
        if not self._active:
            response.success, response.message = False, 'Node not active'
        
        try:
            with self._lock:
                data = fn()
                if ret_data:
                    response.data = data
                response.success, response.message = True, ''
        except Exception as exc:
            response.success, response.message = False, str(exc)
        
        return response
    
    def _get_configuration(self) -> bytes:
        return self._robot.get_configuration()


def main(args=None):
    rclpy.init(args=args)
    node = FeatherRobotNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    
    try:
        executor.spin()
    finally:
        try:
            print(f"Triggering shutdown", flush=True)
            node._robot.abort()
        except Exception:
            pass
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
