import rclpy
from feathersdk.utils.feathertypes import Union
from feathersdk.robot.robot import FeatherRobotConfig
from rclpy.node import Node
from feather_ros2_msgs.srv import NavigationOrientAndMove, NavigationSetSpeed, RobotGetConfiguration
from std_srvs.srv import Trigger



CLIENT_MAP = {
    'robot': {
        'get_configuration': ('robot/get_configuration', RobotGetConfiguration),
        'abort': ('robot/abort', Trigger),
    },
    'navigation': {
        'orient_and_move': ('navigation/orient_and_move', NavigationOrientAndMove),
        'set_speed': ('navigation/set_speed', NavigationSetSpeed),
    },
}
"""Maps top-level namespaces to dict of {service_name: (service_path, service_type)}."""


class FeatherROSClient(Node):
    """ROS2 client for the Feather robot."""

    def __init__(self) -> None:
        super().__init__('feather_ros_client', namespace='feather')
        self._clients = {}

        # Create main robot client and get configuration, then set up the rest of the clients using that info
        self._create_top_level_clients('robot')
        self._robot_config = self._call_sync(self._clients['robot/get_configuration'], RobotGetConfiguration.Request())
        self._build_all_clients()

    # ------------------------------------------------------------------ API

    def move(self, angle: float, velocity: float) -> bool:
        """Orient wheels to *angle* (rad) and drive at *velocity* (rad/s)."""
        req = NavigationOrientAndMove.Request()
        req.angle          = angle
        req.motor_velocity = velocity
        return self._call_sync(self._move_cli, req)

    def stop(self) -> bool:
        """Stop the drive motors while keeping the current wheel orientation."""
        req = NavigationSetSpeed.Request()
        req.motor_velocity = 0.0
        return self._call_sync(self._speed_cli, req)

    # ------------------------------------------------------------------ helpers

    def _create_top_level_clients(self, namespace: str) -> None:
        """Create all the clients for the top-level namespace."""
        for service_name, (service_path, service_type) in CLIENT_MAP[namespace].items():
            self._clients[service_name] = self.create_client(service_type, service_path)
            if not self._clients[service_name].wait_for_service(timeout_sec=10.0):
                raise RuntimeError(f'{service_path} service not available')
            self.get_logger().debug(f'{service_path} service ready.')
    
    def _build_all_clients(self) -> None:
        """Build all the clients using the robot configuration."""
        # Build all the top-level clients
        using_confs = []
        if self._robot_config.navigation_system_config is not None:
            self._create_top_level_clients('navigation')
            using_confs.append(self._robot_config.navigation_system_config)
        if self._robot_config.arms_system_config is not None:
            self._create_top_level_clients('arms')
            using_confs.append(self._robot_config.arms_system_config)
        if self._robot_config.neck_system_config is not None:
            self._create_top_level_clients('neck')
            using_confs.append(self._robot_config.neck_system_config)
        if self._robot_config.torso_system_config is not None:
            self._create_top_level_clients('torso')
            using_confs.append(self._robot_config.torso_system_config)
        
        # Build the clients for all the actuators
        for conf in using_confs:
            raise NotImplementedError('Not implemented')

    def _call_sync(self, client, request, timeout: float = 0.5, ret_data: bool = False) -> Union[bool, bytes]:
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout)
        result = future.result()
        if result is None:
            self.get_logger().warn('Service call timed out.')
            return False
        if not result.success:
            self.get_logger().warn(f'Service returned failure: {result.message}')
        
        if ret_data:
            return result.data
        return result.success
