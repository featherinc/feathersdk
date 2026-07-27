import pytest
from feathersdk.ipc import initialize_feather_client
from feathersdk.ipc.api import _recover_getattr_funcs
from feathersdk.utils.feathertypes import Path
from feathersdk.utils import currtime, KB, timediff
from feathersdk.configs import load_configs
from feathersdk.robot.actuator_systems.neck_system import RobstrideNeckSystem
from feathersdk.comms import get_comms_manager

from ..robot.actuator_systems.virtual_actuator_system import FullRobotTestSystemConfig, FullRobotTestSystem, VirtualActuatorSystem
from feathersdk.robot.robot import FeatherRobot, FeatherRobotConfig
from feathersdk.robot.actuators import RobstrideMotor
from ..conftest import spawn_new_vcans
from .._testing_utils import assert_approx_eq, ROBSTRIDE_FLOAT_EPS


_EMPTY_CONFIG_PATH = Path(__file__).parent / "empty_config.py"
_FULL_CONFIG_PATH = Path(__file__).parent / "full_config.py"


class TestOnEmptyConfig:
    def setup_class(cls):
        cls.client = initialize_feather_client(spawn_server_with_config=_EMPTY_CONFIG_PATH)
        cls.config = load_configs(_EMPTY_CONFIG_PATH)
    
    def teardown_class(cls):
        cls.client.disconnect()
        cls.client._server_proc.abort()

        # Need to re-enable the comms manager since it was disabled when the client connected.
        object.__setattr__(get_comms_manager().config, "disable", False)
        get_comms_manager().reset()

        # Need to reset the getattr functions since they were modified by _convert_to_client().
        _recover_getattr_funcs()
    
    def test_echo(self):
        for i in range(10):
            assert self.client.echo(f"Hello, world! {i}") == f"Hello, world! {i}"

    def test_get_config(self):
        assert self.client.robot.config == self.config

    def test_echo_speed(self):
        n_messages = 3000
        msg = bytes("a" * 10 * KB, "utf-8")

        start_time = currtime()
        for _ in range(n_messages):
            self.client.echo(msg)

        msgs_per_sec = n_messages / (currtime() - start_time)
        assert msgs_per_sec > 900


class TestOnFullConfig:
    def setup_class(cls):
        cls.vcan_iface = spawn_new_vcans(1)[0]

        # Read config and start multiprocessing motors
        cls.config: FeatherRobotConfig = load_configs(_FULL_CONFIG_PATH)
        cls.full_system = FullRobotTestSystem(FullRobotTestSystemConfig(
            neck_config=cls.config.neck_system_config,
            swerve_config=cls.config.navigation_system_config,
            arms_config=cls.config.arms_system_config,
        ))
        for actuator in cls.full_system.actuators_by_name.values():
            actuator.config.set_endpoint(cls.vcan_iface)
        cls.virtual_system = VirtualActuatorSystem(cls.full_system, start_time_stepping=True, init_robot=False)

        cls.client = initialize_feather_client(spawn_server_with_config=_FULL_CONFIG_PATH)
    
    def teardown_class(cls):
        cls.client.disconnect()
        cls.client._server_proc.abort()
        cls.virtual_system.close()

        # Need to re-enable the comms manager since it was disabled when the client connected.
        object.__setattr__(get_comms_manager().config, "disable", False)
        get_comms_manager().reset()

        # Need to reset the getattr functions since they were modified by _convert_to_client().
        _recover_getattr_funcs()
    
    def test_echo(self):
        for i in range(10):
            assert self.client.echo(f"Hello, world! {i}") == f"Hello, world! {i}"
    
    def test_cant_get_non_client_attributes(self):
        neck_system = self.client.robot.neck_system
        assert isinstance(neck_system, RobstrideNeckSystem)
        with pytest.raises(AttributeError, match="Cannot get attribute `_in_calibration` on client object"):
            neck_system.pitch_motor._in_calibration
    
    def test_call_actuator_method(self):
        robot = self.client.robot
        assert isinstance(robot, FeatherRobot)

        for act in self.client.robot.actuators_by_id.values():
            if isinstance(act, RobstrideMotor):
                val = 0.322
                eps = ROBSTRIDE_FLOAT_EPS
                self.virtual_system.update_telemetry(act.name, {act.PARAM_SET.iq_ref: val})
                assert_approx_eq(val, act.read_param(act.PARAM_SET.iq_ref, block=True), rel=eps, abs=eps)
                act.write_param(act.PARAM_SET.iq_ref, val + 0.1, block=True)
                assert_approx_eq(val + 0.1, act.read_param(act.PARAM_SET.iq_ref, block=True), rel=eps, abs=eps)
            else:
                raise NotImplementedError(f"Test not implemented for actuator type: `{type(act).__name__}`")
    
    def test_motor_op_command_speed(self):
        n_seconds = 3.0

        neck = self.client.robot.neck_system
        assert isinstance(neck, RobstrideNeckSystem)

        neck.pitch_motor.disable()

        start_time = currtime()
        n_iters = 0
        while timediff(start_time) < n_seconds:
            neck.pitch_motor.operation_command(torque=1.0, angle=1.0, velocity=1.0, kp=1.0, kd=1.0, force=True)
            n_iters += 1
        
        mps = n_iters / timediff(start_time)
        assert mps > 600  # Might need to tune this better
