import pytest
from feathersdk.robot.actuators import Actuator, TActuatorConfig, ActuatorConfig
from feathersdk.robot.message_router import MessageRouter
from feathersdk.robot.actuators import RobstrideMotor, EZMotionMotor, RobstrideMotorConfig, EZMotionMotorConfig
from feathersdk.utils.feathertypes import Any


class _FakeRobot:
    def __init__(self, actuators_by_id: dict[int, Actuator[TActuatorConfig]]):
        self.actuators_by_id = actuators_by_id


def test_message_router_selects_correct_callback():
    rob1 = RobstrideMotor(RobstrideMotorConfig._test_default(id=1), None)
    rob2 = RobstrideMotor(RobstrideMotorConfig._test_default(id=2), None)
    ez5 = EZMotionMotor(EZMotionMotorConfig._test_default(id=5), None)

    class UnknownActuatorConfig(ActuatorConfig): pass
    class UnknownActuator(Actuator[UnknownActuatorConfig]):
        def _on_endpoint_found(self) -> None: pass
        def enable(self, **kwargs: Any) -> None: pass
        def disable(self, **kwargs: Any) -> None: pass
        def _probe_endpoint(self, endpoint: str) -> bool: return True
        def _calibrate(self, allow_load: bool = False) -> None: pass

    unk12 = UnknownActuator(UnknownActuatorConfig._test_default(id=12), None)

    for actuators_by_id in [
        {rob1.config.id: rob1},
        {ez5.config.id: ez5},
        {rob1.config.id: rob1, rob2.config.id: rob2, ez5.config.id: ez5},
    ]:
        router = MessageRouter(_FakeRobot(actuators_by_id))
        assert router._determine_can_callback() == router._on_can_only_robstride_motors
    
    with pytest.raises(NotImplementedError, match="Unknown actuator types to determine message routing function"):
        MessageRouter(_FakeRobot({rob1.config.id: rob1, rob2.config.id: rob2, ez5.config.id: ez5, unk12.config.id: unk12}))
