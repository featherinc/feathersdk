from feathersdk.configs import PyDField
from feathersdk.logging import info, debug
from feathersdk.robot.robot_module import RobotModule, RobotModuleConfig
from feathersdk.utils.feathertypes import TYPE_CHECKING, List, NumericType, Optional
from feathersdk.quill_defs.python_qdefs.soc_qdef import (
    SOCInitPayload, SOCReadParamPayload, SOCWriteParamPayload, SOCParam, SOC_PARAMS, _SOCParameters
)
from feathersdk.quill_defs.python_qdefs.teensy_commands_qdef import TeensyCommandOpcode
from feathersdk.utils import FeatherThread, try_log_exc, exponential_timeout, ensure

if TYPE_CHECKING:
    from feathersdk.robot.robot import FeatherRobot


INA_SHUNT_CAL_VALUE = 1473  # 0x052D: 1 mOhm shunt, ADCRANGE=0, ~53 A range


class BatteryServiceConfig(RobotModuleConfig):
    """Configuration for the battery service."""
    module_name: str = PyDField(default="battery_service")
    """The name of the module."""

    telemetry_size: int = PyDField(gt=0, lt=10_000, default=100)
    """The size of the telemetry buffer for the battery."""
    operating_frequency: float = PyDField(gt=0, lt=20.0, default=1.0)
    """The operating frequency of the battery service in Hz."""
    soc_telem_act_id: int = PyDField(gt=0, lt=127, default=0x7D)
    """The ID of the SOC telemetry (pretending that it's an actuator)."""
    param_read_timeout: float = PyDField(gt=0.0, le=5.0, default=0.5)
    """Max seconds to wait for one SOC param's telemetry to update after requesting a read."""


class BatteryService(RobotModule[BatteryServiceConfig]):
    """A service that monitors the battery."""

    PARAMS = SOC_PARAMS
    """The telemetry, read_param(), and write_param() parameters for the battery."""

    def __init__(self, config: BatteryServiceConfig, robot: 'FeatherRobot') -> None:
        # Imported here so actuator telemetry can load this package without a cycle.
        from feathersdk.robot.actuators.telemetry import ObjectTelemetry

        super().__init__(config, robot)
        self.comms = ensure(robot.comms_manager)
        self.telemetry = ObjectTelemetry[_SOCParameters](self, self.config.module_name)
        self.bus: Optional[int] = None

        self._readable_params: List[SOCParam[NumericType]] = [p for p in SOC_PARAMS if p.readable]

        pyld = SOCInitPayload._STRUCT.pack(self.config.soc_telem_act_id, False, 0, *self.telemetry.telem_inds)
        self.comms.send_teensy_message(TeensyCommandOpcode.CMD_SOC_INITIALIZE_SOC, pyld, block=True)

        self._thread = FeatherThread(
            step_target=self._thread_step,
            name="battery_service_thread",
            operating_frequency=self.config.operating_frequency,
        )

    def _find(self) -> None:
        """Find which CAN bus has the SOC board, then start polling."""
        info("Searching for SOC board...")
        for ep in range(self.comms.num_can_endpoints):
            self.bus = ep
            try:
                self.read_param(SOC_PARAMS.INA_MANUFACTURER_ID)
                info(f"Found SOC board on CAN endpoint {ep}")
                self._thread.start()
                return
            except Exception as e:
                debug(f"Didn't find SOC on CAN endpoint {ep} due to: {e}")
        self.bus = None
        raise RuntimeError("Could not find the SOC board on any CAN endpoint.")

    def read_param(self, param: SOCParam[NumericType], block: bool = True) -> None:
        """Attempt to read a SOC param and wait for the result if ``block`` is True."""
        if self.bus is None:
            raise RuntimeError("SOC board CAN endpoint is not set")
        start_time = self.telemetry.get_latest_timestamp(param, default=0.0)
        pyld = SOCReadParamPayload._STRUCT.pack(self.bus, 0, param.pcode)
        self.comms.send_teensy_message(TeensyCommandOpcode.CMD_SOC_READ_PARAM, pyld, block=True)

        if block:
            exponential_timeout(
                self.config.param_read_timeout,
                await_true=lambda: self.telemetry.get_latest_timestamp(param, default=start_time) > start_time,
                msg=f"Timed out waiting for SOC param {param.param_name}",
            )

    def write_param(self, param: SOCParam[NumericType], value: int, block: bool = True) -> None:
        """Write a SOC register. The Teensy sends the low 16 bits in the device's byte order.

        ``block`` waits for the Teensy to accept the command. A write acknowledgement does not update
        telemetry; call ``read_param`` to observe the stored value.
        """
        if self.bus is None:
            raise RuntimeError("SOC board CAN endpoint is not set")
        pyld = SOCWriteParamPayload._STRUCT.pack(self.bus, 0, param.pcode, value)
        self.comms.send_teensy_message(TeensyCommandOpcode.CMD_SOC_WRITE_PARAM, pyld, block=block)

    def get_system_voltage(self, block: bool = True):
        """Get the system voltage."""
        return self.read_param(SOC_PARAMS.BQ_VOLTAGE, block=block)

    def get_battery_percentage(self, block: bool = True):
        """Get the battery percentage."""
        return self.read_param(SOC_PARAMS.BQ_STATE_OF_CHARGE, block=block)
    
    def reset_soc(self, block: bool = True):
        return self.write_param(SOC_PARAMS.BQ_CONTROL, 0x41, block=block)
    
    def write_shunt_cal(self, block: bool = True):
        """Write the shunt calibration value to the SOC board."""
        self.write_param(SOC_PARAMS.INA_SHUNT_CAL, INA_SHUNT_CAL_VALUE, block=block)

    def _thread_step(self) -> None:
        """Read every readable SOC param once. The Teensy sends soc_bridge frames and stores replies."""
        robot = self.robot
        if robot is None or robot.global_telemetry is None or not robot.global_telemetry.is_initialized():
            return

        with try_log_exc("Error reading SOC params"):
            for param in self._readable_params:
                self.read_param(param, block=False)

    def _abort_impl(self) -> None:
        """Abort the battery service thread."""
        self._thread.terminate(block=True)
