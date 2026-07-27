import numpy as np
from feathersdk.configs import PyDFrozenBaseModel, PyDField
from feathersdk.telemetry.data_monitor import ParquetDataMonitorConfig, ParquetDataMonitor, DataBlockDtype
from feathersdk.utils.feathertypes import Optional
from feathersdk.comms.comms_manager import get_comms_manager
from feathersdk.robot.robot_module import RobotModule
from feathersdk.robot.actuators.ezmotion.ezmotion import EZMotionMotor


class DataMonitorServiceConfig(PyDFrozenBaseModel):
    """Configuration for the data monitor service."""
    module_name: str = PyDField(default="data_monitor_service")
    """The name of the module."""
    can_message_monitor_enabled: bool = PyDField(default=True)
    """Whether to enable the CAN message monitor."""
    can_message_monitor_buffer_size: int = PyDField(default=10_000)
    """The buffer size for the CAN message monitor."""
    can_message_monitor_flush_interval: float = PyDField(default=1.0)
    """The flush interval for the CAN message monitor."""
    ezmotion_monitor_enabled: bool = PyDField(default=True)
    """Whether to enable the EZMotion monitor."""
    ezmotion_monitor_buffer_size: int = PyDField(default=10_000)
    """The buffer size for the EZMotion monitor."""
    ezmotion_monitor_flush_interval: float = PyDField(default=1.0)
    """The flush interval for the EZMotion monitor."""


class DataMonitorService(RobotModule[DataMonitorServiceConfig]):
    """A service that monitors data and writes it to a parquet file."""
    config: DataMonitorServiceConfig
    """The configuration for the data monitor service."""

    can_message_monitor_recv: Optional[ParquetDataMonitor] = None
    """The CAN message monitor for received messages. Keeps track of every CAN message sent and received."""
    can_message_monitor_sent: Optional[ParquetDataMonitor] = None
    """The CAN message monitor for sent messages. Keeps track of every CAN message sent and received."""

    ezmotion_monitor: Optional[ParquetDataMonitor] = None
    """The EZMotion monitor. Keeps track of every EZMotion parameter read and written."""

    def __init__(self, config: DataMonitorServiceConfig) -> None:
        super().__init__(config)
        self.comms = get_comms_manager()

        if self.config.can_message_monitor_enabled:
            self.can_message_monitor_recv = ParquetDataMonitor(
                config=ParquetDataMonitorConfig(
                    name="can_message_monitor_recv",
                    column_schema=[("col", DataBlockDtype(np.uint8, self.comms._n_can_msg_cols))],
                    buffer_size=self.config.can_message_monitor_buffer_size,
                    flush_interval=self.config.can_message_monitor_flush_interval,
                )
            )
            self.can_message_monitor_sent = ParquetDataMonitor(
                config=ParquetDataMonitorConfig(
                    name="can_message_monitor_sent",
                    column_schema=[("col", DataBlockDtype(np.uint8, self.comms._n_can_msg_cols))],
                    buffer_size=self.config.can_message_monitor_buffer_size,
                    flush_interval=self.config.can_message_monitor_flush_interval,
                )
            )
            self.comms._can_message_monitor_recv = self.can_message_monitor_recv
            self.comms._can_message_monitor_sent = self.can_message_monitor_sent

        if self.config.ezmotion_monitor_enabled:
            self.ezmotion_monitor = ParquetDataMonitor(
                config=ParquetDataMonitorConfig(
                    name="ezmotion_monitor",
                    column_schema=[("cmd_type", np.uint8), ("value", np.float32), ("command", np.uint16), ("subindex", np.uint8)],
                    buffer_size=self.config.ezmotion_monitor_buffer_size,
                    flush_interval=self.config.ezmotion_monitor_flush_interval,
                )
            )
    
    def _abort_impl(self) -> None:
        if self.can_message_monitor_recv is not None:
            with self.comms._pause_processing_and_lock():
                self.comms._can_message_monitor_recv = None
            self.can_message_monitor_recv.abort()
        if self.can_message_monitor_sent is not None:
            with self.comms._pause_processing_and_lock():
                self.comms._can_message_monitor_sent = None
            self.can_message_monitor_sent.abort()
        if self.ezmotion_monitor is not None:
            self.ezmotion_monitor.abort()

