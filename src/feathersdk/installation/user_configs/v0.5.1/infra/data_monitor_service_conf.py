from feathersdk.robot.services import DataMonitorServiceConfig

data_monitor_service_config = DataMonitorServiceConfig(
    can_message_monitor_enabled=True,
    can_message_monitor_buffer_size=100_000,
    can_message_monitor_flush_interval=5.0,
)
