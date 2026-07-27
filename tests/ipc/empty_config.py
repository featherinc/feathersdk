from feathersdk.robot.robot import FeatherRobotConfig
from feathersdk.configs import export_config


empty_config = FeatherRobotConfig(
    version="0.0.0",
    set_atexit_handler=True,
    set_signal_handlers=True,
    enable_cans_during_find=False,
    logging_config=None,
    comms_manager_config=None,
    data_monitor_service_config=None,
    battery_service_config=None,
    neck_system_config=None,
    torso_system_config=None,
    navigation_system_config=None,
    arms_system_config=None,
)

export_config(empty_config)
