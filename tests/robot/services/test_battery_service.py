from unittest.mock import patch
import time
import random
import pytest
from feathersdk.utils import Path, currtime
from feathersdk.robot.services.battery_service import get_battery_voltage, PowerMonitor, read_last_battery_state, \
    BatteryService, PowerEvent, BatteryServiceConfig, PicoConfig, ADS1115Config, BatteryState, BatteryStateReadError


_RET_VOLTAGE = None


_CONFIG_PICO = BatteryServiceConfig(
    rated_voltage=48.0,
    capacity_amp_hours=50.0,
    num_batteries=2,
    min_voltage=49.0,
    max_voltage=56.0,
    estop_voltage_threshold=45.0,
    adc_config=PicoConfig(gpio_pin=26),
    power_state_path=Path("/tmp/power_state.json"),
    operating_frequency=1000.0,
    sleep_between_steps=True,
)
_CONFIG_ADS1115 = BatteryServiceConfig(
    rated_voltage=48.0,
    capacity_amp_hours=50.0,
    num_batteries=2,
    min_voltage=49.0,
    max_voltage=56.0,
    estop_voltage_threshold=45.0,
    adc_config=ADS1115Config(i2c_bus=1, i2c_addr=0x48, config_reg=0x01, conv_reg=0x00),
    power_state_path=Path("/tmp/power_state.json"),
    operating_frequency=1000.0,
    sleep_between_steps=True,
)


def _set_ret_voltage(voltage: float):
    global _RET_VOLTAGE
    _RET_VOLTAGE = voltage


def _mock_get_battery_voltage(func):
    def _mock_voltage(_config: BatteryServiceConfig):
        return _RET_VOLTAGE
    def wrapper(*args, **kwargs):
        with patch("feathersdk.robot.services.battery_service.battery._get_battery_voltage_pico", new=_mock_voltage):
            with patch("feathersdk.robot.services.battery_service.battery._get_battery_voltage_ads1115", new=_mock_voltage):
                return func(*args, **kwargs)
    return wrapper


def _step_and_read(power_monitor: PowerMonitor) -> BatteryState:
    start_time = currtime()
    power_monitor.step()
    result = read_last_battery_state(power_monitor.config.power_state_path)
    assert start_time <= result.state_update_time <= currtime()
    return result


@_mock_get_battery_voltage
def test_get_battery_voltage():
    _set_ret_voltage(53.0)
    assert get_battery_voltage(_CONFIG_PICO) == 53.0
    assert get_battery_voltage(_CONFIG_ADS1115) == 53.0

    # Negative voltages should be None
    _set_ret_voltage(-1.0)
    assert get_battery_voltage(_CONFIG_PICO) is None
    assert get_battery_voltage(_CONFIG_ADS1115) is None

    # Large values should be None
    _set_ret_voltage(_CONFIG_PICO.max_voltage * 2.0)
    assert get_battery_voltage(_CONFIG_PICO) is None
    assert get_battery_voltage(_CONFIG_ADS1115) is None


@_mock_get_battery_voltage
def test_power_monitor():
    _set_ret_voltage(31.0)
    start_time = currtime()
    power_monitor = PowerMonitor(_CONFIG_PICO)
    start_time_completed = currtime()

    if _CONFIG_PICO.power_state_path.exists():
        _CONFIG_PICO.power_state_path.unlink()
    
    time.sleep(0.3)  # Make sure this isn't being run on a machine with daemon actually running in background
    assert not _CONFIG_PICO.power_state_path.exists()

    # Initial state makes sense
    init_state = _step_and_read(power_monitor)
    assert init_state.last_reliable_seen_voltage == 31.0
    assert init_state.last_estop_pressed_time > 0
    assert init_state.last_estop_released_time == 0
    assert start_time <= init_state.monitor_start_time <= start_time_completed

    # Running again with same voltage, only thing that should change is the state update time
    temp_state = _step_and_read(power_monitor)
    assert temp_state.last_reliable_seen_voltage == 31.0
    assert temp_state.last_estop_pressed_time > 0
    assert temp_state.last_estop_released_time == 0
    assert start_time <= temp_state.monitor_start_time <= start_time_completed

    # Changing voltage back to normal, should release estop
    _set_ret_voltage(53.0)
    released_state = _step_and_read(power_monitor)
    assert released_state.last_reliable_seen_voltage == 53.0
    assert released_state.last_estop_pressed_time > 0
    assert released_state.last_estop_released_time > 0

    # Randomly picking voltage above estop threshold does not change state (except read time)
    for i in range(20):
        _set_ret_voltage(random.uniform(_CONFIG_PICO.estop_voltage_threshold + 0.1, 55.0))
        temp_state = _step_and_read(power_monitor)
        assert temp_state.monitor_start_time == init_state.monitor_start_time
        assert temp_state.last_reliable_seen_voltage == _RET_VOLTAGE
        assert temp_state.last_estop_pressed_time == released_state.last_estop_pressed_time
        assert temp_state.last_estop_released_time == released_state.last_estop_released_time

    # But, once voltage goes below estop threshold, should press estop
    _set_ret_voltage(5.0)
    estop_state = _step_and_read(power_monitor)
    assert estop_state.last_reliable_seen_voltage == 5.0
    assert released_state.last_estop_pressed_time <= estop_state.last_estop_pressed_time <= currtime()
    assert estop_state.last_estop_released_time == released_state.last_estop_released_time

    # Random voltages below estop threshold does not change state (except read time)
    for i in range(20):
        _set_ret_voltage(random.uniform(0.0, _CONFIG_PICO.estop_voltage_threshold - 0.1))
        temp_state = _step_and_read(power_monitor)
        assert temp_state.monitor_start_time == init_state.monitor_start_time
        assert temp_state.last_reliable_seen_voltage == _RET_VOLTAGE
        assert temp_state.last_estop_pressed_time == estop_state.last_estop_pressed_time
        assert temp_state.last_estop_released_time == estop_state.last_estop_released_time

    # Going back above releases estop
    _set_ret_voltage(53.0)
    multi_released_state = _step_and_read(power_monitor)
    assert multi_released_state.monitor_start_time == init_state.monitor_start_time
    assert multi_released_state.last_reliable_seen_voltage == 53.0
    assert multi_released_state.last_estop_pressed_time == estop_state.last_estop_pressed_time
    assert released_state.last_estop_released_time < multi_released_state.last_estop_released_time < currtime()


@_mock_get_battery_voltage
def test_battery_system():
    _set_ret_voltage(31.0)
    power_monitor = PowerMonitor(_CONFIG_PICO)
    if _CONFIG_PICO.power_state_path.exists():
        _CONFIG_PICO.power_state_path.unlink()

    # Creating without daemon having run should raise FileNotFoundError
    with pytest.raises(BatteryStateReadError):
        battery_system = BatteryService(_CONFIG_PICO)

    # Add in a listener to test power event notifications
    power_monitor.step()
    assert _CONFIG_PICO.power_state_path.exists()
    battery_system = BatteryService(_CONFIG_PICO)

    last_power_event = None
    class _PowerEventListener:
        def on_power_event(self, event: PowerEvent):
            nonlocal last_power_event
            last_power_event = event
    battery_system.add_power_event_listener(_PowerEventListener())
    
    # The battery system should not have notified, but is_estop_pressed is True
    assert battery_system.last_state == power_monitor.last_state
    assert last_power_event == None
    assert battery_system.is_estop_pressed()

    # No events get triggered while keeping voltage below threshold
    for i in range(20):
        _set_ret_voltage(random.uniform(0.0, _CONFIG_PICO.estop_voltage_threshold - 0.1))
        power_monitor.step()
        battery_system._thread_step()
        assert battery_system.last_state == power_monitor.last_state
        assert last_power_event == None
        assert battery_system.is_estop_pressed()

    # When voltage goes above threshold, should notify
    _set_ret_voltage(53.0)
    power_monitor.step()
    battery_system._thread_step()
    assert last_power_event == PowerEvent.POWER_RESTORED

    # And when it goes below threshold, should notify
    _set_ret_voltage(_CONFIG_PICO.estop_voltage_threshold - 1.0)
    power_monitor.step()
    battery_system._thread_step()
    assert last_power_event == PowerEvent.POWER_OFF

    # Check battery percentages is 0 at or below threshold
    assert battery_system.get_estimated_battery_percentage() == 0.0
    _set_ret_voltage(_CONFIG_PICO.estop_voltage_threshold)
    power_monitor.step()
    battery_system._thread_step()
    assert battery_system.get_estimated_battery_percentage() == 0.0

    # Battery percentage is 100 at or above threshold
    _set_ret_voltage(_CONFIG_PICO.max_voltage)
    power_monitor.step()
    battery_system._thread_step()
    assert battery_system.get_estimated_battery_percentage() == 100.0
    _set_ret_voltage(_CONFIG_PICO.max_voltage + 1.0)
    power_monitor.step()
    battery_system._thread_step()
    assert battery_system.get_estimated_battery_percentage() == 100.0

    # Battery percentage close to 50 when midway
    _set_ret_voltage((_CONFIG_PICO.max_voltage - _CONFIG_PICO.min_voltage) / 2.0 + _CONFIG_PICO.min_voltage)
    power_monitor.step()
    battery_system._thread_step()
    assert battery_system.get_estimated_battery_percentage() == pytest.approx(50.0, rel=0.01)
