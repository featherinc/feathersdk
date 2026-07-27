import time

from feathersdk.utils import Steppable, UniqueEnum, FeatherTime, currtime, format_exc, get_system_state_dir
from smbus2 import SMBus, i2c_msg
from feathersdk.utils import FeatherShellProcess, FeatherThread
from feathersdk.utils.feathertypes import Optional, Self, Union, Path
from feathersdk.logging import info
from feathersdk.configs import PyDFrozenBaseModel, PyDField, PathField, pyd_model_validator
from feathersdk.robot.robot_module import RobotModule, RobotModuleConfig
import json


PICO_MAIN_PATH = Path(__file__).parent / "pico_main.py"


class PicoConfig(PyDFrozenBaseModel):
    """Configuration for the Raspberry Pi Pico."""
    gpio_pin: int = PyDField(ge=0, lt=32, default=26)
    """The GPIO pin to use to read the battery voltage."""
    pico_read_timeout: float = PyDField(ge=0.1, lt=10, default=1.0)
    """The timeout to use when reading the battery voltage from the Pico."""


class ADS1115Config(PyDFrozenBaseModel):
    """Configuration for the ADS1115 ADC."""
    i2c_bus: int = PyDField(ge=0, lt=10, default=1)
    """The I2C bus to use to read the battery voltage."""
    i2c_addr: int = PyDField(ge=0, lt=256, default=0x48)
    """The I2C address to use to read the battery voltage."""
    config_reg: int = PyDField(ge=0, lt=256, default=0x01)
    """The config register to use to read the battery voltage."""
    conv_reg: int = PyDField(ge=0, lt=256, default=0x00)
    """The conversion register to use to read the battery voltage."""


ADCConfigType = Union[PicoConfig, ADS1115Config]


class BatteryServiceConfig(RobotModuleConfig):
    """Configuration for the battery service."""
    module_name: str = PyDField(default="battery_service")
    """The name of the module."""
    rated_voltage: float = PyDField(gt=0, lt=100)
    """The rated voltage of the battery."""
    capacity_amp_hours: float = PyDField(gt=0, lt=500)
    """The total sum capacity of all batteries in amp-hours."""
    num_batteries: int = PyDField(gt=0, lt=5)
    """The number of batteries in the system."""
    min_voltage: float = PyDField(gt=0, lt=100)
    """The minimum voltage the battery reaches before it dies."""
    max_voltage: float = PyDField(gt=0, lt=100)
    """The maximum voltage the battery will reach when it is fully charged."""
    estop_voltage_threshold: float = PyDField(gt=0, lt=100)
    """The voltage threshold at which the emergency stop is determined to be triggered."""
    adc_config: ADCConfigType
    """The configuration for the ADC."""
    power_state_path: PathField = PyDField(default_factory=lambda: get_system_state_dir() / "power_state.json")
    """The path to the power state file."""
    operating_frequency: float = PyDField(gt=0, lt=10000, default=10.0)
    """The frequency at which the battery service should run."""
    sleep_between_steps: bool = PyDField(default=True)
    """Whether to sleep between steps to maintain the operating frequency."""

    @pyd_model_validator(mode="after")
    def _voltages_ordered(self) -> Self:
        if self.rated_voltage >= self.max_voltage:
            raise ValueError(f"{self.rated_voltage=} must be less than {self.max_voltage=}")
        if self.min_voltage >= self.max_voltage:
            raise ValueError(f"{self.min_voltage=} must be less than {self.max_voltage=}")
        if self.estop_voltage_threshold > self.rated_voltage:
            raise ValueError(f"{self.estop_voltage_threshold=} must be less than or equal to {self.rated_voltage=}")
        if self.estop_voltage_threshold > self.min_voltage:
            raise ValueError(f"{self.estop_voltage_threshold=} must be less than or equal to {self.min_voltage=}")
        return self


def i2c_write(bus: SMBus, addr: int, data: list[int]):
    """Write data to I2C device."""
    bus.i2c_rdwr(i2c_msg.write(addr, data))


def i2c_read(bus: SMBus, addr: int, reg: int, length: int) -> list[int]:
    """Read data from I2C device register."""
    write = i2c_msg.write(addr, [reg])
    read = i2c_msg.read(addr, length)
    bus.i2c_rdwr(write, read)
    return list(read)


class BatteryState(PyDFrozenBaseModel):
    """State of the battery."""
    monitor_start_time: FeatherTime
    """The time the monitor started."""
    last_estop_pressed_time: FeatherTime
    """The time the emergency stop was pressed."""
    last_estop_released_time: FeatherTime
    """The time the emergency stop was released."""
    last_reliable_seen_voltage: float
    """The last reliable seen voltage."""
    state_update_time: FeatherTime
    """The time the state was last updated."""
    error: Optional[str] = None
    """The error message if the state is not valid."""


class BatteryStateReadError(Exception):
    """Error reading the battery state."""


def read_last_battery_state(power_state_path: Path) -> BatteryState:
    """Read the last battery state from the power state path."""
    text = "text wasn't read"
    for _ in range(5):
        try:
            text = power_state_path.read_text()
            if text is not None and text.strip() != "":
                break
        except (PermissionError, FileNotFoundError) as e:
            text = f"text wasn't read due to error: {e}"
        time.sleep(0.005)
    
    try:
        return BatteryState(**json.loads(text))
    except Exception:
        raise BatteryStateReadError(
            f"Failed reading battery state {power_state_path}: \n\"{text}\"\n\nDue to error: {format_exc()}"
        )


def _get_battery_voltage_pico(_config: PicoConfig) -> float:
    """Get current battery voltage from Raspberry Pi Pico."""
    proc = FeatherShellProcess(["/usr/bin/python", "-m", "mpremote", "run", PICO_MAIN_PATH])
    proc.wait(timeout=_config.pico_read_timeout)
    result = proc.get_result().assert_success()
    if result.stdout is None or result.stdout.strip() == "":
        raise ValueError(f"Failed reading voltage from Pico - got bad result or stdout: {result}, {result.stdout}")
    
    return list(map(float, result.stdout.strip().split()))[0]


def _get_battery_voltage_ads1115(config: ADS1115Config) -> float:
    """Get current battery voltage from I2C ADC."""
    with SMBus(config.i2c_bus) as bus:
        # Configure ADS1115
        ads1115_config = [
            config.config_reg,
            0xC0,  # AIN0, single-shot, PGA bits
            0x83   # 128 SPS, comparator disabled
        ]
        i2c_write(bus, config.i2c_addr, ads1115_config)

        time.sleep(0.009)
        data = i2c_read(bus, config.i2c_addr, config.conv_reg, 2)

        # Combine bytes (signed 16-bit)
        raw_adc = (data[0] << 8) | data[1]
        if raw_adc & 0x8000:
            raw_adc -= 0x10000

        # Convert to voltage (ADS1115 input) and apply resistor divider scaling (same as C code)
        return ((raw_adc * 6.114) / 32768.0) * 11


def get_battery_voltage(config: BatteryServiceConfig) -> Union[float, str, None]:
    """Shouldn't call from feathersdk. Only used by battery daemon."""
    try:
        if isinstance(config.adc_config, PicoConfig):
            ret_val = _get_battery_voltage_pico(config.adc_config)
        elif isinstance(config.adc_config, ADS1115Config):
            ret_val = _get_battery_voltage_ads1115(config.adc_config)
        else:
            raise NotImplementedError(f"Unimplemented ADC type: {config.adc_config}")
    except Exception as e:
        return format_exc()
    
    return None if ret_val is None or ret_val < 0.0 or ret_val > config.estop_voltage_threshold * 1.5 else ret_val


class PowerEvent(UniqueEnum):
    """Power system events."""
    POWER_OFF = 1
    POWER_RESTORED = 2
    POWER_UNHEALTHY = 3  # When we lose connection to the battery daemon


class BatteryService(RobotModule[BatteryServiceConfig]):
    """System for battery monitoring and power event management."""

    def __init__(self, config: BatteryServiceConfig):
        self.power_event_listeners = []
        self.last_state = read_last_battery_state(self.config.power_state_path)
        self._thread = FeatherThread(
            step_target=self._thread_step,
            run_once=False,
            name="battery_service",
            operating_frequency=self.config.operating_frequency,
            sleep_between_steps=self.config.sleep_between_steps,
        )

    def add_power_event_listener(self, listener):
        """Add a power event listener.
        
        Args:
            listener (PowerEventListener): Listener to receive power event notifications
        """
        self.power_event_listeners.append(listener)

    def remove_power_event_listener(self, listener):
        """Remove a power event listener.
        
        Args:
            listener (PowerEventListener): Listener to remove
        """
        self.power_event_listeners.remove(listener)

    def notify_power_event_listeners(self, event: PowerEvent):
        """Notify all registered listeners of a power event.
        
        Args:
            event (PowerEvent): The power event to notify listeners about
        """
        for listener in self.power_event_listeners:
            listener.on_power_event(event)

    def is_estop_pressed(self):
        """Check if emergency stop is pressed based on battery voltage.
        
        Returns:
            bool: True if battery voltage is below ESTOP threshold, False otherwise
        """
        return self.last_state.last_reliable_seen_voltage < self.config.estop_voltage_threshold

    def last_powered_up_time(self):
        """Get the last time the system was powered up.
        
        Returns the maximum of current boot time and last estop release time.
        
        Returns:
            float: Timestamp of last power-up event
        """
        return max(self.last_state.monitor_start_time, self.last_state.last_estop_released_time)
    
    def _thread_step(self):
        """Update the last battery state."""
        prev_state, self.last_state = self.last_state, read_last_battery_state(self.config.power_state_path)
        if self.last_state.last_estop_pressed_time != prev_state.last_estop_pressed_time:
            info(f"New power event `POWER_OFF`: {self.last_state}")
            self.notify_power_event_listeners(PowerEvent.POWER_OFF)
        if self.last_state.last_estop_released_time != prev_state.last_estop_released_time:
            info(f"New power event `POWER_RESTORED`: {self.last_state}")
            self.notify_power_event_listeners(PowerEvent.POWER_RESTORED)
        if self.last_state.state_update_time - prev_state.state_update_time > 10.0:
            info(f"New power event `POWER_UNHEALTHY`: {self.last_state}")
            self.notify_power_event_listeners(PowerEvent.POWER_UNHEALTHY)
    
    def _abort_impl(self) -> None:
        pass
    
    def get_estimated_battery_percentage(self):
        """Get estimated battery percentage based on the last reliable seen voltage."""
        voltage = max(self.config.min_voltage, min(self.last_state.last_reliable_seen_voltage, self.config.max_voltage))
        return (voltage - self.config.min_voltage) / (self.config.max_voltage - self.config.min_voltage) * 100


class PowerMonitor(Steppable):
    """Class used by feather deamon to monitor battery voltage"""

    def __init__(self, config: BatteryServiceConfig):
        self.config = config
        super().__init__(
            operating_frequency=self.config.operating_frequency, 
            sleep_between_steps=self.config.sleep_between_steps,
        )

        self.num_null_reads = 0
        self.last_state = BatteryState(
            monitor_start_time=currtime(),
            last_estop_pressed_time=FeatherTime(0),
            last_estop_released_time=FeatherTime(0),
            last_reliable_seen_voltage=-1,
            state_update_time=currtime(),
            error=None
        )

        if not self.config.power_state_path.parent.exists():
            self.config.power_state_path.parent.mkdir(parents=True, exist_ok=True)
            self.config.power_state_path.parent.chmod(0o777)
    
    def set_new_state(self, new_voltage: float, error: Optional[str] = None):
        """Set the new state of the battery."""
        estop_v = self.config.estop_voltage_threshold
        estop_pressed_time = self.last_state.last_estop_pressed_time
        estop_released_time = self.last_state.last_estop_released_time
        
        if new_voltage < estop_v and self.last_state.last_estop_pressed_time == 0:
            estop_pressed_time = currtime()  # If we start below estop threshold, trigger estop
        elif new_voltage < estop_v and self.last_state.last_reliable_seen_voltage >= estop_v:
            estop_pressed_time = currtime()  # Normal triggering of estop
        elif new_voltage > estop_v and self.last_state.last_reliable_seen_voltage < estop_v:
            estop_released_time = currtime()  # Normal releasing of estop
        
        self.last_state = BatteryState(
            monitor_start_time=self.last_state.monitor_start_time,
            last_estop_pressed_time=estop_pressed_time,
            last_estop_released_time=estop_released_time,
            last_reliable_seen_voltage=new_voltage,
            state_update_time=currtime(),
            error=error
        )

        self.last_state.json_dump(self.config.power_state_path, perms=0o666)
    
    def _step_impl(self):
        new_voltage = get_battery_voltage(self.config)

        if isinstance(new_voltage, str):
            self.set_new_state(0.0, error=new_voltage)
            return

        # If we read too many nulls in a row, set monitoring to unhealthy
        if new_voltage is None:
            self.num_null_reads += 1
            if self.num_null_reads > self.config.operating_frequency * 5:  # 5 seconds of null reads
                self.set_new_state(0.0, error="No voltage read for 5 seconds")
                self.num_null_reads = 0
            return
        
        self.set_new_state(new_voltage)
        self.num_null_reads = 0
