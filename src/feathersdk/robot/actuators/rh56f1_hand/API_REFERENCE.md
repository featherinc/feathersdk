# RH56F1 Hand - Enhanced Python API Reference

Complete reference for the enhanced Python API with per-finger data access.

## Quick Start

```python
from rh56f1_hand_enhanced import RH56F1Hand

with RH56F1Hand() as hand:
    # Get data for finger 1
    angle = hand.get_finger_angle(1)
    force = hand.get_finger_force(1)
    temp = hand.get_finger_temperature(1)
    
    print(f"Finger 1: Angle={angle}, Force={force}, Temp={temp}")
```

## Data Classes

### `FingerData`
Complete data for a single finger.

```python
@dataclass
class FingerData:
    finger_id: int        # 1-6
    position: int         # Raw position value
    angle: int            # Angle in 0.1 degree units
    force: int            # Actual force
    current: int          # Current draw (mA)
    temperature: int      # Temperature (°C)
    error: int            # Error code
    status: int           # Status word
```

### `TactileSensor`
Tactile sensor data.

```python
@dataclass
class TactileSensor:
    normal_force: int     # Normal force component
    tangential_force: int # Tangential force component
    direction: int        # Force direction
    proximity_low: int    # Proximity sensor low byte
    proximity_high: int   # Proximity sensor high byte
```

### `HandState`
Complete hand state.

```python
@dataclass
class HandState:
    fingers: List[FingerData]           # Data for all 6 fingers
    tactile_sensors: List[TactileSensor] # 5 finger + 3 palm sensors
    timestamp: float                     # Capture timestamp
```

## API Methods

### Basic Control

#### `initialize() -> bool`
Initialize the EtherCAT controller.

```python
hand = RH56F1Hand()
if hand.initialize():
    print("Initialized successfully")
```

#### `start() -> bool`
Start the real-time control loop (500Hz).

```python
if hand.start():
    print("Control loop started")
```

#### `stop() -> bool`
Stop the control loop.

```python
hand.stop()
```

#### `cleanup()`
Clean up and release resources.

```python
hand.cleanup()
```

---

### Per-Finger Data Access

#### `get_finger_position(finger_id: int) -> Optional[int]`
Get position for a specific finger.

**Parameters:**
- `finger_id`: Finger ID (1-6)

**Returns:** Position value or None

```python
pos = hand.get_finger_position(1)
print(f"Finger 1 position: {pos}")
```

#### `get_finger_angle(finger_id: int) -> Optional[int]`
Get angle for a specific finger.

**Parameters:**
- `finger_id`: Finger ID (1-6)

**Returns:** Angle in 0.1 degree units (e.g., 1700 = 170.0°)

```python
angle = hand.get_finger_angle(1)
print(f"Finger 1 angle: {angle / 10.0}°")
```

#### `get_finger_force(finger_id: int) -> Optional[int]`
Get force for a specific finger.

**Parameters:**
- `finger_id`: Finger ID (1-6)

**Returns:** Force value or None

```python
force = hand.get_finger_force(1)
```

#### `get_finger_current(finger_id: int) -> Optional[int]`
Get current draw for a specific finger.

**Parameters:**
- `finger_id`: Finger ID (1-6)

**Returns:** Current value (mA) or None

```python
current = hand.get_finger_current(1)
```

#### `get_finger_temperature(finger_id: int) -> Optional[int]`
Get temperature for a specific finger.

**Parameters:**
- `finger_id`: Finger ID (1-6)

**Returns:** Temperature (°C) or None

```python
temp = hand.get_finger_temperature(1)
```

#### `get_finger_error(finger_id: int) -> Optional[int]`
Get error code for a specific finger.

**Parameters:**
- `finger_id`: Finger ID (1-6)

**Returns:** Error code (0 = no error)

```python
error = hand.get_finger_error(1)
if error != 0:
    print(f"Finger 1 error: {error}")
```

#### `get_finger_status(finger_id: int) -> Optional[int]`
Get status word for a specific finger.

**Parameters:**
- `finger_id`: Finger ID (1-6)

**Returns:** Status word

```python
status = hand.get_finger_status(1)
print(f"Finger 1 status: 0x{status:04X}")
```

#### `get_finger_data(finger_id: int) -> Optional[FingerData]`
Get all data for a specific finger.

**Parameters:**
- `finger_id`: Finger ID (1-6)

**Returns:** FingerData object with all information

```python
data = hand.get_finger_data(1)
print(f"Finger {data.finger_id}:")
print(f"  Angle: {data.angle}")
print(f"  Force: {data.force}")
print(f"  Temperature: {data.temperature}")
```

#### `get_all_fingers_data() -> List[FingerData]`
Get data for all 6 fingers.

**Returns:** List of FingerData objects

```python
all_fingers = hand.get_all_fingers_data()
for finger in all_fingers:
    print(f"Finger {finger.finger_id}: {finger.angle}°")
```

---

### Tactile Sensors

#### `get_tactile_sensor(sensor_id: int) -> Optional[TactileSensor]`
Get tactile sensor data.

**Parameters:**
- `sensor_id`: Sensor ID (1-5 for fingers, 6-8 for palm)

**Returns:** TactileSensor object or None

```python
sensor = hand.get_tactile_sensor(1)
print(f"Normal force: {sensor.normal_force}")
print(f"Tangential force: {sensor.tangential_force}")
```

#### `get_all_tactile_sensors() -> List[TactileSensor]`
Get all tactile sensor data.

**Returns:** List of 8 TactileSensor objects (5 finger + 3 palm)

```python
sensors = hand.get_all_tactile_sensors()
for i, sensor in enumerate(sensors, 1):
    print(f"Sensor {i}: Normal={sensor.normal_force}")
```

---

### Hand State

#### `get_hand_state() -> HandState`
Get complete hand state with all data.

**Returns:** HandState object

```python
state = hand.get_hand_state()
print(f"Captured at: {state.timestamp}")
print(f"Fingers: {len(state.fingers)}")
print(f"Sensors: {len(state.tactile_sensors)}")
```

#### `print_hand_state()`
Print formatted view of complete hand state.

```python
hand.print_hand_state()
# Outputs nicely formatted table of all data
```

---

### Convenience Methods

#### `get_all_angles() -> List[int]`
Get angles for all 6 fingers.

```python
angles = hand.get_all_angles()
print(f"All angles: {angles}")
```

#### `get_all_forces() -> List[int]`
Get forces for all 6 fingers.

```python
forces = hand.get_all_forces()
```

#### `get_all_temperatures() -> List[int]`
Get temperatures for all 6 fingers.

```python
temps = hand.get_all_temperatures()
```

#### `get_all_currents() -> List[int]`
Get currents for all 6 fingers.

```python
currents = hand.get_all_currents()
```

#### `get_errors() -> Dict[int, int]`
Get error codes for all fingers (only non-zero errors).

**Returns:** Dictionary mapping finger_id to error_code

```python
errors = hand.get_errors()
if errors:
    print(f"Errors detected: {errors}")
    # Example output: {1: 5, 3: 2}  # Finger 1 has error 5, Finger 3 has error 2
```

---

## PDO Mapping Reference

### Input PDO Map (Device → Master)

Based on `EtherCAT_RH56F1_IO_V1.0.xml`:

| Array Index | SubIndex | Name | Description |
|-------------|----------|------|-------------|
| 0-5 | 1-6 | POSACT1-6 | Position actual |
| 6-11 | 7-12 | ANGLEACT1-6 | Angle actual (0.1° units) |
| 12-17 | 13-18 | FORCEACT1-6 | Force actual |
| 18-23 | 19-24 | CURACT1-6 | Current actual (mA) |
| 24-29 | 25-30 | ERROR1-6 | Error codes |
| 30-35 | 31-36 | STATUS1-6 | Status words |
| 36-41 | 37-42 | TEMP1-6 | Temperature (°C) |
| 42-46 | 43-47 | Tactile1 | Normal, Tangential, Direction, ProxL, ProxH |
| 47-51 | 48-52 | Tactile2 | Normal, Tangential, Direction, ProxL, ProxH |
| ... | ... | ... | (More tactile sensors) |


### Sensor Numbering

- **Sensors 1-5**: Finger tactile sensors
- **Sensors 6-8**: Palm tactile sensors

---

## Usage Examples

### Example 1: Monitor Single Finger

```python
from rh56f1_hand_enhanced import RH56F1Hand
import time

with RH56F1Hand() as hand:
    for _ in range(100):
        data = hand.get_finger_data(1)
        print(f"Finger 1: Angle={data.angle}, Force={data.force}, Temp={data.temperature}")
        time.sleep(0.1)
```

### Example 2: Check All Fingers

```python
with RH56F1Hand() as hand:
    all_data = hand.get_all_fingers_data()
    
    for finger in all_data:
        print(f"Finger {finger.finger_id}:")
        print(f"  Angle: {finger.angle / 10.0}°")
        print(f"  Force: {finger.force}")
        print(f"  Temp:  {finger.temperature}°C")
```


### Example 4: Error Monitoring

```python
with RH56F1Hand() as hand:
    while True:
        errors = hand.get_errors()
        
        if errors:
            for finger_id, error_code in errors.items():
                print(f"ALERT: Finger {finger_id} has error {error_code}")
                
                # Get more details
                status = hand.get_finger_status(finger_id)
                temp = hand.get_finger_temperature(finger_id)
                
                print(f"  Status: 0x{status:04X}")
                print(f"  Temperature: {temp}°C")
        
        time.sleep(1.0)
```

---

## Performance Notes

- **Control Loop**: 500 Hz (C++ layer)
- **Python API Overhead**: <50 μs per call
- **Thread-Safe**: All methods are thread-safe
- **Non-Blocking**: All calls return immediately

---

## Tips & Best Practices

1. **Use context manager** for automatic cleanup:
   ```python
   with RH56F1Hand() as hand:
       # Your code here
   # Automatic cleanup
   ```

2. **Batch reads** for better performance:
   ```python
   # Good: One call
   all_angles = hand.get_all_angles()
   
   # Less efficient: Six calls
   angles = [hand.get_finger_angle(i) for i in range(1, 7)]
   ```

3. **Check errors** regularly:
   ```python
   errors = hand.get_errors()
   if errors:
       # Handle errors
   ```

