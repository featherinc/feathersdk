# Motor Simulation


## Robstride Motor Notes


### Motor Memory

The robstride motors retain their latest commands/parameters and will implement them as soon as told to. For example,
one can:

1. enable motor
2. set run mode to 'Current'
3. set 'spd_ref' parameter to -10. Nothing happens
4. send operation command to move to positive angle at positive velocity. Nothing happens
5. set run mode to 'Operation'. Motor immediately begins moving forward
6. wait a little, then set run mode to 'Speed'. Motor immediately switches to moving backwards

Example code:

```python
import time
from feathersdk.robot.motors.motors_manager import MotorsManager
from feathersdk.comms.system import enable_can_interface
from feathersdk.comms import CommsManager
from feathersdk.robot.motors.robstride import RobstrideRunMode, RobstrideMotor

enable_can_interface("can0", bitrate=1_000_000)

mm = MotorsManager()
motors = {"m1": RobstrideMotor(1, "motor1", {"version": 2}, "can0")}
mm.add_motors(motors, "motors", {})

comm = CommsManager()
comm.add_endpoint(['can0'])

mm.enable(1)
mm.set_run_mode(1, RobstrideRunMode.Current)
mm.write_param(1, "spd_ref", -10)
time.sleep(0.1)
mm.read_param(1, "spd_ref")
time.sleep(0.1)
mm.operation_command(1, 5, 12, 10, 0.1, 0.01)
time.sleep(0.1)
mm.set_run_mode(1, RobstrideRunMode.Operation)
time.sleep(0.5)
mm.set_run_mode(1, RobstrideRunMode.Speed)
time.sleep(0.5)
mm.write_param(1, "spd_ref", 0)
time.sleep(0.1)
mm.disable(1)
```

This also shows that Operation mode commands are stored in a different, hidden spot inside the motor's registers, and
not in params like 'spd_ref'.
