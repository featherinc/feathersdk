# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/).


## [Unreleased]

### Added

- TCHL joint module support over CAN 2.0: `TCHLMotor` / `TCHLMotorConfig` (`robot/actuators/tchl/`), with register
  reads and writes, enable / disable / pause / emergency stop, position, speed and torque commands, the three feedback
  frames (`read_feedback()`, `read_demand()`, `read_status()`), zeroing and fault reset. Motor class only: no actuator
  system uses it yet. The synchronous control modes and CAN-FD are not supported. Motor models are a `TCHLVersion`
  (`TCHL_17_101` for now, a size-17 reducer at 101:1); the firmware rejects an unknown version, and once the motor is
  found its `REDUCTION_RATIO` is checked against the version.
- Teensy firmware commands for TCHL motors (opcodes 90-97: init, read param, write param, control word, position,
  velocity and torque control, request feedback), Quill definitions in `quill_defs/defs/tchl.py`, and log parsing of
  the new commands.
- `feathercli scancan` finds TCHL motors (`--only-tchl`) by reading `FIRMWARE_VERSION`. Id 0 is skipped.
- `Rob5MArmsSystem` / `Robstride5MArm` (`robot/actuator_systems/rob5m_arms_system.py`): a simple 5-DOF arm system (the
  7M arm without wrist pitch and wrist roll). `set_targets(positions, velocities, kp, kd, t_off)` sets the Robstride
  Operation Command setpoint per motor, sent every tick. No gravity compensation, planning, URDF or control modes.
  `FeatherRobotConfig.arms_system_config` (and `robot.arms_system`) can now be either the 7M `ArmsSystemConfig` or the
  5M `Rob5MArmsSystemConfig`. Example config: `systems/rob5m_arms_system_conf.py` (exports `arms_system_config`).
- Safety hold (`Robstride7MArm.hold(reason)`, `ArmsSystem.hold()`, control mode `"hold"`): takes control from any
  owner, stops smoothly where the arm is with default gains, and stays until `set_control_mode()` releases it;
  `set_targets()` raises `NotOwnerError` meanwhile. A command watchdog holds the arm when the newest command is older
  than `command_timeout` (new config field, 0.2 s).
- Direct control mode (`set_control_mode("direct")`, `Robstride7MArm.set_command()`, `ArmsSystem.set_command()`): each
  setpoint (positions, velocities, efforts, kps, kds) goes to the motors on the next tick with no motion planning, plus
  gravity compensation. Setpoints must name every motor and are rejected (the previous one stays) if any value is NaN or
  infinite, a position is outside `angle_range`, a velocity above `max_velocity`, an effort above `max_torque`, a kp or
  kd outside the motor's limits, or a position moves faster than `max_velocity` from the previous one.
  `ArmsSystem.set_command()` checks both arms, then writes them together (`OwnedSlot.write_together()`), all or none.
  Stop sending for longer than `command_timeout` and the arm takes a safety hold. `set_targets()` is unchanged.
- Trajectory control mode (`set_control_mode("trajectory")`, `Robstride7MArm.set_trajectory()`): timed points per motor
  (positions, optional velocities and efforts) are sampled at each tick's time, starting from where the arm is planned
  to be, so nothing jumps. A new trajectory replaces the current one from its start time and returns when it ends.
  Points the arm can't follow (NaN or infinite values, out-of-range positions, velocities or efforts, points too far
  apart for their times) are rejected. The pure parts (sampling, splicing, checks) are in
  `robot/actuator_systems/trajectory.py`.
- Planning in two stages (`robot/actuator_systems/planning.py`), each its own interface: a `PathPlanner` decides where
  to go (joint-space waypoints, no timing; default `StraightLinePath`) and a `MotionGenerator` decides how fast (default
  `RuckigGenerator`: time-optimal and jerk-limited, stopping at intermediate waypoints). `Planning` holds one of each
  and returns a `Segment` (`trajectory.py`: anything with a start, an end and `sample(t)`); Ruckig's is sampled exactly
  with its own `at_time()`, the same motion as stepping Ruckig every tick.
- `Robstride7MArm.read_state(names)` and `ArmsSystem.read_state(names)` (per arm, keyed by `module_name`): a snapshot
  of each motor's measured position, velocity and effort, all from one feedback frame, with that frame's time; the
  command last sent and the torque it went out with (gravity compensation included); and `clipped`, per motor, whether
  the Teensy silently clamped that command's position, velocity, torque, kp or kd. Keyed by motor names or URDF joint
  names. `RobstrideMotor.command_angle_range()` is the range the Teensy clamps positions to (calibrated, else
  configured).
- `Robstride7MArm.describe()` and `ArmsSystem.describe()` (per arm, keyed by `module_name`): each arm's joints (URDF
  and motor names), their limits (commandable position range, velocity, acceleration, jerk, effort), its control modes,
  loop rate and command timeout, as plain Python values for generating ROS config. The commandable range is the config's
  `angle_range` overlapping the calibrated range, and is checked against the loaded URDF: a joint reaching more than
  0.001 rad outside the URDF's limits raises `ValueError` naming it and both ranges (one error lists both arms).
- `LinearEZMotionTorsoSystem.read_state()`: a snapshot of the torso from the lift motor's newest replies (height, speed,
  torque, when the height was read, its faults, whether it is moving, the last move's target) without blocking;
  `describe()`: the torso's URDF joint, its height range in mm and as the URDF joint's position (m, through the new
  config `urdf_joint_offset`), its speed limits and loop rate as plain values, the range checked against the loaded
  URDF. `EZMotionMotor.request_param()` asks for a parameter without waiting for the Teensy or the reply.
- The neck and the base get the same: `TwoDOFRobstrideNeckSystem.read_state()` / `describe()` /
  `set_targets(positions, max_velocities)` (per motor name; checked against the commandable range and `max_velocity`,
  sent without blocking) and `ThreeWheelHolonomicRobstrideNavigationSystem.read_state()` / `describe()` /
  `set_targets(angles, velocities)` (per-motor steering angles and wheel velocities for a controller that does its own
  wheel kinematics; `set_velocity()` keeps taking a body twist). `describe()` on every system returns
  `JointDescription`s keyed by motor name, each with its `urdf_joint` and `urdf_direction` (a new motor config field,
  +1 by default: the SDK speaks the motor's frame, the wrapper flips), checked against the loaded URDF in the URDF's
  frame; continuous joints (drive wheels) have no range. `robot/actuator_systems/joints.py` holds what the systems
  share: `JointDescription`, the one-frame feedback read, the URDF check.
- An event log: what each system was asked to do, and did for safety, as structured lines of the run's log
  (`feathersdk.logging.log_event(kind, system, **fields)`, one `__JSON_DATA__{"event": ...}` line each, `t` on the
  telemetry's clock). Arms: `targets`, `trajectory` (with its points), `home`, `freeze`, `hold` / `hold_released`,
  `control_mode`, `payload`, `recalibrate`, `abort`. Torso: `move`, `velocity`, `halt`, `reached`, `torque_trip`,
  `recalibrate`, `abort`. Neck: `go_to`, `look_at`, `speed`. Base: `orient`, `strict_directions`. Per-cycle streams
  (`set_command()`, the neck's and base's `set_targets()`, `set_velocity()`) are not events: the data monitor records
  every command on the wire. `log_parsing.ParsedLogs.events` lists a run's events in order.

### Changed

- The torso loop no longer waits for the lift motor: it ran at 6 Hz of its 30 because each tick made seven blocking
  reads (RC-110). Each tick now asks for the position and, in turn, the speed, status word, torque and error word, two
  reads outstanding at most, and decides from the newest replies; a fault is logged once, when it appears. Current and
  temperature are no longer read every tick (nothing used them).

- Stops brake to rest: the safety hold, `freeze()` and switching to targets or trajectory mode brake from the measured
  state as fast as the acceleration and jerk limits allow, and stay where the brake ends (`planning.brake_to_rest()`,
  Ruckig's velocity interface). Before, they planned back to the position measured when the stop began, so a moving
  arm overshot it and returned. `set_planning()` no longer affects `freeze()`. **Switching to direct or impedance
  mode now raises `ValueError` while the arm is moving** (before, it stopped instantly where it was); stop it first,
  e.g. `hold(reason, block=True)`.

- A stalled arm thread no longer makes the next command jump along the plan: a tick two or more periods after the
  previous one pauses the clock that targets, hold and trajectory plans are timed by, by all but one period, so the
  motion continues one tick on and finishes late instead. `set_trajectory()`'s `start_time` and return value stay wall
  time. Direct setpoints are unaffected.

- `set_targets()` plans on the planner instead of stepping Ruckig in the arm thread: each call that changes a goal or
  limit plans the whole move from where the current plan has the arm (position, velocity and acceleration, so nothing
  jumps when re-targeting mid-motion), and the arm thread only samples the plan. Same API and same motion. A target
  Ruckig can't plan now raises `ValueError` and keeps the previous goal, limits and plan (before, Ruckig logged an
  error every tick). `freeze()`, `home()` and the safety hold plan from the measured state. Trajectories carry optional
  accelerations, sampled with curves that match them (quintic). Each stored plan is labelled with its owner, so a plan
  made for another mode is never played. `Robstride7MArm.set_planning()` changes how `set_targets()`, `home()` and
  `freeze()` plan (default: a straight line timed by Ruckig); the safety hold always keeps the default, and a plan the
  arm can't play is rejected in the caller's thread. If the safety hold can't plan its stop (e.g. NaN telemetry), it
  logs an error and holds in place instead of failing.

- Each arm's control law (targets or impedance) now writes one `ArmCommand` per tick to a latest-wins command slot
  (`feathersdk.utils.LatestWins`), and one sender adds gravity compensation and sends the newest one. No change in what
  the motors receive.
- The arm's command slot is an `OwnedSlot` (`feathersdk.utils`) owned by the control mode: only the current mode's
  control law can write commands, `set_control_mode()` is the only way to switch owners, and each switch is logged.
  New `Robstride7MArm.control_mode` property. A tick whose command loses to an owner switch sends nothing; the motors
  keep their last command.
- `abort()` with `on_abort_action="freeze"` now takes a safety hold and waits (up to 2 s) for the arm to stop before
  the arm thread stops; before, the thread could stop mid-deceleration. `freeze()` logs when it resets gains and limits.

### Fixed

- `feathercli qa hsc` no longer reports half of the torso lift motor's messages as dropped. It counted one outstanding
  command per CAN bus, but the torso tick sends two reads at once; EZMotion replies are now matched to their request
  by SDO object (index and subindex), and a send counts as dropped only if its object gets no reply before the next
  send to it or the end of the log.
- The log parser keeps a recording file that is cut off inside its last record (every run killed by an e-stop or a
  Ctrl-C leaves one in `perfmon`, `telemetry`, `teensy_messages` or `candump`), with a warning naming the file,
  instead of refusing the whole run; and names every telemetry channel `owner.PARAMETER` from the run's log, where
  `FeatherTelemetry.initialize()` now records the names (`ObjectTelemetry` takes its owner's name), instead of
  `channel_N`

- `Steppable.step()` measures the period from the start of the previous step, so a step's own run time no longer
  stretches it (a 50 Hz loop whose step took 5 ms ran at 40 Hz)

- `feathercli install --install-conda` also sources `conda.sh` from `.zshrc` when it exists or the login shell is zsh
  (it only wrote `.bashrc`, which zsh never reads)

## [0.2.1r6]

### Added

- I2RT gripper support: `I2RTGripper` / `DamiaoMotor` actuators and `I2RTGripperManipulationSystem`, with
  end-stop calibration at startup, a grip-force limit (`max_grip_force`) and command re-sending so the motor's
  watchdog never trips
- Teensy firmware commands for Damiao motors (opcodes 80-88: init, enable, disable, clear error, save zero,
  MIT control, read/write/save params)
- `feathercli scancan` finds Damiao motors (`--only-damiao`), and `feathercli set-motor-id` can change a Damiao
  motor's id (`--type damiao`)

### Changed

- The v0.5.1, v0.5.2 and v0.6.0 user configs now default `manipulation_system_config` to the I2RT grippers. RealHand
  robots should set `manipulation_system_config = realhand_manipulation_system_config`
- The Teensy firmware changed, so robots will rebuild and reflash it on first start

## [0.2.1]

### Fixed

- `feathercli scancan` now works on empty CAN lines on the Teensy
- Loading URDF wheel geometry on robot v0.6.0
- SOC parameter reading and writing used the wrong pcode
- Setting a lift motor's `requires_calibration=False` no longer homes the motor at start

## [0.2.0]

### Released

- First release of `0.2.X`
