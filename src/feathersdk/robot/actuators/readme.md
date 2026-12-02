# Adding an actuator

An actuator is one device the Teensy can address: a motor, or anything else that gets a slot in the actuator table, a set of telemetry rings, and a family of commands. Robstride (`quill_defs/defs/robstride.py`, `actuators/robstride/`, `comms/teensy/src/commands/robstride.c`) and EZMotion (`quill_defs/defs/ezmotion.py`, `actuators/ezmotion/`, `comms/teensy/src/commands/ezmotion.c`) are the two complete examples. Copy the shape of whichever protocol is closer, then follow every step below. Skipping the opcode table, the CAN router, or the generated bindings leaves the host and the firmware on different layouts.

The pieces, in the order you build them:

1. A Quill definition module under `quill_defs/defs/`. This is the source of truth for parameter metadata, command payloads, and enums.
2. `finalize_params()` in that module, which assigns parameter codes, inserts timestamp parameters, and emits the Python parameter set.
3. Opcodes in `quill_defs/defs/teensy_commands.py`, and a matching row in the Teensy command table.
4. Generated Python (`quill_defs/python_qdefs/`) and C (`comms/teensy/qdefs/`) bindings. Both are generated. Leave them untouched.
5. A Python class under `robot/actuators/` that packs those payloads and reads telemetry back.
6. Teensy command handlers that turn payloads into bus frames, and a CAN parser that turns replies into telemetry.
7. A host unit test under `comms/teensy/tests/unit_tests/commands/`.

`MAX_NUM_ACTUATOR_PARAM_TELEMETRIES` in `teensy_commands.py` is 65. That cap is the number of parameter rings on one actuator, including every timestamp parameter. `init_actuator` rejects anything larger. A device with more than 65 rings needs that constant raised in the same change as the new parameters.

## 1. Quill definition module

Add `feathersdk/src/feathersdk/quill_defs/defs/<device>.py`. Quill discovers every module in that directory, so the file is picked up by being there. Import `TelemetryParam`, `finalize_params`, and the size constants from `.telemetry_param`, and `DataType` from `.data_type`.

`TelemetryParam` is a generic `QuillStruct`. Subclass it and add the device-specific fields. The base fields are already declared, in this order: `param_name`, `max_telemetry_size`, `readable`, `writable`, `is_timestamp_param`, `dtype`, `pcode`, `timestamp_pcode`. Subclass fields are appended after those, and that declaration order is the wire order of the generated struct. EZMotion adds CANopen index, subindex, and integer limits. Robstride adds per-version default/min/max arrays plus direction and feedback flags.

```python
class WidgetParam(TelemetryParam):
    """Register metadata for a Widget actuator."""
    default_value = INT64
    min_value = INT64
    max_value = INT64
    param_id = UINT16

_WIDGET_PARAM = WidgetParam()
```

Construct parameters by calling the instance. Pass `_generic_type=int` or `_generic_type=float` on every call. That argument is what makes the generated class `WidgetParam[int]` or `WidgetParam[float]`, which is how `telemetry[param, -1]` recovers a concrete value type. Pass `docstring=` when the parameter needs a description; it is copied onto the pcode enum member and onto the Python parameter attribute.

Leave `pcode`, `timestamp_pcode`, and `is_timestamp_param` unset. `finalize_params()` fills them in. Passing any of them raises.

`dtype` is a `DataType` value (`DataType.F32`, `DataType.U16`, …), the same enum the telemetry rings use. Other struct fields use Quill dtypes (`UINT16`, `FLOAT32`, `INT64`). `quill_dtype(DataType.I32)` returns the matching Quill dtype when you want `.min_value` / `.max_value` for a limit.

`max_telemetry_size` is the host ring depth and the default Teensy ring depth. Use `SMALL_TELEMETRY_SIZE` (10) for setpoints and `LARGE_TELEMETRY_SIZE` (150) for feedback that is sampled often. The Teensy rejects a depth outside `[1, 150]` (`MAX_TELEMETRY_SIZE` in `actuator.h`). Timestamp parameters inherit this depth from the value they stamp.

`readable` / `writable` are enforced by the Teensy read and write handlers. A feedback-only value is `readable=False, writable=False` and is filled by the CAN parser. A register the host can SDO-read is `readable=True`.

Two timestamp styles:

- Omit `_shared_ts_name` and the parameter gets its own timestamp, named `{param_name}_TS`.
- Pass `_shared_ts_name="[NAME]"` (no `_TS` suffix) on values that should share the same clock as they are parsed at the same time. Any params sharing the same _shared_ts_name will share the same clock. Robstride's `FB_POSITION`, `FB_VELOCITY`, `FB_TORQUE`, `FB_TEMP`, `FB_ERRORS`, and `FB_MODE` all use `_shared_ts_name="FEEDBACK"`, so there is a single `FEEDBACK_TS`.

Call `finalize_params()` once, after the list is complete:

```python
_WIDGET_ALL, WidgetParamCode, widget_all_params, WIDGET_PARAMETERS_PY_CODE = finalize_params(
    params=_unfinalized_widget_params,
    timestamp_kwargs={
        "param_id": 0,
        "default_value": 0,
        "min_value": 0,
        "max_value": 0,
    },
    actuator_name="Widget",
    act_class_prefix="Widget",
)
```

`timestamp_kwargs` is the extra subclass fields for every generated timestamp. It must include each subclass field. It must leave out `param_name`, `dtype`, `readable`, and `writable`: those are set to `{name}_TS`, `DataType.F64`, and both false. A `param_id` of 0 is the usual sentinel, and both existing drivers treat `param_id == 0` as "this pcode is not a bus register" so a host read of a timestamp fails closed.

`act_class_prefix="Widget"` names the generated objects:

| Object | Name |
|---|---|
| Pcode enum | `WidgetParamCode` |
| C array of every parameter, indexable by pcode | `widget_all_params` |
| Python class (type parameter only) | `_WidgetParameters` |
| Python instance to import and use | `WIDGET_PARAMS` |

The enum is emitted at priority 10, ahead of the struct that references it, so the generated C header type-checks even though the struct class appears first in the Python source.

Pcodes are assigned after timestamps are appended, by sorting `param_name` ascending, starting at 0. Declaration order in the list is irrelevant. C code uses the generated enumerator (`WIDGET_PARAM_CODE_POSITION`), whose prefix is the screaming-snake form of the enum class (`WidgetParamCode` → `WIDGET_PARAM_CODE_`). The size sentinel is `NUM_WidgetParamCode` and is one past the last real pcode. It is a valid integer for "unknown", and it is excluded from `num_enum_members`, from `widget_all_params`, and from the Python enum.

`insert_telemetry_value(..., include_timestamp=true)` writes the current time into slot `pcode + 1` as an `F64`. That slot is the companion timestamp when the companion is named `{param_name}_TS` and no other `param_name` sorts between the two. `_` sorts after letters and digits, so a second parameter whose name has this one as a prefix (`POS` and `POSITION`, or `POS` and `POS_OFFSET`) lands between `POS` and `POS_TS`. In that case the flag would overwrite the other parameter. Give those parameters distinct prefixes, or pass `include_timestamp=false` and insert the timestamp parameter yourself. Shared timestamps are never at `pcode + 1` of each sharer. Robstride feedback inserts each value with the flag false, then writes `ROB_PARAM_CODE_FEEDBACK_TS` once.

If the device's register ids are a dense range, build a lookup array the way Robstride does (`rob_id_pcode_map`, indexed by `param_id - ROB_PARAM_BASE`, gaps filled with `NUM_RobParamCode`). If they are sparse, emit a C `QuillMacro` of `case` lines the way `EZMOTION_ID_TO_PCODE_SWITCH` does, and call it from a `static inline` in the Teensy header. C-only macros are skipped when generating Python.

Registers that must exist on the firmware but must stay out of `WIDGET_PARAMS` follow the EZMotion internal-parameter pattern: call the param factory after `finalize_params()`, then overwrite `pcode` and `timestamp_pcode` with `NUM_WidgetParamCode`. Those constants are still generated, and the write helper can take them, but they are absent from the host parameter set and from the telemetry array.

## 2. Commands

Commands are opcodes plus payload structs. Add both in the definition module, then register the opcode.

Payloads are `QuillStruct`s. Field order is the pack order on both sides. The init payload has a fixed shape so the handler can call `init_actuator` the same way every device does:

```python
class WidgetMotorConfig(QuillStruct):
    """Copied onto the Teensy heap at init. Host-only config stays on the Python MotorConfig."""
    direction = INT8

class WidgetMotorInitPayload(QuillStruct):
    actuator_id = UINT8
    allow_reinit = BOOL
    config = WidgetMotorConfig()
    telem_inds = QuillArray("telem_inds", UINT16, WidgetParamCode.num_enum_members)
    max_telemetry_size = UINT16
```

`telem_inds` is one host telemetry index per pcode, including timestamps. `num_enum_members` excludes the `NUM_` sentinel, which matches the length of `widget_all_params`. Name the slot field `actuator_id` on every payload the handler loads with the `GET_ACTUATOR` macro in `actuator.h`. That macro reads `pyld->actuator_id`. Robstride predates the macro and uses `motor_id` plus its own `GET_MOTOR` macro; new payloads should use `actuator_id`.

Add one struct per command (read, write, enable, and anything else the host sends). Keep `pcode` as `UINT8` while the parameter count stays under 256. `finalize_params` widens the pcode enum to `UINT16` only past 255 parameters, which is already past the 65-ring cap.

Opcodes live on `TeensyCommandOpcode` in `quill_defs/defs/teensy_commands.py`. The Teensy command array is indexed by the numeric opcode, so every value from 0 through the last one needs an entry. Existing families are contiguous blocks with a reserved tail:

| Block | Opcodes |
|---|---|
| Responses | 0–9 |
| Board utilities | 10–29 |
| Robstride | 30–49 (46 used, 47–49 reserved) |
| EZMotion | 50–59 (54 used, 55–59 reserved) |
| SOC | 60–69 (62 used, 63–69 reserved) |
| RealHand | 70–79 (72 used, 73–79 reserved) |
| Damiao | 80–89 (88 used, 89 reserved) |
| TCHL | 90–99 (97 used, 98–99 reserved) |

Take the next free decade (100–109 today). Give each command a docstring; it is the comment on the generated enumerator. Fill the unused tail with `RESERVED_FOR_FUTURE_USE_<n> = <n>` so the following family can be appended without renumbering.

Register each opcode in `comms/teensy/src/commands/all_commands.h`:

```c
#include "widget.h"
// ...
CMD(TEENSY_COMMAND_OPCODE_CMD_WIDGET_INITIALIZE_MOTOR, sizeof(WidgetMotorInitPayload), widget_handle_initialize_motor)
CMD(TEENSY_COMMAND_OPCODE_CMD_WIDGET_READ_PARAM,       sizeof(WidgetReadParamPayload), widget_handle_read_param)
RESERVED_FOR_FUTURE_USE(TEENSY_COMMAND_OPCODE_RESERVED_FOR_FUTURE_USE_75)
```

`sizeof(Payload)` must be the generated struct. The Ethernet layer rejects a frame whose payload length differs from that size, so the Python `_STRUCT.pack(...)` and this `sizeof` stay in lockstep as long as both come from the same Quill struct. Natural alignment can insert padding; use the generated size and let Quill own the layout.

`#include` the new `widget.c` from `tests/unit_tests/commands/test_all_commands.c` and `tests/unit_tests/comms/test_ethernet.c`. Both compile the command table, so the handler symbols have to be in those translation units.

If log decoding should understand the new frames, add the opcode to `_TeensyPayloadStructs` in `playground/justin/log_parsing/log_parsing.py`, and to `_TeensyParamEnums` when the payload has a `pcode` field.

## 3. Generate the bindings

From the repo root, with Quill importable (`pip install -e dev_tools/quill`, or `PYTHONPATH=dev_tools/quill/src`):

```bash
python -m quill \
  feathersdk/src/feathersdk/quill_defs/defs \
  feathersdk/src/feathersdk/quill_defs/python_qdefs \
  -l python

make -C feathersdk/src/feathersdk/robot/comms/teensy qdefs
```

The first command writes `quill_defs/python_qdefs/<device>_qdef.py`. The second writes `comms/teensy/qdefs/<device>_qdef.h` and regenerates the other headers. `make test`, `make emulated`, and `make compile` already depend on `qdefs`. The Python bindings do not, so regenerate them yourself whenever the definition module changes.

Check the generated Python for three things: `WidgetParam` is generic, each entry of `widget_all_params` is `WidgetParam[int]` or `WidgetParam[float]`, and `WIDGET_PARAMS.SOME_NAME` has that same annotation. Timestamp entries are `WidgetParam[float]`.

## 4. Python control class

Put the class in `robot/actuators/<device>/<device>.py` and re-export it from that package's `__init__.py` and from `robot/actuators/__init__.py`.

A motor subclasses `Motor`, which subclasses `Actuator`. Something that is not a motor subclasses `Actuator` directly. The two type parameters are the config class and the generated parameter-set class:

```python
class WidgetMotor(Motor[WidgetMotorConfig, _WidgetParameters]):
    PARAMS = WIDGET_PARAMS

    def __init__(
        self, config: WidgetMotorConfig, system: "ActuatorSystem[ActuatorSystemConfig, WidgetMotor]"
    ) -> None:
        super().__init__(config, system)
        payload = WidgetMotorInitPayload._STRUCT.pack(
            self.id,
            False,
            self.config.direction,
            *self.telemetry.telem_inds,
            self.config.teensy_telemetry_max_size,
        )
        self.comms.send_teensy_message(
            TeensyCommandOpcode.CMD_WIDGET_INITIALIZE_MOTOR, payload, block=True, timeout=0.4
        )
```

`PARAMS` is a class attribute. `Actuator.__init__` builds `ObjectTelemetry`, which iterates `PARAMS` in pcode order and registers one host ring per parameter, sized by `max_telemetry_size`. `self.telemetry.telem_inds` is then the list the init payload has to carry, in that same order. Send init after `super().__init__`.

Import `ActuatorSystem` only under `TYPE_CHECKING`. The runtime import cycle otherwise runs through `robot` → systems → actuators.

`WidgetMotorConfig` subclasses `MotorConfig` (or `ActuatorConfig`). Those bases already require `name`, `id`, calibration flags, feedback-delay thresholds, and the endpoint, which the manager fills in. Add device limits with `PyDField`. `teensy_telemetry_max_size` is the cap packed into the init payload; the Teensy allocates `min(param.max_telemetry_size, that cap)` for each ring. Give fields that tests construct via `_test_default()` a `TEST_DEFAULT` when they have no ordinary default.

`id` is the Teensy actuator slot, in `[0, MAX_NUM_ACTUATORS)`. Both existing drivers also use that integer as the device address on the bus (CANopen node id, Robstride motor id). The CAN parser maps the address in a reply back to this slot. A protocol whose reply does not carry the slot id needs an explicit address-to-slot table on the Teensy.

The endpoint is the CAN bus index (0 nearest the Ethernet jack, then 1, then 2). Command payloads that go out on the bus carry `self.config.endpoint` as `can_bus`.

Implement the five abstract methods:

| Method | Role |
|---|---|
| `enable(self, **kwargs: Any) -> None` | Turn the power stage on |
| `disable(self, **kwargs: Any) -> None` | Turn it off |
| `_calibrate(self, load_calibration: Optional[bool] = None, only_load: bool = False, home: bool = True) -> None` | Load `self._calibration_state_path()` or run the homing sequence and write it back |
| `_probe_endpoint(self, endpoint: int) -> bool` | Return whether this device answers on that CAN bus |
| `_on_endpoint_found(self) -> None` | Read the state the rest of the stack assumes is populated |

`_probe_endpoint` sets the endpoint, issues one cheap read, and clears the endpoint when the read times out. `FeatherRobot._find_actuators` calls it while scanning buses. `_on_endpoint_found` runs once the endpoint is kept.

Read and write methods pack a payload and send it. Annotate the parameter with the generated generic so a blocking read returns `int` or `float` rather than a bare number protocol:

```python
def read_param(self, param: WidgetParam[int], block: bool = True) -> Optional[int]:
    payload = WidgetReadParamPayload._STRUCT.pack(self.id, self.config.endpoint, param.pcode)
    start = self.telemetry.get_latest_timestamp(param, default=0.0)
    self.comms.send_teensy_message(TeensyCommandOpcode.CMD_WIDGET_READ_PARAM, payload)
    if not block:
        return None
    exponential_timeout(
        self.config.message_block_timeout,
        await_true=lambda: self.telemetry.get_latest_timestamp(param, default=start) > start,
        start_delay=0.001,
    )
    return self.telemetry[param, -1]

def write_param(self, param: WidgetParam[int], value: int) -> None:
    payload = WidgetWriteParamPayload._STRUCT.pack(self.id, self.config.endpoint, param.pcode, value)
    self.comms.send_teensy_message(
        TeensyCommandOpcode.CMD_WIDGET_WRITE_PARAM, payload,
        block=True, timeout=self.config.message_block_timeout,
    )
```

A blocking read waits on the timestamp moving, then indexes the ring. `self.telemetry[param, -1]` is typed as the parameter's `_generic_type`. `get_latest_value` and `getitem` are overloaded the same way. `get_latest_timestamp` accepts either the value parameter or its timestamp parameter.

When one method accepts both integer and float parameters, follow `RobstrideMotor`: a `TypeVar` bound to the numeric types, and `WidgetParam[TNum]` in and `TNum` out. `read_param_await` is the non-optional wrapper (`ensure(self.read_param(..., block=True))`).

`send_teensy_message(..., block=True)` waits for the Teensy command ACK. That ACK means the firmware accepted the payload and queued a bus frame. It does not mean the device has answered. Device data shows up later, in telemetry.

The class is discovered when an `ActuatorSystem` holds it as an attribute, or inside a list, tuple, or dict of actuators. Names are unique on the robot, and so are ids. `shares_endpoint_with` on the config skips a full bus scan when this device sits on the same CAN line as one that was already found.

## 5. Teensy handlers and reply parsing

Add `comms/teensy/src/commands/widget.h` and `widget.c`. The header declares one `bool widget_handle_*(uint32_t msg_id, void* payload)` per opcode, plus `void handle_widget_can_message(uint8_t bus, const CAN_message_t* msg)`. A `.c` file under `src/commands/` is compiled into the firmware and the emulator by the Makefile wildcard. The header still has to be included from `all_commands.h`, and `handle_can_message` in `comms/can.c` still has to call the parser.

Initialize by copying the config and creating every ring, including timestamps:

```c
bool widget_handle_initialize_motor(uint32_t msg_id, void* payload) {
    (void)msg_id;
    WidgetMotorInitPayload* init_payload = (WidgetMotorInitPayload*)payload;
    uint8_t act_id = init_payload->actuator_id;
    if (!init_actuator(
        act_id, init_payload->allow_reinit, &init_payload->config, sizeof(WidgetMotorConfig), NUM_WidgetParamCode
    )) return false;

    for (uint8_t i = 0; i < NUM_WidgetParamCode; i++) {
        WidgetParam param = widget_all_params[i];
        uint16_t telem_size = MIN(param.max_telemetry_size, init_payload->max_telemetry_size);
        if (!add_actuator_param_telemetry(act_id, i, param.dtype, telem_size, init_payload->telem_inds[i])) {
            free_actuator(act_id);
            return false;
        }
    }
    return false;
}
```

Returning `false` asks the Ethernet layer to send the default success response. Returning `false` after `set_local_error_msg` / `ASSERT_LOCAL` sends an error response instead. Return `true` only when the handler has already written its own response into the Ethernet buffer. Actuator handlers use the default response, so they return `false` on the success path. `init_actuator` and `add_actuator_param_telemetry` set the local error themselves; propagate their `false`.

Other handlers start with `GET_ACTUATOR(WidgetMotorConfig, WidgetReadParamPayload, payload, ERROR_SCOPE_LOCAL)`, which casts the payload, loads the config, and returns `false` with a local error if the slot is missing. Look the pcode up in `widget_all_params`, reject `pcode >= NUM_WidgetParamCode`, reject a zero `param_id` (timestamps and non-register slots), and reject `readable` / `writable` when the command requires them. Then send the bus frame.

Helpers that exist only so unit tests can call them are marked `runtime_static`. That expands to `static` on the board and to nothing when `TESTING_TEENSY` is set, so the test file can declare them `extern` and call them.

Reply parsing runs from `poll_can` → `handle_can_message`, on a different schedule from the command that provoked the reply. There is no client message to attach a local error to. Use `ASSERT_GLOBAL` / `set_global_error_msg`. The host reads that string with `CMD_GET_GLOBAL_ERROR_MSG`.

`handle_can_message` currently routes extended frames to Robstride, the SOC bridge id to SOC, and every other standard frame to EZMotion. A new standard-frame protocol has to be recognized before that final branch, or EZMotion will report the frame as an unknown CANopen command. Match on the id range your device actually uses, resolve the actuator slot, ignore frames for a slot that was never initialized (the config lookup already records a global error), and decode the payload.

Store a decoded value with `insert_telemetry_value(act_id, pcode, &value, from_dtype, include_timestamp)`. `from_dtype` is the type of the memory you pass, and the ring casts it into `param.dtype`. The flag writes an `F64` timestamp into `pcode + 1`, which is correct for an independent `{name}_TS` companion that sorts immediately after its value (see the sort rule above). A shared timestamp is a separate insert at that timestamp's pcode, with the flag false, after the values in the batch.

The value you insert is what the host reads. Apply direction, homing offset, and scaling here, the way Robstride feedback converts the motor frame back to the host frame before inserting `FB_POSITION`.

## 6. Teensy unit tests

Add `comms/teensy/tests/unit_tests/commands/test_widget.c`. `make test` from `comms/teensy/` finds every `tests/unit_tests/**/*.c`, builds the analyzer binary, then builds and runs each test. The test file includes the firmware `.c` files it exercises (they are one translation unit, which is why `runtime_static` symbols are visible) and ends with `RUN_TESTS()`.

`DECLARE_TEST(name) { ... return TEST_SUCCESS; }` registers the test and, after the body, asserts that both error strings are clear. Assert an expected error with `TEST_ASSERT_LOCAL_ERROR_MESSAGE("substring")` or `TEST_ASSERT_GLOBAL_ERROR_MESSAGE("substring")`; those macros clear the string they checked. A test that leaves an error set fails even if every `TEST_ASSERT` passed.

Cover at least:

- Init rejects an id of `MAX_NUM_ACTUATORS`, creates every ring on success (`get_actuator_param_telemetry` for `0 .. NUM_WidgetParamCode`), rejects a second init when `allow_reinit` is false, and accepts it when true. The handler returns `false` on success.
- Read and write reject an uninitialized slot, a pcode of `NUM_WidgetParamCode`, a timestamp pcode, and a parameter that is not readable or not writable.
- A successful read or write leaves one frame in the test CAN buffer. Set `_testing_can_buf_used = true` during `can_test_setup` (see `test_ezmotion.c`) and compare `can_id`, DLC, and bytes.
- The CAN parser, given a crafted `CAN_message_t`, stores the expected bytes in the right telemetry slot and sets a global error for a short frame, an unknown command, and an unknown slot.
- Range checks on write, including the boundary values.

Call `reset_actuators()` at the start and end, and set `_testing_can_buf_used = false` before returning so a later test is not looking at a stale buffer. `TEST_ASSERT_STACKED` unwraps a helper that returns `test_result_t`.

Run `make test` in `comms/teensy/`. A new command `.c` that is missing from `test_all_commands.c` or `test_ethernet.c` fails that link, not the new test file.

## 7. Type hints

The checker can follow a value from a Quill parameter to a telemetry read only when each layer stays generic.

- Every `TelemetryParam` call passes `_generic_type=int` or `_generic_type=float`. Timestamps are floats because `finalize_params` forces `DataType.F64`.
- The motor class is `Motor[WidgetMotorConfig, _WidgetParameters]` (or `Actuator[...]`). `_WidgetParameters` is the generated class. `WIDGET_PARAMS` is the instance stored on `PARAMS`.
- Methods that take a parameter use `WidgetParam[int]` or `WidgetParam[float]`, matching that parameter's `_generic_type`. A mixed helper uses `WidgetParam[TNum]` and returns `TNum`.
- `read_param` returns `Optional[int]` when `block=False` can return `None`. The await wrapper returns `int`.
- Every method has a return annotation, including `__init__ -> None` and the abstract overrides.
- Config validators return `Self`. Cross-field checks use the existing `pyd_model_validator`.
- Quote forward references to `ActuatorSystem`, or import them under `TYPE_CHECKING`.
- Generated modules are already annotated. Hand-editing them loses the next regeneration.

`ObjectTelemetry.__getitem__` and `get_latest_value` are overloaded on the parameter's type variable, so `value: int = self.telemetry[WIDGET_PARAMS.POSITION, -1]` type-checks, and assigning that read to a `str` does not.

## Checklist

- [ ] `quill_defs/defs/<device>.py` with a `TelemetryParam` subclass, parameters, `finalize_params`, payloads, and any id-to-pcode map
- [ ] `_generic_type` on every parameter; docstrings on the ones callers will see
- [ ] Parameter count, timestamps included, at most `MAX_NUM_ACTUATOR_PARAM_TELEMETRIES`
- [ ] New opcodes at the end of `TeensyCommandOpcode`, with a reserved tail
- [ ] `CMD(...)` rows in `all_commands.h`, and `#include` of the new `.c` in `test_all_commands.c` and `test_ethernet.c`
- [ ] Python and C bindings regenerated
- [ ] `Actuator` / `Motor` subclass, `PARAMS` set, init payload packed from `telem_inds`, abstract methods implemented
- [ ] Exports in the device package and in `actuators/__init__.py`
- [ ] Handlers return `false` for the default response, local errors for command failures, global errors for CAN parse failures
- [ ] `handle_can_message` dispatches the new id range before the EZMotion catch-all
- [ ] `tests/unit_tests/commands/test_<device>.c`, and `make test` passes
- [ ] Log-parser opcode map updated when decoded logs should show the new commands
