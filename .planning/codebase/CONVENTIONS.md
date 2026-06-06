# Coding Conventions
_Last updated: 2026-06-05_

## Summary

The project contains two distinct codebases — ATmega328P firmware (C++/Arduino) and a ROS2 Python workspace — each with its own style. Python follows ruff + mypy enforcement via CI. C++ firmware follows Arduino conventions with deliberate ISR-safety patterns. Both layers are well-commented with inline rationale rather than API docs.

---

## Naming Patterns

### Firmware (C++)

**Files:**
- Source: `snake_case.cpp` / `snake_case.h` — e.g., `src/sensors.cpp`, `include/protocol.h`
- Headers use `#pragma once` (not include guards)
- Vendored libraries in `lib/<LibraryName>/src/` retain upstream naming

**Functions:**
- `camelCase` with a noun-verb pattern for init and update calls: `sensorsInit()`, `ultrasonicUpdate()`, `irObstacleUpdate()`, `voltageMeasure()`
- ISR functions: `balanceCar()`, `encoderLeft()`, `encoderCountLeftA()`
- Motor helpers: `setMotors(int cmd)`, `carForward()`, `carBack()`, `carStop()`

**Variables:**
- Global ISR-shared state: `volatile` prefix is explicit, named with `g_` prefix for globals exported to `loop()`: `g_angle`, `g_cmd`, `g_speed`, `g_fallen`, `g_battery_voltage`
- Encoder snapshot locals inside ISR: bare `l`, `r` (intentionally short, ISR-local)
- Static ISR state: `static` keyword used for integrators and previous values: `speed_filter`, `speed_integral`, `cmd_prev`
- Sensor globals without `g_` prefix for module-level exported state: `distance_cm`, `left_is_obstacle`, `right_is_obstacle`
- Constants: `UPPER_SNAKE_CASE` macros — `KP_BALANCE`, `FALL_MIN`, `PWM_CAP`, `TRIG_PIN`

**Structs:**
- `PascalCase`: `SensorDataPayload`, `CmdMotionPayload`, `HeartbeatPayload`

**Enums:**
- `UPPER_SNAKE_CASE` values within `UPPER_SNAKE` enum types: `MOTION_MODE::FORWARD`, `FUNCTION_MODE::BLUETOOTH`
- Enums typed as `: uint8_t` explicitly (see `include/modes.h`)

### ROS2 Python

**Files:**
- `snake_case.py` — `serial_bridge_node.py`, `protocol.py`, `bag_record_node.py`
- Launch files: `snake_case.launch.py`

**Classes:**
- `PascalCase`: `SerialBridgeNode`, `SensorData`, `SimBridgeNode`

**Methods:**
- Public: `snake_case` — `destroy_node()`, `main()`
- Private (node-internal): leading underscore `_snake_case` — `_serial_reader()`, `_process_byte()`, `_process_frame()`, `_handle_sensor_data()`, `_cmd_vel_callback()`, `_compute_odometry()`

**Module-level constants:**
- `UPPER_SNAKE_CASE`: `MSG_SENSOR_DATA`, `MOTION_STANDBY`, `SPEED_THRESHOLD`, `LOW_BATTERY_V`
- Private module constants: leading underscore `_BEST_EFFORT_10`, `_RELIABLE_5`, `_DEFAULT_WHEEL_DIAMETER_M`

**Dataclasses:**
- Field names `snake_case`: `timestamp_ms`, `encoder_left_cumulative`, `kalman_angle`

### ROS2 Topic Names

- Namespace prefix `/tumbller/` for all robot topics
- `snake_case` topic names: `/tumbller/imu/data`, `/tumbller/balance_angle`, `/tumbller/ir_obstacles`, `/tumbller/raw_sensor_frame`
- Frame IDs: `snake_case` — `imu_link`, `base_link`, `ultrasonic_link`, `odom`

---

## Code Style

### Python

**Formatter:** `ruff format` (enforced in CI via `ruff format --check ros2_ws/src/`)

**Linter:** `ruff check ros2_ws/src/` — project-wide, no per-file overrides observed

**Type checking:** `mypy` with `--ignore-missing-imports` on:
- `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/`
- `ros2_ws/src/tumbller_data_collection/tumbller_data_collection/`

**Imports:**
- `from __future__ import annotations` at the top of all node files
- Standard library first, then third-party (`rclpy`, `serial`, `tf2_ros`), then message types, then local package imports
- Grouped with blank lines between groups

**Type annotations:**
- Full annotations on all public functions and methods
- `Optional[int]` used for nullable state (`_enc_left_prev`, `_enc_right_prev`)
- Return types always annotated: `-> None`, `-> tuple[float, float, float]`, `-> bytes | None`

### C++ / Arduino Firmware

No automated formatter configured (no `.clang-format`). Style is consistent by convention:

- 4-space indentation throughout
- Opening braces on same line for functions and control flow
- Comment banners use `// ---...---` separator lines to delimit logical sections within files
- `static_assert` used to verify wire struct size: `static_assert(sizeof(SensorDataPayload) == 40, ...)`
- Floating point literals always typed explicitly: `0.0f`, `55.0f`, `0.75f`

---

## Comment Conventions

### Firmware Comments

**Section banners** delineate logical blocks with dashed lines:
```cpp
// ---------------------------------------------------------------------------
// IR obstacle – 10-sample sliding window per sensor
// ---------------------------------------------------------------------------
```

**Inline rationale** for non-obvious decisions:
```cpp
// cmd < 0 drives robot forward (motors physically inverted)
// Anti-windup: only integrate when not at PWM cap
// 0.017 cm/µs = speed_of_sound / 2 conversion
```

**Function-level docs** as block comments above the function:
```cpp
/** Average ANGLE_CALIB_SAMPLES readings of g_kalman_angle and store the
 *  result as angle_zero.  Call once from setup() after carInitialize()
 *  and a sufficient IMU settle delay (≥ 2 s). */
```

**Unit annotations** inline with variable comments: `// degrees`, `// volts`, `// counts/rev`

### Python Comments

**Module docstrings** at the top of every file describe purpose and protocol context:
```python
"""Binary serial protocol for ELEGOO Tumbller V1.1 firmware.

Frame structure (pre-COBS):
    [MSG_TYPE:1] [PAYLOAD_LEN:1] [PAYLOAD:N] [CHECKSUM:1]
...
"""
```

**Section banners** with leading dashes mirror the C++ style:
```python
# ---------------------------------------------------------------------------
# Publishers
# ---------------------------------------------------------------------------
```

**Algorithm comments** for non-trivial logic (e.g., full COBS algorithm walkthrough in `protocol.py`):
```python
# Walk through *data*, maintaining a running group:
#   * code_idx points to where the overhead byte for the current group lives
```

**Method docstrings** on all non-trivial methods with parameter and return description.

---

## Error Handling Patterns

### Firmware

- No exceptions (Arduino/AVR runtime)
- Range checks on sensor readings: ultrasonic returns `0.0f` for out-of-range (`d < 2.0f || d > 400.0f`)
- Fall detection: ISR checks `angle < FALL_MIN || angle > FALL_MAX`, sets `g_fallen = true`, calls `setMotors(0)` and returns immediately
- `constrain()` used for motor PWM clamping: `constrain(cmd, -PWM_CAP, PWM_CAP)`
- `static_assert` for compile-time struct size verification in `include/protocol.h`

### Python (ROS2 nodes)

- Serial exceptions caught in reader thread: `except serial.SerialException as exc:` → `logger.error()` then break
- Struct decode errors caught at dispatch: `except (ValueError, struct.error) as exc:` → `logger.error()`
- COBS decode failure returns `None`; callers check for `None` before proceeding
- Frame parse failure returns `None`; logged at DEBUG level (not ERROR, expected noise)
- `assert SENSOR_DATA_SIZE == 40` at module level as a sanity check

---

## Firmware-Specific Patterns

### ISR Safety

**Rule:** Never call `sei()` inside `balanceCar()` / `balanceISR()`. The 5 ms MsTimer2 ISR runs with interrupts disabled; re-enabling them would corrupt PID state.

**Encoder snapshot pattern** (atomic read + zero in ISR, avoids race with encoder ISRs):
```cpp
uint8_t l = enc_left_count;  enc_left_count  = 0;
uint8_t r = enc_right_count; enc_right_count = 0;
```

**Main loop reads ISR globals** inside a `noInterrupts()` block:
```cpp
noInterrupts();
float a = g_angle;
int   c = g_cmd;
float s = g_speed;
bool  f = g_fallen;
interrupts();
```

**`volatile` usage rules:**
- All ISR-written globals are `volatile`: `enc_left_count`, `enc_right_count`, `g_angle`, `g_cmd`, `g_speed`, `g_fallen`
- Module-level sensor exports that are written by ISRs are `volatile`: `echo_start`, `echo_end`, `echo_received`, `left_receive_flag`, `right_receive_flag`

**`static` inside ISR:** All per-ISR-call state (integrators, previous values, counters) declared `static` inside `balanceISR()` body — avoids global namespace pollution and ensures they persist across ISR invocations.

### Non-Blocking Sensor Updates

All sensor functions (`ultrasonicUpdate()`, `irObstacleUpdate()`, `voltageMeasure()`) use a timestamp-gating pattern — no `delay()` calls:
```cpp
unsigned long now = millis();
if (now - trig_time >= 50) {
    trig_time = now;
    // ... do work
}
```

### `#define` vs Constants

PID tuning constants and physical constants are `#define` macros in `include/balance.h` with `#ifndef` guards to allow `-D` build flag overrides:
```cpp
#ifndef KP_BALANCE
#define KP_BALANCE 55.0
#endif
```

Pin assignments in `include/pins.h` are `#define` macros (not `const int`), per Arduino convention.

---

## ROS2-Specific Patterns

### Node Structure

All nodes follow this structure:
1. `super().__init__("node_name")` in `__init__`
2. `declare_parameter()` for all parameters with defaults
3. `get_parameter().value` to read them
4. Publishers created with named QoS profiles (`_BEST_EFFORT_10`, `_RELIABLE_5`)
5. Subscriptions created via `create_subscription()`
6. Background threads started as `daemon=True`
7. `destroy_node()` overridden for cleanup (close serial port)

### QoS Selection Pattern

Two named profiles defined at module level, reused across all publishers:
- `_BEST_EFFORT_10`: sensor streams (IMU, odom, scan, balance angle, IR, raw frame)
- `_RELIABLE_5`: state and battery (robot_state, battery_state)

### Publisher Naming Convention

Publishers stored as `self._pub_<topic_suffix>`:
- `self._pub_imu`, `self._pub_odom`, `self._pub_scan`, `self._pub_battery`
- `self._pub_balance_angle`, `self._pub_ir`, `self._pub_robot_state`, `self._pub_raw`

### Serial Thread Safety

All serial writes protected by a `threading.Lock`:
```python
with self._serial_lock:
    self._serial.write(wire)
```

The reader thread owns serial reads exclusively (no lock needed for reads since only one consumer).

### Sim / Hardware Parity

`sim_bridge_node.py` is structured to be a drop-in replacement for `serial_bridge_node.py`: same topic names, same QoS profiles, same message types, same constant names. Constants shared between the two are duplicated (not imported from a shared module).

---

## Git Commit Style

Commits follow `<scope>: <imperative description>` format:
```
Makefile: add drive target with correct cmd_vel remap
Fix cmake Python selection: add ROS build deps to venv, pin Python3_EXECUTABLE
Add hardware-free simulation mode (tumbller_sim)
Improve balance control: DLPF, gyro calibration, dead-band, anti-windup
```

- Scope prefix for file/component (`Makefile:`, `Fix <component>:`, `Add <feature>`)
- No ticket numbers
- Body used for detail when scope is non-obvious (parenthetical in subject line)
- Single-line subjects; no multi-paragraph bodies observed
