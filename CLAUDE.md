# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Project Overview

ELEGOO Tumbller V1.1 transformed into an indoor occupancy-mapping data-collection platform. The robot streams all sensor data over serial to a host PC running ROS2 Kilted, which produces odometry, IMU, and single-beam LaserScan topics that feed slam_toolbox for 2D floor-plan generation. All runs are recorded with rosbag2/MCAP and visualized live in Foxglove Studio.

**Legacy Arduino code** is in `Tumbller_Code_20191012/` (reference only). **New firmware** is in `firmware/` (PlatformIO).

---

## Quick Start

```bash
# Flash firmware (USB, ATmega328P old bootloader)
make flash SERIAL_PORT=/dev/ttyUSB0

# Run full ROS2 stack + SLAM + Foxglove bridge
make slam SERIAL_PORT=/dev/ttyUSB0

# Open Foxglove Studio → connect to ws://localhost:8765

# Record a mapping run (rosbag2/MCAP)
make record BAG_DIR=~/tumbller_bags
```

For Bluetooth: configure HC-05 to 115200 baud via AT mode, then use the same commands with the rfcomm device path (e.g. `/dev/rfcomm0`).

---

## Firmware (`firmware/`)

**Platform:** PlatformIO + Arduino framework, ATmega328P (old bootloader), 115200 baud.

### Build & Flash

```bash
cd firmware
pio run -e nano328old -t upload --upload-port /dev/ttyUSB0
pio device monitor --port /dev/ttyUSB0 --baud 115200 --filter hexlify
```

### Architecture

The balance controller runs in a **5 ms MsTimer2 ISR** (`balanceCar()` in `src/balance.cpp`). **Do not call `sei()` inside this ISR** — that would allow re-entrant execution and corrupt all PID state.

Encoder counts are snapshotted atomically at the top of the ISR (interrupts are already off) into locals, then the volatile counters are zeroed. The snapshot locals are used for both the cumulative odometry (`encoder_left/right_cumulative`) and the speed-loop accumulators.

`loop()` reads the ISR's globals in a `noInterrupts()` block only when building a sensor snapshot for transmission.

**Streaming:** SENSOR_DATA at 20 Hz, HEARTBEAT at 1 Hz, both over the same serial UART used for Bluetooth.

### Binary Protocol (`include/protocol.h`, `src/protocol.cpp`)

COBS-framed, 0x00 as delimiter, XOR checksum. Frame layout (pre-COBS):
```
[MSG_TYPE:1] [PAYLOAD_LEN:1] [PAYLOAD:N] [CHECKSUM:1]
```

| ID   | Name             | Direction       | Payload size |
|------|------------------|-----------------|--------------|
| 0x01 | SENSOR_DATA      | firmware → host | 40 bytes     |
| 0x02 | CMD_MOTION       | host → firmware | 2 bytes      |
| 0x03 | CMD_RESET_ODOM   | host → firmware | 0 bytes      |
| 0x04 | HEARTBEAT        | firmware → host | 4 bytes      |

SENSOR_DATA payload (40 bytes, little-endian, packed):
```
offset  type     field
0       uint32   timestamp_ms
4-14    int16×6  ax,ay,az,gx,gy,gz  (raw MPU6050; 16384 LSB/g, 131 LSB/°/s)
16      float    kalman_angle        (degrees, tilt from vertical)
20      int32    encoder_left_cumulative
24      int32    encoder_right_cumulative
28      float    ultrasonic_cm       (0.0 = timeout/out of range)
32      float    battery_voltage     (volts)
36      uint8    motion_mode
37      uint8    function_mode
38      uint8    left_ir_obstacle
39      uint8    right_ir_obstacle
```

### Key Files

| File | Purpose |
|---|---|
| `src/main.cpp` | `setup()`/`loop()`, serial RX state machine, sensor dispatch |
| `src/balance.cpp` | 5 ms PID ISR, encoder ISRs, motor driver, MPU6050/Kalman init |
| `src/protocol.cpp` | COBS encode/decode, frame build/parse |
| `src/sensors.cpp` | Ultrasonic HC-SR04, IR obstacle sensors, battery ADC |
| `include/pins.h` | All pin assignments |
| `include/modes.h` | MOTION_MODE and FUNCTION_MODE enums with explicit uint8 values |
| `include/protocol.h` | Wire structs (SensorDataPayload etc.), function declarations |
| `include/balance.h` | PID tuning macros, extern declarations for ISR-shared globals |
| `lib/` | Vendored: MPU6050, KalmanFilter, I2Cdev, MsTimer2, PinChangeInt |

### PID Tuning

Constants are macros in `include/balance.h` (overridable via `-D` build flags):

```
KP_BALANCE=55.0, KD_BALANCE=0.75    (tilt)
KP_SPEED=10.0,   KI_SPEED=0.26      (velocity)
KP_TURN=2.5,     KD_TURN=0.5        (yaw)
angle_zero=0.0                       (mechanical zero offset, adjust per robot)
```

Fall detection window: ±22° (`BALANCE_ANGLE_MIN`/`BALANCE_ANGLE_MAX`).

---

## ROS2 Workspace (`ros2_ws/`)

**Distro:** Kilted Kaiju (Ubuntu 25.04, Python 3.13)

```bash
cd ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### Packages

| Package | Type | Role |
|---|---|---|
| `tumbller_msgs` | ament_cmake | Custom messages: IrObstacles, RobotState, SensorFrame |
| `tumbller_hardware_interface` | ament_python | Serial bridge node: parses COBS frames → publishes all ROS2 topics |
| `tumbller_description` | ament_cmake | URDF (base_link, wheels, imu_link, ultrasonic_link) |
| `tumbller_bringup` | ament_python | Launch files: tumbller / slam / data_collection |
| `tumbller_slam` | ament_cmake | slam_toolbox config for single-beam ultrasonic |
| `tumbller_data_collection` | ament_python | rosbag2/MCAP recording node |

### Topic Map

| Topic | Type | Publisher |
|---|---|---|
| `/tumbller/imu/data` | sensor_msgs/Imu | serial_bridge |
| `/tumbller/odom` | nav_msgs/Odometry | serial_bridge |
| `/tumbller/scan` | sensor_msgs/LaserScan | serial_bridge (single beam at 0°) |
| `/tumbller/battery_state` | sensor_msgs/BatteryState | serial_bridge |
| `/tumbller/balance_angle` | std_msgs/Float32 | serial_bridge |
| `/tumbller/ir_obstacles` | tumbller_msgs/IrObstacles | serial_bridge |
| `/tumbller/robot_state` | tumbller_msgs/RobotState | serial_bridge |
| `/tumbller/raw_sensor_frame` | tumbller_msgs/SensorFrame | serial_bridge |
| `/tumbller/cmd_vel` | geometry_msgs/Twist | nav stack / teleop |
| `/map` | nav_msgs/OccupancyGrid | slam_toolbox |

### serial_bridge_node.py

Key design decisions:
- Daemon reader thread (`serial.read(64)`, timeout=0.01s) feeds bytes to `_process_byte()` which accumulates until 0x00 delimiter, then dispatches
- First SENSOR_DATA frame seeds `_enc_left_prev`/`_enc_right_prev` to avoid phantom odometry jump on connect
- Serial writes (cmd_vel → CMD_MOTION) protected by `threading.Lock`
- Odometry uses midpoint integration: `mid_theta = theta + delta_theta/2.0`

**Odometry constants:**
- Wheel diameter: 65 mm, wheelbase: 112 mm, encoder CPR: 20 counts/rev
- `METERS_PER_COUNT = π × 0.065 / 20 ≈ 0.01021 m/count`

### slam_toolbox Config

`tumbller_slam/config/mapper_params_online_async.yaml` has these non-default settings critical for single-beam operation:
- `use_scan_matching: false` — single beam cannot scan-match
- `do_loop_closing: false` — cannot close loops without geometry
- `max_laser_range: 4.0` — HC-SR04 max reliable range
- `scan_buffer_size: 1` — one range per scan
- `threads: 1` — no parallelism benefit for single-beam

---

## DevOps

### Docker

```bash
make docker-build   # builds tumbller-ros2:kilted
make docker-run     # runs full stack (requires /dev/ttyUSB0)
```

Host network mode is required for ROS2 DDS discovery. Foxglove bridge runs at port 8765.

### CI (GitHub Actions)

`.github/workflows/ci.yml` runs on push/PR:
1. `lint`: ruff check/format + mypy on Python packages
2. `build-and-test`: colcon build

### HC-05 Bluetooth Configuration

To switch from 9600 → 115200 baud (required for 20 Hz SENSOR_DATA over BT):
1. Hold HC-05 button while powering on → enters AT mode (LED blinks slowly)
2. Connect at 38400 baud: `AT+UART=115200,0,0`
3. Confirm: `AT+UART?` should return `+UART:115200,0,0`
4. Power cycle; now communicates at 115200

---

## Subagent Strategy (for future development)

This repo uses specialized subagents for development tasks:
- **Planning**: Sonnet — architecture decisions, protocol design, per-package specs
- **Execution**: Haiku — writing boilerplate files given explicit specs
- **Critical logic**: Sonnet — serial bridge, COBS protocol, ISR code
- **Review**: `voltagent-qa-sec:code-reviewer` — always review firmware before flashing

Always call `advisor` before committing to an approach on non-trivial tasks.

<!-- GSD:project-start source:PROJECT.md -->
## Project

**Tumbller — Indoor Mapping Robot Platform**

ELEGOO Tumbller V1.1 transformed from a toy self-balancing car into a hands-on ROS2 robotics learning platform. The robot streams sensor data wirelessly over Bluetooth to a laptop running ROS2 Kilted, which generates a live 2D floor plan in RViz via slam_toolbox, and ultimately supports autonomous navigation with Nav2. Built as a learning platform for embedded systems, ROS2, SLAM, and autonomous navigation.

**Core Value:** A self-balancing robot that maps its environment in real-time over Bluetooth and can autonomously navigate to goal poses — the full robotics stack from raw firmware to autonomous navigation, on $30 hardware.

### Constraints

- **Hardware**: ATmega328P — no Nav2 on robot; all planning/SLAM/Nav2 runs on laptop
- **Platform**: ROS2 Kilted (Ubuntu 25.04) — no backporting or distro changes
- **Sensors**: No new hardware in v1 — squeeze maximum from MPU6050, HC-SR04, encoders
- **Protocol**: 115200 baud UART — 20 Hz sensor data budget is tight over BT
- **Balance**: Self-balancing constraint limits max speed and wheel slip behavior
<!-- GSD:project-end -->

<!-- GSD:stack-start source:codebase/STACK.md -->
## Technology Stack

## Summary
## Firmware Layer
- MCU: ATmega328P (Arduino Nano, old bootloader variant)
- Clock: 16 MHz (`-DF_CPU=16000000L`)
- Build system: PlatformIO
- Board target: `nanoatmega328` (`env:nano328old` in `firmware/platformio.ini`)
- Framework: Arduino
- PlatformIO CLI (`pio run -e nano328old -t upload`)
- Upload speed: 115200 baud
- Serial monitor: 115200 baud
- Flash script: `scripts/flash.sh`
- `-DI2CDEV_IMPLEMENTATION=I2CDEV_BUILTIN_FASTWIRE` — uses fast I2C (Fastwire) implementation
- `-DARDUINO_AVR_NANO`
- `adafruit/Adafruit NeoPixel @ ^1.12.3` — RGB LED strip driver
- `MPU6050` — 6-axis IMU driver (I2C)
- `KalmanFilter` — single-axis Kalman filter for tilt estimation
- `I2Cdev` — I2C abstraction layer (Fastwire variant)
- `MsTimer2` — hardware Timer2 interrupt library for 5 ms ISR cadence
- `PinChangeInt` — pin-change interrupt library for encoder edges
## ROS2 / Host Layer
- Python 3.13 in CI (`actions/setup-python@v5`)
- Python 3.12 in Docker container (`python3.12-venv`, `/opt/tumbller_venv`)
- Virtual environment at `/opt/tumbller_venv` (Docker), `--system-site-packages` for ROS2 bindings
- `pyserial` — UART communication with firmware
- `numpy` — numerical computation for odometry
- `ruff` — linting and formatting
- `mypy` — static type checking
- `colcon-common-extensions` — ROS2 build tooling
- `ament_python` — `tumbller_hardware_interface`, `tumbller_bringup`, `tumbller_data_collection`, `tumbller_sim`
- `ament_cmake` — `tumbller_msgs`, `tumbller_description`, `tumbller_slam`
- `ros-kilted-ros-base`
- `ros-kilted-slam-toolbox` — 2D SLAM with Ceres solver
- `ros-kilted-foxglove-bridge` — WebSocket bridge at port 8765
- `ros-kilted-robot-state-publisher`
- `ros-kilted-joint-state-publisher`
- `ros-kilted-tf2-ros`, `ros-kilted-tf2-tools`
- `ros-kilted-nav-msgs`, `ros-kilted-sensor-msgs`, `ros-kilted-geometry-msgs`
- `ros-kilted-rmw-cyclonedds-cpp` — DDS middleware
- `ros-kilted-xacro` — URDF macro processor
- `ros-kilted-teleop-twist-keyboard`
- `ros-dev-tools`
## Containerization
- Image: `tumbller-ros2:kilted`
- Dockerfile: `docker/Dockerfile.kilted` (base: `ubuntu:24.04`)
- Compose: `docker/docker-compose.yml`
- Network mode: `host` (required for ROS2 DDS discovery)
- `ROS_DOMAIN_ID=42`
- Config: `.devcontainer/devcontainer.json`
- Setup script: `.devcontainer/setup.sh`
## CI/CD
- `lint`: Python 3.13, runs `ruff check`, `ruff format --check`, `mypy` on `tumbller_hardware_interface` and `tumbller_data_collection`
- `build-and-test`: colcon build of `tumbller_msgs`; full workspace build skipped if ROS2 Kilted not available in runner
- `ruff` — formatter and linter (config expected at project root or pyproject.toml)
- `mypy` with `--ignore-missing-imports`
## Tooling Summary
| Tool | Version / Notes | Purpose |
|------|-----------------|---------|
| PlatformIO | Current stable | Firmware build & flash |
| colcon | pip-installed | ROS2 workspace build |
| Docker | Compose v2 | Reproducible ROS2 runtime |
| ruff | pip-installed | Python lint + format |
| mypy | pip-installed | Python static typing |
| GitHub Actions | ubuntu-24.04 runners | CI |
| Foxglove Studio | External desktop app | Live data visualization (ws://localhost:8765) |
| rosbag2 / MCAP | Bundled with ROS2 | Data recording and replay |
<!-- GSD:stack-end -->

<!-- GSD:conventions-start source:CONVENTIONS.md -->
## Conventions

## Summary
## Naming Patterns
### Firmware (C++)
- Source: `snake_case.cpp` / `snake_case.h` — e.g., `src/sensors.cpp`, `include/protocol.h`
- Headers use `#pragma once` (not include guards)
- Vendored libraries in `lib/<LibraryName>/src/` retain upstream naming
- `camelCase` with a noun-verb pattern for init and update calls: `sensorsInit()`, `ultrasonicUpdate()`, `irObstacleUpdate()`, `voltageMeasure()`
- ISR functions: `balanceCar()`, `encoderLeft()`, `encoderCountLeftA()`
- Motor helpers: `setMotors(int cmd)`, `carForward()`, `carBack()`, `carStop()`
- Global ISR-shared state: `volatile` prefix is explicit, named with `g_` prefix for globals exported to `loop()`: `g_angle`, `g_cmd`, `g_speed`, `g_fallen`, `g_battery_voltage`
- Encoder snapshot locals inside ISR: bare `l`, `r` (intentionally short, ISR-local)
- Static ISR state: `static` keyword used for integrators and previous values: `speed_filter`, `speed_integral`, `cmd_prev`
- Sensor globals without `g_` prefix for module-level exported state: `distance_cm`, `left_is_obstacle`, `right_is_obstacle`
- Constants: `UPPER_SNAKE_CASE` macros — `KP_BALANCE`, `FALL_MIN`, `PWM_CAP`, `TRIG_PIN`
- `PascalCase`: `SensorDataPayload`, `CmdMotionPayload`, `HeartbeatPayload`
- `UPPER_SNAKE_CASE` values within `UPPER_SNAKE` enum types: `MOTION_MODE::FORWARD`, `FUNCTION_MODE::BLUETOOTH`
- Enums typed as `: uint8_t` explicitly (see `include/modes.h`)
### ROS2 Python
- `snake_case.py` — `serial_bridge_node.py`, `protocol.py`, `bag_record_node.py`
- Launch files: `snake_case.launch.py`
- `PascalCase`: `SerialBridgeNode`, `SensorData`, `SimBridgeNode`
- Public: `snake_case` — `destroy_node()`, `main()`
- Private (node-internal): leading underscore `_snake_case` — `_serial_reader()`, `_process_byte()`, `_process_frame()`, `_handle_sensor_data()`, `_cmd_vel_callback()`, `_compute_odometry()`
- `UPPER_SNAKE_CASE`: `MSG_SENSOR_DATA`, `MOTION_STANDBY`, `SPEED_THRESHOLD`, `LOW_BATTERY_V`
- Private module constants: leading underscore `_BEST_EFFORT_10`, `_RELIABLE_5`, `_DEFAULT_WHEEL_DIAMETER_M`
- Field names `snake_case`: `timestamp_ms`, `encoder_left_cumulative`, `kalman_angle`
### ROS2 Topic Names
- Namespace prefix `/tumbller/` for all robot topics
- `snake_case` topic names: `/tumbller/imu/data`, `/tumbller/balance_angle`, `/tumbller/ir_obstacles`, `/tumbller/raw_sensor_frame`
- Frame IDs: `snake_case` — `imu_link`, `base_link`, `ultrasonic_link`, `odom`
## Code Style
### Python
- `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/`
- `ros2_ws/src/tumbller_data_collection/tumbller_data_collection/`
- `from __future__ import annotations` at the top of all node files
- Standard library first, then third-party (`rclpy`, `serial`, `tf2_ros`), then message types, then local package imports
- Grouped with blank lines between groups
- Full annotations on all public functions and methods
- `Optional[int]` used for nullable state (`_enc_left_prev`, `_enc_right_prev`)
- Return types always annotated: `-> None`, `-> tuple[float, float, float]`, `-> bytes | None`
### C++ / Arduino Firmware
- 4-space indentation throughout
- Opening braces on same line for functions and control flow
- Comment banners use `// ---...---` separator lines to delimit logical sections within files
- `static_assert` used to verify wire struct size: `static_assert(sizeof(SensorDataPayload) == 40, ...)`
- Floating point literals always typed explicitly: `0.0f`, `55.0f`, `0.75f`
## Comment Conventions
### Firmware Comments
### Python Comments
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
## Firmware-Specific Patterns
### ISR Safety
- All ISR-written globals are `volatile`: `enc_left_count`, `enc_right_count`, `g_angle`, `g_cmd`, `g_speed`, `g_fallen`
- Module-level sensor exports that are written by ISRs are `volatile`: `echo_start`, `echo_end`, `echo_received`, `left_receive_flag`, `right_receive_flag`
### Non-Blocking Sensor Updates
### `#define` vs Constants
#ifndef KP_BALANCE
#define KP_BALANCE 55.0
#endif
## ROS2-Specific Patterns
### Node Structure
### QoS Selection Pattern
- `_BEST_EFFORT_10`: sensor streams (IMU, odom, scan, balance angle, IR, raw frame)
- `_RELIABLE_5`: state and battery (robot_state, battery_state)
### Publisher Naming Convention
- `self._pub_imu`, `self._pub_odom`, `self._pub_scan`, `self._pub_battery`
- `self._pub_balance_angle`, `self._pub_ir`, `self._pub_robot_state`, `self._pub_raw`
### Serial Thread Safety
### Sim / Hardware Parity
## Git Commit Style
- Scope prefix for file/component (`Makefile:`, `Fix <component>:`, `Add <feature>`)
- No ticket numbers
- Body used for detail when scope is non-obvious (parenthetical in subject line)
- Single-line subjects; no multi-paragraph bodies observed
<!-- GSD:conventions-end -->

<!-- GSD:architecture-start source:ARCHITECTURE.md -->
## Architecture

## Summary
## System Overview
```
```
## Component Responsibilities
| Component | Responsibility | Key File |
|-----------|----------------|----------|
| `balanceCar()` ISR | 5ms PID loop: tilt + speed + turn control, motor drive | `firmware/src/balance.cpp` |
| Encoder ISRs | Count wheel pulses, snapshot into ISR locals each period | `firmware/src/main.cpp` lines 37-38 |
| `ultrasonicUpdate()` | Non-blocking HC-SR04 state machine (50ms period) | `firmware/src/sensors.cpp` |
| `irObstacleUpdate()` | Non-blocking IR obstacle detect with 10-sample sliding filter | `firmware/src/sensors.cpp` |
| `voltageMeasure()` | ADC read through 10k/1.5k divider against 1.1V internal ref | `firmware/src/sensors.cpp` |
| `proto_build_sensor_data()` | Pack 40-byte payload, COBS encode, append 0x00 delimiter | `firmware/src/protocol.cpp` |
| `SerialBridgeNode` | Daemon reader thread → COBS decode → 8 ROS2 topic publishers | `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py` |
| `SimBridgeNode` | Hardware-free drop-in: unicycle kinematic model, same topic set | `ros2_ws/src/tumbller_sim/tumbller_sim/sim_bridge_node.py` |
| `slam_toolbox` | Consumes `/tumbller/scan` + odometry TF → occupancy grid `/map` | config: `ros2_ws/src/tumbller_slam/config/mapper_params_online_async.yaml` |
| `tumbller_data_collection` | rosbag2/MCAP recording node | `ros2_ws/src/tumbller_data_collection/` |
## Firmware Architecture
### ISR/Main Loop Split
- Reads and zeroes encoder volatile counters atomically (interrupts already disabled in ISR)
- Reads MPU6050 via I2C, runs Kalman filter
- Speed loop: runs every 8 ISR calls (40 ms), low-pass filters speed, PI with anti-windup
- Balance output: `KP_BALANCE * (angle - angle_zero) + KD_BALANCE * gyro_x`
- Combined: `cmd = -(balance_out - speed_control_out)` (motors physically inverted)
- Fall detection: |angle| > 22° OR 5s motor-on timeout → stop, set `g_fallen`
- Writes to `volatile` globals: `g_angle`, `g_cmd`, `g_speed`, `g_fallen`
- Calls non-blocking sensor update functions every iteration: `ultrasonicUpdate()`, `irObstacleUpdate()`, `voltageMeasure()`
- Reads ISR globals with `noInterrupts()` guard
- Builds and transmits `SensorDataPayload` at ~20 Hz
- Transmits `HEARTBEAT` at ~1 Hz
- Receives and parses host commands (`CMD_MOTION`, `CMD_RESET_ODOM`)
### PID Constants (firmware defaults, overridable via `-D` build flags)
| Constant | Default | Purpose |
|----------|---------|---------|
| `KP_BALANCE` | 55.0 | Tilt proportional |
| `KD_BALANCE` | 0.75 | Tilt derivative (uses Kalman gyro) |
| `KP_SPEED` | 10.0 | Speed proportional (main.cpp overrides to 5.0) |
| `KI_SPEED` | 0.26 | Speed integral (main.cpp overrides to 0.13) |
| `KP_TURN` | 2.5 | Turn proportional |
| `KD_TURN` | 0.5 | Turn derivative |
| `BALANCE_ANGLE_MIN/MAX` | ±22° | Fall detection window |
| `angle_zero` | 0.0° | Mechanical zero offset |
### Sensor ISR Architecture
## Serial / COBS Protocol
```
```
| ID | Name | Direction | Payload |
|----|------|-----------|---------|
| 0x01 | SENSOR_DATA | firmware → host | 40 bytes (packed struct) |
| 0x02 | CMD_MOTION | host → firmware | 2 bytes (motion_mode, function_mode) |
| 0x03 | CMD_RESET_ODOM | host → firmware | 0 bytes |
| 0x04 | HEARTBEAT | firmware → host | 4 bytes (uptime_ms uint32 LE) |
```
```
## ROS2 Node Graph
### Node: `serial_bridge` (`tumbller_hardware_interface`)
- Daemon reader thread: `serial.read(64)` with 10ms timeout → `_process_byte()` → `_process_frame()` → handlers
- ROS2 spin thread: handles timers, subscriptions (`cmd_vel` callback)
- Serial write lock: `threading.Lock` guards all `serial.write()` calls from `cmd_vel` callback
| Topic | Type | QoS |
|-------|------|-----|
| `/tumbller/imu/data` | `sensor_msgs/Imu` | BEST_EFFORT depth=10 |
| `/tumbller/odom` | `nav_msgs/Odometry` | BEST_EFFORT depth=10 |
| `/tumbller/scan` | `sensor_msgs/LaserScan` | BEST_EFFORT depth=10 |
| `/tumbller/battery_state` | `sensor_msgs/BatteryState` | RELIABLE depth=5 |
| `/tumbller/balance_angle` | `std_msgs/Float32` | BEST_EFFORT depth=10 |
| `/tumbller/ir_obstacles` | `tumbller_msgs/IrObstacles` | BEST_EFFORT depth=10 |
| `/tumbller/robot_state` | `tumbller_msgs/RobotState` | RELIABLE depth=5 |
| `/tumbller/raw_sensor_frame` | `tumbller_msgs/SensorFrame` | BEST_EFFORT depth=10 |
| Topic | Type | Action |
|-------|------|--------|
| `/tumbller/cmd_vel` | `geometry_msgs/Twist` | Maps to `CMD_MOTION` firmware command |
### Odometry
- `METERS_PER_COUNT = π × 0.065 / 20 ≈ 0.01021 m/count`
- `delta_s = (delta_right + delta_left) / 2`
- `delta_theta = (delta_right - delta_left) / 0.112`
- `mid_theta = theta + delta_theta / 2`
- `x += delta_s * cos(mid_theta)`, `y += delta_s * sin(mid_theta)`
- First frame seeds `_enc_left_prev` / `_enc_right_prev` without updating pose (phantom jump guard)
### Node: `sim_bridge` (`tumbller_sim`)
### slam_toolbox Configuration
- `use_scan_matching: false` — single beam has no geometry to match
- `do_loop_closing: false` — cannot close loops without features
- `max_laser_range: 4.0` — HC-SR04 reliable maximum
- `scan_buffer_size: 1` — one range per scan message
- `threads: 1` — no parallelism benefit
## Data Flow
### Sensor Data Path (20 Hz)
### Command Path (on demand)
## Key Design Decisions
## Anti-Patterns
### ISR re-entrancy risk via `sei()`
### Inconsistent PID constants between main.cpp and balance.h
## Error Handling
## Cross-Cutting Concerns
<!-- GSD:architecture-end -->

<!-- GSD:skills-start source:skills/ -->
## Project Skills

No project skills found. Add skills to any of: `.claude/skills/`, `.agents/skills/`, `.cursor/skills/`, `.github/skills/`, or `.codex/skills/` with a `SKILL.md` index file.
<!-- GSD:skills-end -->

<!-- GSD:workflow-start source:GSD defaults -->
## GSD Workflow Enforcement

Before using Edit, Write, or other file-changing tools, start work through a GSD command so planning artifacts and execution context stay in sync.

Use these entry points:
- `/gsd-quick` for small fixes, doc updates, and ad-hoc tasks
- `/gsd-debug` for investigation and bug fixing
- `/gsd-execute-phase` for planned phase work

Do not make direct repo edits outside a GSD workflow unless the user explicitly asks to bypass it.
<!-- GSD:workflow-end -->

<!-- GSD:profile-start -->
## Developer Profile

> Profile not yet configured. Run `/gsd-profile-user` to generate your developer profile.
> This section is managed by `generate-claude-profile` -- do not edit manually.
<!-- GSD:profile-end -->
