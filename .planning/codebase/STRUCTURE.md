# Codebase Structure
_Last updated: 2026-06-05_

## Summary

The repository has two active subsystems: `firmware/` (PlatformIO/Arduino for ATmega328P) and `ros2_ws/` (ROS2 Kilted workspace with six packages). A legacy Arduino sketch in `Tumbller_Code_20191012/` is reference-only and should not be modified. Top-level tooling is in `Makefile`, `docker/`, and `scripts/`.

---

## Directory Layout

```
ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial/
├── firmware/                   # Active: PlatformIO firmware for ATmega328P
│   ├── src/                    # Firmware source files
│   ├── include/                # Header files (pins, protocol, balance config)
│   ├── lib/                    # Vendored Arduino libraries
│   ├── platformio.ini          # PlatformIO build config
│   └── .pio/                   # Build artifacts (git-ignored)
│
├── ros2_ws/                    # Active: ROS2 Kilted workspace
│   ├── src/                    # Package source (only edit here)
│   │   ├── tumbller_msgs/      # Custom message definitions
│   │   ├── tumbller_hardware_interface/  # Serial bridge node
│   │   ├── tumbller_sim/       # Hardware-free simulation node
│   │   ├── tumbller_description/         # URDF + TF description
│   │   ├── tumbller_bringup/   # Launch files
│   │   ├── tumbller_slam/      # slam_toolbox config
│   │   └── tumbller_data_collection/     # rosbag2/MCAP recording
│   ├── build/                  # colcon build artifacts (git-ignored)
│   ├── install/                # colcon install tree (git-ignored)
│   └── log/                    # colcon build logs (git-ignored)
│
├── docker/                     # Docker image + compose for full stack
│   ├── Dockerfile.kilted       # ROS2 Kilted image definition
│   └── docker-compose.yml      # Service definitions (run, slam, sim)
│
├── scripts/                    # Host-side utility scripts
│   ├── flash.sh                # Wraps avrdude for firmware upload
│   └── serial_monitor.py       # Python serial monitor for raw debugging
│
├── .devcontainer/              # VS Code devcontainer config
├── .foxglove/                  # Foxglove Studio saved layout
│   ├── layout.json             # Panel layout (committed)
│   └── layout.foxe             # Binary layout export (untracked)
├── .github/workflows/          # GitHub Actions CI
│   └── ci.yml                  # lint + build-and-test
├── .planning/codebase/         # GSD codebase map documents
├── Makefile                    # Top-level developer workflow commands
├── CLAUDE.md                   # AI assistant guidance (committed)
├── README.md                   # Minimal project README
├── Schematic diagram.zip       # Hardware schematic (binary)
├── TumbllerV1.1 3D model.zip   # 3D model (binary)
│
└── Tumbller_Code_20191012/     # LEGACY: Original ELEGOO Arduino sketch
    └── Tumbller/               # Reference only — do not modify
```

---

## Key Source Files

### Firmware (`firmware/`)

| File | Purpose |
|------|---------|
| `firmware/src/main.cpp` | `setup()` / `loop()`: serial RX state machine, sensor dispatch, 20Hz SENSOR_DATA TX, 1Hz HEARTBEAT TX. Also defines balance ISR locally (separate from `balance.cpp` version). |
| `firmware/src/balance.cpp` | Full `balanceCar()` ISR with 3-loop PID (balance + speed + turn), encoder ISRs, motor driver, MPU6050/Kalman init via `carInitialize()` |
| `firmware/src/protocol.cpp` | COBS encode/decode, frame build (`proto_build_sensor_data`, `proto_build_heartbeat`), frame parse (`proto_parse_frame`) |
| `firmware/src/sensors.cpp` | Non-blocking `ultrasonicUpdate()`, `irObstacleUpdate()`, `voltageMeasure()` — all called from `loop()` |
| `firmware/include/protocol.h` | Wire structs (`SensorDataPayload`, `CmdMotionPayload`, `HeartbeatPayload`), message ID constants, function declarations |
| `firmware/include/balance.h` | PID tuning macros, extern declarations for ISR-shared globals, `carInitialize/carCalibrate/balanceCar` declarations |
| `firmware/include/pins.h` | All GPIO pin assignments for motors, encoders, ultrasonic, IR, voltage divider |
| `firmware/include/modes.h` | `MOTION_MODE` and `FUNCTION_MODE` enums with explicit `uint8_t` backing values |
| `firmware/include/sensors.h` | Sensor extern declarations, `sensorsInit` declaration |
| `firmware/platformio.ini` | PlatformIO env: `nano328old`, board `nanoatmega328old`, 115200 upload speed, lib dependencies |

### Vendored Libraries (`firmware/lib/`)

| Library | Purpose |
|---------|---------|
| `firmware/lib/MPU6050/` | I2C driver for InvenSense MPU6050 IMU |
| `firmware/lib/KalmanFilter/` | 1D Kalman filter for tilt angle from accel+gyro |
| `firmware/lib/I2Cdev/` | I2C abstraction layer (dependency of MPU6050) |
| `firmware/lib/MsTimer2/` | Timer2-based millisecond ISR (drives 5ms balance loop) |
| `firmware/lib/PinChangeInt/` | Pin-change interrupt routing for non-INT0/INT1 pins |

### ROS2 Workspace (`ros2_ws/src/`)

#### tumbller_hardware_interface

| File | Purpose |
|------|---------|
| `tumbller_hardware_interface/serial_bridge_node.py` | Main bridge: COBS framing, topic publishing, odometry, cmd_vel → serial |
| `tumbller_hardware_interface/protocol.py` | Python-side COBS codec, frame parser, message decoders — mirrors firmware `protocol.cpp` |

#### tumbller_sim

| File | Purpose |
|------|---------|
| `tumbller_sim/sim_bridge_node.py` | Hardware-free simulation: unicycle kinematic model, simulated IMU/scan noise, identical topic set as serial_bridge |

#### tumbller_msgs

| File | Purpose |
|------|---------|
| `msg/IrObstacles.msg` | `bool left_obstacle`, `bool right_obstacle` with Header |
| `msg/RobotState.msg` | motion_mode, function_mode, kalman_angle, battery_voltage, low_battery flag |
| `msg/SensorFrame.msg` | Raw pass-through of all 17 SENSOR_DATA fields + ROS header |

#### tumbller_description

| File | Purpose |
|------|---------|
| `urdf/tumbller.urdf` | Robot description: base_link, left/right wheels, imu_link, ultrasonic_link |
| `launch/` | URDF + robot_state_publisher launch |
| `rviz/` | RViz configuration |

#### tumbller_bringup

| File | Purpose |
|------|---------|
| `launch/tumbller.launch.py` | Base launch: serial_bridge + robot_state_publisher + foxglove_bridge |
| `launch/slam.launch.py` | Includes tumbller.launch + slam_toolbox online_async |
| `launch/data_collection.launch.py` | Includes tumbller.launch + rosbag2 recording node |
| `launch/sim.launch.py` | Launches sim_bridge in place of serial_bridge |

#### tumbller_slam

| File | Purpose |
|------|---------|
| `config/mapper_params_online_async.yaml` | slam_toolbox tuning for single-beam ultrasonic operation |

#### tumbller_data_collection

| Directory | Purpose |
|-----------|---------|
| `tumbller_data_collection/` | Recording node, MCAP output |
| `config/` | Recording configuration (topics to record, QoS overrides) |

### DevOps

| File | Purpose |
|------|---------|
| `Makefile` | Developer workflow: `make flash`, `make slam`, `make sim`, `make record`, `make drive`, `make docker-build` |
| `docker/Dockerfile.kilted` | Multi-stage image: ROS2 Kilted + workspace build |
| `docker/docker-compose.yml` | Services: `run` (hardware), `slam` (hardware+SLAM), `sim` (no hardware) |
| `.github/workflows/ci.yml` | CI: ruff lint/format, mypy, colcon build-and-test |
| `scripts/flash.sh` | Calls avrdude to upload compiled firmware hex |
| `scripts/serial_monitor.py` | Raw serial debug monitor, prints COBS frames as hex |

---

## Naming Conventions

**Firmware files:** `snake_case.cpp` / `snake_case.h`

**ROS2 Python files:** `snake_case_node.py`

**ROS2 packages:** `tumbller_<subsystem>` prefix for all custom packages

**Topics:** `/tumbller/<sensor_or_concept>` — all prefixed with `/tumbller/`

**Message files:** `CamelCase.msg`

---

## Where to Add New Code

**New firmware sensor:**
- Add pin definitions to `firmware/include/pins.h`
- Add update function (non-blocking state machine pattern) to `firmware/src/sensors.cpp` and declare in `firmware/include/sensors.h`
- Export value as `extern` global from `sensors.cpp`
- Add field to `SensorDataPayload` in `firmware/include/protocol.h` (update `SENSOR_DATA_PAYLOAD_LEN` and `static_assert`)
- Update `proto_build_sensor_data()` in `firmware/src/protocol.cpp`
- Update Python `decode_sensor_data()` in `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/protocol.py`
- Add publisher and publish call in `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py`

**New ROS2 message:**
- Add `.msg` file to `ros2_ws/src/tumbller_msgs/msg/`
- Add entry to `CMakeLists.txt` in `tumbller_msgs`

**New launch configuration:**
- Add `.launch.py` to `ros2_ws/src/tumbller_bringup/launch/`
- Add corresponding `make` target to `Makefile`

**New ROS2 node (Python):**
- Create package directory under `ros2_ws/src/tumbller_<name>/`
- Follow `ament_python` pattern (see `tumbller_hardware_interface` as reference)
- Add to workspace build; new nodes are auto-discovered by colcon

**PID tuning:**
- Edit macros in `firmware/include/balance.h`
- Or pass `-D` build flags via `firmware/platformio.ini` `build_flags`
- Do not redefine macros directly in `firmware/src/main.cpp` (existing conflict documented in ARCHITECTURE.md)

---

## Special Directories

**`firmware/.pio/`**
- Purpose: PlatformIO build cache, compiled libraries, hex output
- Generated: Yes
- Committed: No (in `.gitignore`)

**`ros2_ws/build/` and `ros2_ws/install/`**
- Purpose: colcon build artifacts and install trees
- Generated: Yes
- Committed: No (in `.gitignore`)

**`ros2_ws/log/`**
- Purpose: colcon build logs
- Generated: Yes
- Committed: No

**`Tumbller_Code_20191012/`**
- Purpose: Original ELEGOO reference firmware (self-contained Arduino project)
- Status: Legacy, read-only reference
- Committed: Yes (historical reference)

**`.planning/codebase/`**
- Purpose: GSD codebase map documents for AI-assisted development
- Generated: Yes (by map-codebase command)
- Committed: Yes
