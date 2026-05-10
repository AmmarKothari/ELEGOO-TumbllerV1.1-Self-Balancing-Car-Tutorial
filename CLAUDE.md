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
