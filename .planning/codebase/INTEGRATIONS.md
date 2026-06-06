# External Integrations
_Last updated: 2026-06-05_

## Summary

The system integrates a physical ATmega328P robot with a host PC via UART serial (USB or Bluetooth HC-05). The host side connects to ROS2 Kilted for sensor processing and SLAM, streams live data to Foxglove Studio over WebSocket, and records runs to rosbag2/MCAP files. No cloud APIs or network services are used at runtime.

---

## Firmware ↔ Host Serial Protocol

**Transport:** UART, 115200 baud, 8N1

**Physical connections:**
- USB: `/dev/ttyUSB0` (CH340 or similar USB-serial adapter on Nano)
- Bluetooth: `/dev/rfcomm0` (HC-05 module, configured to 115200 baud via AT mode)

**Framing:** COBS (Consistent Overhead Byte Stuffing)
- Delimiter: `0x00` byte
- XOR checksum appended before COBS encoding
- Frame layout (pre-COBS): `[MSG_TYPE:1] [PAYLOAD_LEN:1] [PAYLOAD:N] [CHECKSUM:1]`
- Implementation: `firmware/src/protocol.cpp`, `firmware/include/protocol.h`
- Python decoder: `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/protocol.py`

**Message types:**

| ID | Name | Direction | Payload size |
|----|------|-----------|-------------|
| 0x01 | SENSOR_DATA | firmware → host | 40 bytes |
| 0x02 | CMD_MOTION | host → firmware | 2 bytes |
| 0x03 | CMD_RESET_ODOM | host → firmware | 0 bytes |
| 0x04 | HEARTBEAT | firmware → host | 4 bytes |

**SENSOR_DATA payload layout** (little-endian, packed struct `SensorDataPayload` in `firmware/include/protocol.h`):

| Offset | Type | Field |
|--------|------|-------|
| 0 | uint32 | timestamp_ms |
| 4–14 | int16×6 | ax, ay, az, gx, gy, gz |
| 16 | float32 | kalman_angle (degrees) |
| 20 | int32 | encoder_left_cumulative |
| 24 | int32 | encoder_right_cumulative |
| 28 | float32 | ultrasonic_cm |
| 32 | float32 | battery_voltage |
| 36 | uint8 | motion_mode |
| 37 | uint8 | function_mode |
| 38 | uint8 | left_ir_obstacle |
| 39 | uint8 | right_ir_obstacle |

**Streaming rates:**
- SENSOR_DATA: 20 Hz
- HEARTBEAT: 1 Hz

**Serial bridge node** (`ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py`):
- Daemon reader thread calls `serial.read(64)` with 0.01 s timeout
- Accumulates bytes via `_process_byte()` until `0x00` delimiter
- Serial writes for CMD_MOTION protected by `threading.Lock`
- Python serial library: `pyserial`

---

## ROS2 Topics

All topics prefixed with `/tumbller/`. Published by `serial_bridge_node` unless noted.

| Topic | Message Type | Notes |
|-------|-------------|-------|
| `/tumbller/imu/data` | `sensor_msgs/Imu` | MPU6050 raw + Kalman angle fused |
| `/tumbller/odom` | `nav_msgs/Odometry` | Midpoint integration, TF broadcast |
| `/tumbller/scan` | `sensor_msgs/LaserScan` | Single beam at 0°, HC-SR04 range |
| `/tumbller/battery_state` | `sensor_msgs/BatteryState` | Low threshold: 7.0 V |
| `/tumbller/balance_angle` | `std_msgs/Float32` | Kalman tilt in degrees |
| `/tumbller/ir_obstacles` | `tumbller_msgs/IrObstacles` | Left/right obstacle booleans |
| `/tumbller/robot_state` | `tumbller_msgs/RobotState` | Mode + angle + battery + low_battery |
| `/tumbller/raw_sensor_frame` | `tumbller_msgs/SensorFrame` | Full unpacked firmware frame |
| `/tumbller/cmd_vel` | `geometry_msgs/Twist` | Input: nav stack / teleop |
| `/map` | `nav_msgs/OccupancyGrid` | Published by slam_toolbox |

**TF tree:** `serial_bridge_node` broadcasts `odom → base_link`; `robot_state_publisher` broadcasts `base_link → imu_link`, `base_link → ultrasonic_link`, `base_link → wheel_*`

---

## Sensor Hardware

**IMU: MPU6050**
- Interface: I2C (address 0x68 default)
- Driver: `firmware/lib/MPU6050/` (vendored)
- I2C abstraction: `firmware/lib/I2Cdev/` (Fastwire variant, `-DI2CDEV_IMPLEMENTATION=I2CDEV_BUILTIN_FASTWIRE`)
- Output: 16-bit raw accel/gyro (16384 LSB/g, 131 LSB/°/s) + Kalman-filtered tilt angle

**Kalman Filter:**
- Library: `firmware/lib/KalmanFilter/` (vendored, single-axis)
- Fuses accel pitch and gyro rate → `kalman_angle` (degrees from vertical)

**Ultrasonic Range Sensor: HC-SR04**
- Interface: digital trigger/echo, pins `TRIG_PIN=11`, `ECHO_PIN=17(A3)` (`firmware/include/pins.h`)
- Driver: `firmware/src/sensors.cpp`
- Range: 0–400 cm; 0.0 returned on timeout/out-of-range
- Used as single-beam LaserScan for slam_toolbox

**IR Obstacle Sensors (×2)**
- Interface: analog ADC, pins `LEFT_RECEIVE_PIN=14(A0)`, `RIGHT_RECEIVE_PIN=15(A1)`
- IR emitter: `IR_SEND_PIN=9`
- Driver: `firmware/src/sensors.cpp`

**Motor Encoders (×2)**
- Interface: pin-change interrupts via `PinChangeInt` library (`firmware/lib/PinChangeInt/`)
- Pins: `ENCODER_LEFT_A_PIN=2`, `ENCODER_RIGHT_A_PIN=4`
- CPR: 20 counts/revolution

**DC Motors (×2, DRV8835 or equivalent H-bridge)**
- PWM pins: `PWMA_LEFT=5`, `PWMB_RIGHT=6`
- Direction pins: `AIN1=7`, `BIN1=12`
- Standby: `STBY_PIN=8`

**RGB LEDs: NeoPixel strip**
- Pin: `RGB_PIN=3`, count: 4 pixels
- Library: `adafruit/Adafruit NeoPixel @ ^1.12.3` (PlatformIO registry)

**Battery monitoring:**
- ADC pin: `VOL_MEASURE_PIN=16(A2)`
- Low-voltage threshold: 7.0 V

**Bluetooth: HC-05**
- Shares UART with USB (same Arduino Serial)
- Must be pre-configured to 115200 baud via AT mode
- AT config: `AT+UART=115200,0,0` at 38400 baud with button held on power-on

---

## SLAM Integration

**Library:** slam_toolbox (ROS2 package `ros-kilted-slam-toolbox`)

**Config:** `ros2_ws/src/tumbller_slam/config/mapper_params_online_async.yaml`

**Key settings for single-beam ultrasonic operation:**
- `use_scan_matching: false` — single beam cannot scan-match
- `do_loop_closing: false`
- `max_laser_range: 4.0` m
- `scan_buffer_size: 1`
- `threads: 1`
- `resolution: 0.05` m/cell
- Solver: Ceres with Levenberg-Marquardt

**Input topic:** `/tumbller/scan`
**Output topic:** `/map` (`nav_msgs/OccupancyGrid`)
**Map saved to:** `/tmp/tumbller_map`

---

## Visualization: Foxglove Studio

**Bridge:** `ros-kilted-foxglove-bridge` (WebSocket server)

**Port:** `ws://localhost:8765`

**Layout:** `.foxglove/layout.json` and `.foxglove/layout.foxe`

**Usage:** External desktop application (https://foxglove.dev/download); connects over network to the bridge running in the Docker container (host network mode required)

---

## Data Recording: rosbag2 / MCAP

**Format:** MCAP (default rosbag2 storage plugin in Kilted)

**Package:** `tumbller_data_collection` (`ros2_ws/src/tumbller_data_collection/`)

**Launch:** `make record BAG_DIR=~/tumbller_bags`

**Replay:** `make replay BAG=<path>` (loops with `--loop`)

---

## Custom Message Types

Defined in `ros2_ws/src/tumbller_msgs/msg/`:

- `IrObstacles.msg` — left/right obstacle booleans with header
- `RobotState.msg` — motion_mode, function_mode, kalman_angle, battery_voltage, low_battery flag
- `SensorFrame.msg` — complete unpacked SENSOR_DATA payload with ROS header (mirrors `SensorDataPayload` struct)

---

## Odometry Constants

These are embedded in `serial_bridge_node.py` as defaults (overridable via ROS params):

| Constant | Value | Source |
|----------|-------|--------|
| Wheel diameter | 65 mm | Physical measurement |
| Wheelbase | 112 mm | Physical measurement |
| Encoder CPR | 20 counts/rev | Hardware spec |
| METERS_PER_COUNT | π × 0.065 / 20 ≈ 0.01021 m | Derived |

Integration method: midpoint (`mid_theta = theta + delta_theta / 2.0`)

---

## cmd_vel → Firmware Mapping

`serial_bridge_node` subscribes to `/tumbller/cmd_vel` (`geometry_msgs/Twist`) and maps to `CMD_MOTION` frames:

- `linear.x > SPEED_THRESHOLD (0.05 m/s)` → `MOTION_FORWARD`
- `linear.x < -SPEED_THRESHOLD` → `MOTION_BACKWARD`
- `angular.z > TURN_THRESHOLD (0.15 rad/s)` → `MOTION_TURNLEFT`
- `angular.z < -TURN_THRESHOLD` → `MOTION_TURNRIGHT`
- Otherwise → `MOTION_STANDBY`

Teleop: `ros-kilted-teleop-twist-keyboard` with remap `cmd_vel:=/tumbller/cmd_vel`
