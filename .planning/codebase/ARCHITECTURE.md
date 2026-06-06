# Architecture
_Last updated: 2026-06-05_

## Summary

The ELEGOO Tumbller V1.1 is a self-balancing robot repurposed as an indoor occupancy-mapping platform. Firmware running on an ATmega328P streams all sensor data over UART using a COBS-framed binary protocol. A host PC runs a ROS2 Kilted workspace that bridges the serial stream into standard topics, computes odometry, and feeds slam_toolbox for 2D map generation. All data flows outward from the robot: firmware produces, ROS2 consumes and republishes.

---

## System Overview

```
┌──────────────────────────────────────────────────────────────────────────┐
│                          ELEGOO Tumbller (ATmega328P)                    │
│                                                                          │
│  [MsTimer2 ISR 5ms]   [loop() 200ms]   [loop() non-blocking]            │
│   balanceCar()          serial print     ultrasonicUpdate()              │
│   PID balance+speed     debug text       irObstacleUpdate()              │
│   encoders snapshot                      voltageMeasure()                │
│                │                                │                        │
│                └──────────────┬─────────────────┘                        │
│                               ▼                                          │
│                    proto_build_sensor_data()      proto_build_heartbeat()│
│                    COBS encode → UART TX          COBS encode → UART TX  │
│                    20 Hz                          1 Hz                   │
└──────────────────────────────┬───────────────────────────────────────────┘
                                │ UART 115200 baud  (USB or HC-05 BT)
                                │ 0x00-delimited COBS frames
                                ▼
┌──────────────────────────────────────────────────────────────────────────┐
│             tumbller_hardware_interface / serial_bridge_node.py          │
│                                                                          │
│  daemon reader thread             ROS2 spin thread                       │
│  serial.read(64) loop             cmd_vel subscription                   │
│  _process_byte() framing          _cmd_vel_callback()                    │
│  _process_frame() dispatch        encode_cmd_motion() → UART TX          │
│  _handle_sensor_data()            protected by threading.Lock            │
│        │                                                                  │
│  publishes 8 topics + TF2                                                │
└────────┬─────────────────────────────────────────────────────────────────┘
         │
         ▼
┌──────────────────────────────────────────────────────────────────────────┐
│                          ROS2 Topic Graph                                │
│                                                                          │
│  /tumbller/imu/data          sensor_msgs/Imu                             │
│  /tumbller/odom              nav_msgs/Odometry                           │
│  /tumbller/scan              sensor_msgs/LaserScan  (single beam)        │
│  /tumbller/battery_state     sensor_msgs/BatteryState                    │
│  /tumbller/balance_angle     std_msgs/Float32                            │
│  /tumbller/ir_obstacles      tumbller_msgs/IrObstacles                   │
│  /tumbller/robot_state       tumbller_msgs/RobotState                    │
│  /tumbller/raw_sensor_frame  tumbller_msgs/SensorFrame                   │
│                                                                          │
│  TF: odom → base_link (broadcast per sensor frame)                       │
└──────┬──────────────────────┬──────────────────────┬────────────────────┘
       │  /tumbller/scan      │  /tumbller/odom       │  /tumbller/imu/data
       ▼                      ▼                        ▼
┌────────────────┐   ┌──────────────────┐   ┌───────────────────────────┐
│  slam_toolbox  │   │ tumbller_data_   │   │  foxglove_bridge          │
│  online async  │   │ collection node  │   │  ws://localhost:8765      │
│  → /map topic  │   │ rosbag2/MCAP     │   │  Foxglove Studio          │
└────────────────┘   └──────────────────┘   └───────────────────────────┘
       │
       ▼
┌──────────────────┐
│  /map            │
│  OccupancyGrid   │
│  5 cm resolution │
└──────────────────┘
```

---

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

---

## Firmware Architecture

### ISR/Main Loop Split

The firmware uses a strict two-layer execution model:

**MsTimer2 ISR — `balanceCar()` — every 5 ms** (`firmware/src/balance.cpp`)
- Reads and zeroes encoder volatile counters atomically (interrupts already disabled in ISR)
- Reads MPU6050 via I2C, runs Kalman filter
- Speed loop: runs every 8 ISR calls (40 ms), low-pass filters speed, PI with anti-windup
- Balance output: `KP_BALANCE * (angle - angle_zero) + KD_BALANCE * gyro_x`
- Combined: `cmd = -(balance_out - speed_control_out)` (motors physically inverted)
- Fall detection: |angle| > 22° OR 5s motor-on timeout → stop, set `g_fallen`
- Writes to `volatile` globals: `g_angle`, `g_cmd`, `g_speed`, `g_fallen`

**`loop()` — main thread** (`firmware/src/main.cpp` and `firmware/src/balance.cpp`)
- Calls non-blocking sensor update functions every iteration: `ultrasonicUpdate()`, `irObstacleUpdate()`, `voltageMeasure()`
- Reads ISR globals with `noInterrupts()` guard
- Builds and transmits `SensorDataPayload` at ~20 Hz
- Transmits `HEARTBEAT` at ~1 Hz
- Receives and parses host commands (`CMD_MOTION`, `CMD_RESET_ODOM`)

### PID Constants (firmware defaults, overridable via `-D` build flags)

Defined in `firmware/include/balance.h`:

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

Note: `firmware/src/main.cpp` redefines `KP_SPEED=5.0` and `KI_SPEED=0.13` locally (half the values in `balance.h`) — a known inconsistency between the two files.

### Sensor ISR Architecture

Encoder left uses `attachInterrupt(INT0)` on pin 2. Encoder right uses PCINT (pin change interrupt) `PCINT2_vect` on pin 4. Both ISRs increment `volatile uint8_t` counters; the balance ISR snapshots and zeroes these at the start of each 5ms period.

Ultrasonic echo uses `PinChangeInt` library ISR on `ECHO_PIN` — measures pulse width by recording `micros()` on rising and falling edges.

IR obstacle detection also uses `PinChangeInt` ISRs on left/right receive pins to count edges during 38 kHz carrier bursts.

---

## Serial / COBS Protocol

**Wire format** (`firmware/include/protocol.h`, `firmware/src/protocol.cpp`):

```
Wire: [COBS_ENCODED([MSG_TYPE:1][PAYLOAD_LEN:1][PAYLOAD:N][XOR_CHECKSUM:1])][0x00]
```

The 0x00 byte is both the COBS-encoded stream delimiter and the frame terminator. The Python bridge accumulates bytes until 0x00, then decodes.

**Message types:**

| ID | Name | Direction | Payload |
|----|------|-----------|---------|
| 0x01 | SENSOR_DATA | firmware → host | 40 bytes (packed struct) |
| 0x02 | CMD_MOTION | host → firmware | 2 bytes (motion_mode, function_mode) |
| 0x03 | CMD_RESET_ODOM | host → firmware | 0 bytes |
| 0x04 | HEARTBEAT | firmware → host | 4 bytes (uptime_ms uint32 LE) |

**SENSOR_DATA payload layout** (40 bytes, little-endian, `__attribute__((packed))`):

```
offset  type     field
0       uint32   timestamp_ms
4       int16    ax  (16384 LSB/g)
6       int16    ay
8       int16    az
10      int16    gx  (131 LSB/°/s)
12      int16    gy
14      int16    gz
16      float    kalman_angle (degrees, tilt from vertical)
20      int32    encoder_left_cumulative
24      int32    encoder_right_cumulative
28      float    ultrasonic_cm (0.0 = out-of-range)
32      float    battery_voltage (volts)
36      uint8    motion_mode
37      uint8    function_mode
38      uint8    left_ir_obstacle
39      uint8    right_ir_obstacle
```

The Python-side mirror is in `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/protocol.py` (not shown but imported as `decode_sensor_data`, `encode_cmd_motion`, `cobs_decode`, `parse_frame`).

---

## ROS2 Node Graph

### Node: `serial_bridge` (`tumbller_hardware_interface`)

**Source:** `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py`

**Threading model:**
- Daemon reader thread: `serial.read(64)` with 10ms timeout → `_process_byte()` → `_process_frame()` → handlers
- ROS2 spin thread: handles timers, subscriptions (`cmd_vel` callback)
- Serial write lock: `threading.Lock` guards all `serial.write()` calls from `cmd_vel` callback

**Publishers:**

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

**Subscriber:**

| Topic | Type | Action |
|-------|------|--------|
| `/tumbller/cmd_vel` | `geometry_msgs/Twist` | Maps to `CMD_MOTION` firmware command |

**cmd_vel mapping logic** (priority order):
1. `|linear.x| > 0.05 m/s` → FORWARD or BACKWARD
2. `|angular.z| > 0.15 rad/s` → TURNLEFT or TURNRIGHT
3. else → STANDBY

**TF published:** `odom → base_link` on every SENSOR_DATA frame.

### Odometry

Dead-reckoning with midpoint integration:
- `METERS_PER_COUNT = π × 0.065 / 20 ≈ 0.01021 m/count`
- `delta_s = (delta_right + delta_left) / 2`
- `delta_theta = (delta_right - delta_left) / 0.112`
- `mid_theta = theta + delta_theta / 2`
- `x += delta_s * cos(mid_theta)`, `y += delta_s * sin(mid_theta)`
- First frame seeds `_enc_left_prev` / `_enc_right_prev` without updating pose (phantom jump guard)

### Node: `sim_bridge` (`tumbller_sim`)

**Source:** `ros2_ws/src/tumbller_sim/tumbller_sim/sim_bridge_node.py`

Hardware-free drop-in replacement for `serial_bridge`. Implements unicycle kinematics, simulates all sensor noise, publishes identical topic set at identical rates and QoS. No serial port required. OBSTACLE parameter injects a fixed wall distance into scan.

### slam_toolbox Configuration

**Source:** `ros2_ws/src/tumbller_slam/config/mapper_params_online_async.yaml`

Key non-default settings for single-beam operation:
- `use_scan_matching: false` — single beam has no geometry to match
- `do_loop_closing: false` — cannot close loops without features
- `max_laser_range: 4.0` — HC-SR04 reliable maximum
- `scan_buffer_size: 1` — one range per scan message
- `threads: 1` — no parallelism benefit

---

## Data Flow

### Sensor Data Path (20 Hz)

1. MPU6050 polled in `balanceCar()` ISR via I2C (`firmware/src/balance.cpp`)
2. Kalman filter produces `g_kalman_angle`; encoder ISRs populate `encoder_left/right_cumulative`
3. Ultrasonic/IR/voltage updated in `loop()` via non-blocking state machines (`firmware/src/sensors.cpp`)
4. `loop()` copies all values into `SensorDataPayload`, calls `proto_build_sensor_data()` to COBS-encode and write to UART (`firmware/src/main.cpp`)
5. `SerialBridgeNode` reader thread receives bytes, reconstructs frame at 0x00 delimiter, COBS-decodes, verifies XOR checksum (`serial_bridge_node.py:_process_frame`)
6. `_handle_sensor_data()` unpacks struct, computes odometry, publishes 8 topics + TF2 (`serial_bridge_node.py:252-438`)
7. `slam_toolbox` subscribes to `/tumbller/scan` and `/tf` (odom→base_link), produces `/map`

### Command Path (on demand)

1. Nav stack or teleop publishes to `/tumbller/cmd_vel`
2. `_cmd_vel_callback()` maps Twist to motion/function mode bytes
3. `encode_cmd_motion()` builds COBS frame → `serial.write()` under lock
4. Firmware `loop()` serial RX state machine receives and applies mode

---

## Key Design Decisions

**Why COBS framing?** Binary protocol with 0x00 as frame delimiter. COBS eliminates 0x00 from payload bytes, making delimiter detection unambiguous without overhead of escape sequences.

**Why no scan matching in slam_toolbox?** The HC-SR04 provides a single range measurement per scan (1 range in the `ranges` array, `angle_min == angle_max == 0.0`). There are no geometric features to match, so scan matching is disabled; occupancy is inferred purely from odometry + range.

**Why daemon reader thread?** ROS2's executor is single-threaded by default. Blocking serial reads would stall topic callbacks. The daemon thread feeds bytes and dispatches handlers that publish on the ROS2 node — safe because rclpy publishers are thread-safe.

**Why midpoint odometry integration?** Midpoint (rather than forward Euler) integration reduces heading error accumulation over arcs, important for mapping accuracy.

**Motor polarity inversion:** In `balanceCar()`, `cmd < 0` drives the robot forward. The final command is negated (`cmd = -(int)total`) to compensate for physical motor wiring. This is a hardware-level convention documented in comments but must be respected in any motor control modifications.

---

## Anti-Patterns

### ISR re-entrancy risk via `sei()`

**What happens:** Calling `sei()` inside `balanceCar()` would allow the timer ISR to preempt itself.
**Why it's wrong:** All PID state (speed integrator, `cmd_prev`, `speed_filter`) would be corrupted.
**Do this instead:** Never call `sei()` inside `balanceCar()`. All interrupt-safe reads use the existing `noInterrupts()`/`interrupts()` guard in `loop()`.

### Inconsistent PID constants between main.cpp and balance.h

**What happens:** `firmware/src/main.cpp` defines `KP_SPEED=5.0` and `KI_SPEED=0.13` locally, overriding the values in `firmware/include/balance.h` (`KP_SPEED=10.0`, `KI_SPEED=0.26`).
**Why it's wrong:** Two authoritative sources for PID tuning values create confusion about which is in effect.
**Do this instead:** Use only `balance.h` macros with `-D` overrides in `platformio.ini`; remove redefinitions from `main.cpp`.

---

## Error Handling

**Firmware:** Fall detection (|angle| > 22°) and 5-second motor-on timeout both call `setMotors(0)` and set `g_fallen = true`. The loop then prints "STOPPED". No recovery — requires power cycle or reset.

**Serial bridge:** `serial.SerialException` in the reader thread logs the error and exits the thread (node becomes effectively dead). COBS decode failures and checksum mismatches are logged at DEBUG level and the frame is silently dropped.

---

## Cross-Cutting Concerns

**Logging:** Firmware uses `Serial.println()`. ROS2 nodes use `self.get_logger()` with standard ROS2 log levels.

**Simulation parity:** `sim_bridge_node.py` mirrors all topic names, types, QoS, and frame IDs from `serial_bridge_node.py`. Any change to the real bridge must be reflected in the sim bridge.

**Frame IDs:** `imu_link`, `base_link`, `ultrasonic_link` are declared in `tumbller_description` URDF and must match the frame ID parameters in `serial_bridge_node.py`.
