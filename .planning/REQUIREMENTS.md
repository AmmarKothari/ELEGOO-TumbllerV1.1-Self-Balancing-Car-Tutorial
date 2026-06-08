# Requirements: Tumbller Indoor Mapping Robot Platform

**Defined:** 2026-06-07
**Core Value:** A self-balancing robot that maps its environment in real-time over Bluetooth and can autonomously navigate to goal poses — the full robotics stack from raw firmware to autonomous navigation, on $30 hardware.

## Ordering Intent

Requirements are grouped by hardware dependency so work can proceed without the robot:

| Group | Needs hardware? | Notes |
|---|---|---|
| Infrastructure | No | Env fixes, Docker |
| Firmware code | No (to write) | Flash + verify needs robot |
| ROS2 pipeline code | No | Write and unit-test without robot |
| Nav2 / EKF config | No | Package + config, test with bag replay |
| Balance & BT | **Yes** | PID tuning, HC-05 AT mode, BT pairing |
| SLAM testing | **Yes** | Must drive robot to build map |
| Nav2 testing | **Yes** | Full stack running on robot |

---

## v1 Requirements

### 1. Infrastructure _(no hardware required)_

- [x] **INFRA-01**: Project environment locked to Ubuntu 24.04 — reconcile PROJECT.md/CLAUDE.md/Docker references to 25.04
- [x] **INFRA-02**: Docker image and devcontainer updated to Ubuntu 24.04 with Nav2, slam_toolbox, robot_localization, and twist_mux packages

### 2. Firmware Code _(write without hardware; flash + verify needs robot)_

- [ ] **BALANCE-01**: Full COBS firmware restored (main.cpp.full → main.cpp) and MOTOR_ON_MS 5-second kill timer removed
- [ ] **PROTO-01**: `CMD_VELOCITY` protocol message added (int16 linear + angular velocities) replacing bang-bang motion modes for Nav2 continuous-velocity control

### 3. ROS2 Pipeline Code _(no hardware required)_

- [ ] **ROS2-01**: Serial bridge parses COBS frames and publishes all 8 ROS2 topics correctly end-to-end
- [ ] **ROS2-02**: Odometry `twist` is populated with velocity and covariances set high to reflect wheel slip
- [ ] **ROS2-03**: IMU data published in SI units with non-zero covariance; orientation documented as balance pitch (not yaw)
- [ ] **ROS2-04**: All published messages use `timestamp_ms` from firmware header, not laptop receive time
- [ ] **PROTO-02**: Serial bridge `cmd_vel` subscription updated to `geometry_msgs/TwistStamped` (Nav2 Kilted default)
- [ ] **PROTO-03**: `nav2_velocity_smoother` applied in the cmd_vel chain with conservative accel/decel limits to prevent tipping

### 4. Nav2 & EKF Config _(no hardware required — test with rosbag replay)_

- [ ] **EKF-01**: `robot_localization` EKF configured to fuse wheel odometry + IMU `gz` yaw rate with `two_d_mode: true`; EKF becomes sole `odom → base_link` publisher
- [ ] **NAV2-01**: Nav2 lifecycle stack configured and launches cleanly against a saved map (initial validation with static map)
- [ ] **SLAM-03**: Map save/load pipeline configured (map_saver_cli, map_server .pgm/.yaml format)
- [ ] **SLAM-04**: Keyboard teleop configured (`teleop_twist_keyboard` launch file, correct topic remapping)

### 5. Balance & Bluetooth _(requires hardware: robot + HC-05)_

- [ ] **BALANCE-02**: Robot balances stably — PID tuned to hold position without falling or oscillating
- [ ] **BALANCE-03**: Kalman-filtered tilt angle is accurate and drives reliable balance control
- [ ] **BT-01**: HC-05 configured at 115200 baud via AT mode
- [ ] **BT-02**: Laptop receives COBS-framed SENSOR_DATA at 20 Hz over Bluetooth without frame loss
- [ ] **BT-03**: CMD_MOTION commands flow from ROS2 to robot over Bluetooth without visible lag
- [ ] **BT-04**: Serial bridge auto-reconnects and re-seeds encoder odometry baseline after BT disconnect

### 6. SLAM Testing _(requires hardware: drive robot with full ROS2 stack)_

- [ ] **SLAM-01**: Live 2D occupancy grid map appears in RViz while robot is teleoperated
- [ ] **SLAM-02**: Map quality is sufficient to identify room boundaries and doorways (coarse — single-beam limitation)

### 7. Nav2 Testing _(requires hardware: full stack running on robot)_

- [ ] **NAV2-02**: Robot navigates autonomously to a 2D goal pose clicked in RViz
- [ ] **NAV2-03**: Forward collision avoidance via `collision_monitor` consuming HC-SR04 as `sensor_msgs/Range`

---

## v2 Requirements

### Teleop Arbitration

- **MUXR-01**: `twist_mux` for teleop/Nav2 priority arbitration with topic locking
- **MUXR-02**: Zero-twist e-stop lock on `twist_mux` (motor-kill is not safe on a balancing robot)

### PID Live Tuning

- **TUNE-01**: `CMD_SET_PID` protocol message to tune balance/speed/turn gains without reflashing
- **TUNE-02**: ROS2 parameter server interface for live gain adjustment via `ros2 param set`

### Diagnostics

- **DIAG-01**: Battery voltage / robot state dashboard (heartbeat + battery already on wire)
- **DIAG-02**: Balance angle telemetry plot in RViz (std_msgs/Float32 already published)

---

## Out of Scope

| Feature | Reason |
|---------|--------|
| AMCL localization | Non-viable — sensor model requires `max_beams ≥ 2`; single-beam HC-SR04 fails the filter |
| Scan matching / loop closure | Single ultrasonic beam provides insufficient geometry; slam_toolbox config already disables both |
| Motor-kill e-stop | Topples the robot — e-stop must be zero-twist to hold balance |
| ros2_control / diff_drive_controller | Motor control is on the ATmega; custom serial bridge is the correct architecture |
| DWB / MPPI controllers | MPPI has documented wobble on diff-drive; RPP is the right fit |
| Adding new hardware sensors | Fixed sensor set in v1 (MPU6050, HC-SR04, 2× encoders, IR) |
| Foxglove visualization | User prefers RViz2; Nav2 goal-setting integrates better in RViz2 |
| Multi-robot / cloud / web interface | Out of scope for personal learning platform |

---

## Traceability

| Requirement | Phase | Status |
|-------------|-------|--------|
| INFRA-01 | Phase 1 | Complete |
| INFRA-02 | Phase 1 | Complete |
| BALANCE-01 | Phase 2 | Pending |
| PROTO-01 | Phase 2 | Pending |
| ROS2-01 | Phase 3 | Pending |
| ROS2-02 | Phase 3 | Pending |
| ROS2-03 | Phase 3 | Pending |
| ROS2-04 | Phase 3 | Pending |
| PROTO-02 | Phase 3 | Pending |
| PROTO-03 | Phase 3 | Pending |
| EKF-01 | Phase 4 | Pending |
| NAV2-01 | Phase 4 | Pending |
| SLAM-03 | Phase 4 | Pending |
| SLAM-04 | Phase 4 | Pending |
| BALANCE-02 | Phase 5 | Pending |
| BALANCE-03 | Phase 5 | Pending |
| BT-01 | Phase 5 | Pending |
| BT-02 | Phase 5 | Pending |
| BT-03 | Phase 5 | Pending |
| BT-04 | Phase 5 | Pending |
| SLAM-01 | Phase 6 | Pending |
| SLAM-02 | Phase 6 | Pending |
| NAV2-02 | Phase 7 | Pending |
| NAV2-03 | Phase 7 | Pending |

**Coverage:**
- v1 requirements: 24 total
- Mapped to phases: 24 ✓
- Unmapped: 0 ✓

---
*Requirements defined: 2026-06-07*
*Last updated: 2026-06-07 — phase assignments populated during roadmap creation*
