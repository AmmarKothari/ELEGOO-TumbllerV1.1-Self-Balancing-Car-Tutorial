# Roadmap: Tumbller Indoor Mapping Robot Platform

**7 phases** | **24 requirements** | **Project mode: MVP**

## Overview

| # | Phase | Goal | Requirements | Hardware? |
|---|-------|------|--------------|-----------|
| 1 | Infrastructure & Environment | 1/1 | Complete    | 2026-06-08 |
| 2 | Firmware Restore & Protocol Extension | 1/1 | Complete    | 2026-06-07 |
| 3 | ROS2 Pipeline Code | 1/1 | Complete    | 2026-06-07 |
| 4 | Nav2 & EKF Config | Configure EKF fusion, Nav2 lifecycle stack, map save/load, and teleop — validated by bag replay | EKF-01, NAV2-01, SLAM-03, SLAM-04 | No |
| 5 | Balance Tuning & Bluetooth | Tune the robot to balance stably and bring up reliable 115200-baud Bluetooth telemetry and control | BALANCE-02, BALANCE-03, BT-01, BT-02, BT-03, BT-04 | Yes |
| 6 | SLAM Mapping | Build a live 2D occupancy map by teleoperating the physical robot | SLAM-01, SLAM-02 | Yes |
| 7 | Nav2 Navigation | Autonomously navigate to RViz goal poses with forward collision avoidance | NAV2-02, NAV2-03 | Yes |

---

### Phase 1: Infrastructure & Environment
**Goal:** Lock the development environment to Ubuntu 24.04 and provision every package the ROS2 stack depends on.
**Mode:** mvp
**Hardware required:** No
**Requirements:** INFRA-01, INFRA-02
**Success Criteria:**
1. `grep -ri "25.04\|Python 3.13"` across PROJECT.md, CLAUDE.md, Dockerfile, and docker-compose returns no environment references — all reconciled to Ubuntu 24.04 / Python 3.12.
2. The Docker image builds successfully from a clean state (`make docker-build`).
3. Inside the built image, `apt list --installed` shows Nav2, slam_toolbox, robot_localization, and twist_mux packages present.

---

### Phase 2: Firmware Restore & Protocol Extension
**Goal:** Restore the full COBS-speaking firmware and extend the protocol with a continuous-velocity command for Nav2.
**Mode:** mvp
**Hardware required:** No
**Requirements:** BALANCE-01, PROTO-01
**Success Criteria:**
1. `main.cpp` contains the full COBS protocol implementation (restored from `main.cpp.full`), and the `MOTOR_ON_MS` 5-second kill timer is removed from the source.
2. `pio run -e nano328old` compiles the firmware with zero errors.
3. A `CMD_VELOCITY` message (int16 linear + int16 angular) is defined in `protocol.h`/`protocol.cpp` and parsed in the RX state machine, replacing the bang-bang motion-mode path.

**Plans:** 1 plan
Plans:
- [x] 02-01-PLAN.md — Restore main.cpp from main.cpp.full and add CMD_VELOCITY protocol message

---

### Phase 3: ROS2 Pipeline Code
**Goal:** Make the serial bridge publish all eight ROS2 topics correctly end-to-end with odometry, IMU, timestamps, and the Kilted velocity chain wired right.
**Mode:** mvp
**Hardware required:** No
**Requirements:** ROS2-01, ROS2-02, ROS2-03, ROS2-04, PROTO-02, PROTO-03
**Success Criteria:**
1. Fed a synthetic or recorded COBS SENSOR_DATA stream, the bridge publishes all 8 topics (`ros2 topic list` shows them; `ros2 topic echo` confirms data on each).
2. `/tumbller/odom` has a populated `twist` field and high (slip-honest) covariances; `/tumbller/imu/data` is in SI units with non-zero covariance and is documented as balance pitch, not yaw.
3. All published message headers carry the firmware `timestamp_ms`, not laptop receive time (verifiable by replaying a stream with known timestamps).
4. The bridge subscribes to `geometry_msgs/TwistStamped` for cmd_vel, and a `nav2_velocity_smoother` with conservative accel/decel limits sits in the cmd_vel chain.

**Plans:** 1 plan
Plans:
- [x] 03-01-PLAN.md — ROS2 pipeline: timestamp rebase, odom twist, TwistStamped, CMD_VELOCITY, cmd_reset_odom, velocity smoother

---

### Phase 4: Nav2 & EKF Config
**Goal:** Configure EKF sensor fusion, the Nav2 lifecycle stack, map save/load, and teleop — all validated without the robot via bag replay and launch checks.
**Mode:** mvp
**Hardware required:** No
**Requirements:** EKF-01, NAV2-01, SLAM-03, SLAM-04
**Success Criteria:**
1. On rosbag replay of odometry + IMU, the `robot_localization` EKF (`two_d_mode: true`, fusing wheel odom + IMU `gz` yaw rate) publishes `odom → base_link` as the sole publisher of that edge.
2. The Nav2 lifecycle stack launches cleanly against a saved static map (all lifecycle nodes reach the active state, no launch errors).
3. `map_saver_cli` produces a valid `.pgm` + `.yaml` pair and `map_server` reloads it.
4. The `teleop_twist_keyboard` launch file starts with correct topic remapping onto the cmd_vel chain (`ros2 topic info` confirms the connection).

**Plans:** 1 plan
Plans:
- [ ] 04-01-PLAN.md — EKF config, bridge publish_tf params, Nav2 lifecycle launch, map save/load, teleop wiring, bag replay validation

---

### Phase 5: Balance Tuning & Bluetooth
**Goal:** Tune the physical robot to balance stably and establish reliable 115200-baud Bluetooth telemetry and command flow.
**Mode:** mvp
**Hardware required:** Yes
**Requirements:** BALANCE-02, BALANCE-03, BT-01, BT-02, BT-03, BT-04
**Success Criteria:**
1. The robot holds its position upright for at least 60 seconds without falling or visible oscillation, with the Kalman-filtered tilt angle tracking the true tilt accurately.
2. The HC-05 is configured at 115200 baud (confirmed via `AT+UART?` returning `+UART:115200,0,0`).
3. The laptop receives COBS-framed SENSOR_DATA at a sustained ~20 Hz over Bluetooth with no observable frame loss, and CMD_MOTION/CMD_VELOCITY commands drive the robot without visible lag.
4. After a forced Bluetooth disconnect, the serial bridge auto-reconnects and re-seeds the encoder odometry baseline (no phantom odometry jump on reconnect).

---

### Phase 6: SLAM Mapping
**Goal:** Produce a live 2D occupancy map by teleoperating the physical robot through an indoor space.
**Mode:** mvp
**Hardware required:** Yes
**Requirements:** SLAM-01, SLAM-02
**Success Criteria:**
1. A live 2D occupancy grid map appears and updates in RViz while the robot is teleoperated around a room.
2. The resulting map is coarse but sufficient to identify room boundaries and doorways (accepting the single-beam ultrasonic limitation).

---

### Phase 7: Nav2 Navigation
**Goal:** Autonomously navigate the robot to RViz goal poses with forward collision avoidance against the saved map.
**Mode:** mvp
**Hardware required:** Yes
**Requirements:** NAV2-02, NAV2-03
**Success Criteria:**
1. The robot navigates autonomously to a 2D goal pose clicked in RViz and arrives within a documented short-range drift budget.
2. Forward collision avoidance via `collision_monitor` (consuming HC-SR04 as `sensor_msgs/Range`) stops or slows the robot before contact with an obstacle in its path.
