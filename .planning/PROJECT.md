# Tumbller — Indoor Mapping Robot Platform

## What This Is

ELEGOO Tumbller V1.1 transformed from a toy self-balancing car into a hands-on ROS2 robotics learning platform. The robot streams sensor data wirelessly over Bluetooth to a laptop running ROS2 Kilted, which generates a live 2D floor plan in RViz via slam_toolbox, and ultimately supports autonomous navigation with Nav2. Built as a learning platform for embedded systems, ROS2, SLAM, and autonomous navigation.

## Core Value

A self-balancing robot that maps its environment in real-time over Bluetooth and can autonomously navigate to goal poses — the full robotics stack from raw firmware to autonomous navigation, on $30 hardware.

## Requirements

### Validated

- ✓ PlatformIO firmware project targeting ATmega328P (old bootloader) — existing
- ✓ COBS-framed binary protocol (SENSOR_DATA/CMD_MOTION/HEARTBEAT) — existing
- ✓ MsTimer2 5ms balance ISR with PID control — existing
- ✓ ROS2 Kilted workspace with 6 packages (tumbller_msgs, hardware_interface, description, bringup, slam, data_collection) — existing
- ✓ Serial bridge node that parses COBS frames and publishes ROS2 topics — existing
- ✓ slam_toolbox config tuned for single-beam ultrasonic — existing
- ✓ URDF model with base_link, wheels, imu_link, ultrasonic_link — existing
- ✓ CI pipeline (lint + colcon build) — existing
- ✓ Docker / devcontainer build — existing
- ✓ **INFRA-01**: Dev environment locked to Ubuntu 24.04 / Python 3.12 — all references reconciled (Validated in Phase 1: Infrastructure & Environment)
- ✓ **INFRA-02**: Docker image and devcontainer provisioned with Nav2, slam_toolbox, robot_localization, twist_mux packages (Validated in Phase 1: Infrastructure & Environment)

### Active

- [ ] **BALANCE-01**: Robot balances stably — PID tuned to hold position without falling or oscillating
- [ ] **BALANCE-02**: Kalman-filtered IMU produces accurate tilt angle for balance control
- [ ] **BT-01**: HC-05 configured at 115200 baud via AT mode
- [ ] **BT-02**: Laptop receives COBS-framed sensor data reliably at 20 Hz over Bluetooth
- [ ] **BT-03**: CMD_MOTION commands flow from ROS2 to robot over BT without lag
- [ ] **ROS2-01**: Serial bridge node parses frames and publishes all 8 topics correctly end-to-end
- [ ] **ROS2-02**: Odometry is accurate enough for slam_toolbox to produce a usable map
- [ ] **ROS2-03**: IMU data is properly converted (raw MPU6050 counts → SI units) and covariance set
- [ ] **SLAM-01**: Live 2D occupancy grid map appears in RViz while robot is driven around
- [ ] **SLAM-02**: Map quality is sufficient to identify room boundaries and doorways
- [ ] **TELEOP-01**: Keyboard teleop drives the robot while the map builds live
- [ ] **TELEOP-02**: Robot responds to cmd_vel with appropriate motion (forward/backward/turn)
- [ ] **MAP-01**: Built map can be saved to disk and reloaded for navigation
- [ ] **NAV2-01**: Nav2 stack launches against a saved map
- [ ] **NAV2-02**: Robot navigates autonomously to a 2D goal pose in RViz
- [ ] **NAV2-03**: Robot avoids obstacles during autonomous navigation

### Out of Scope

- Adding new hardware sensors — fixed sensor set (MPU6050, HC-SR04, 2 encoders, IR obstacles)
- Foxglove Studio visualization — using RViz2 for live map
- Multi-robot / fleet — single robot only
- Cloud or web interface — local laptop only
- SLAM loop closure — single-beam ultrasonic cannot close loops; known limitation

## Context

**Hardware platform:** ATmega328P at 16 MHz, HC-05 BT module (HC-06 compatible), MPU6050 IMU, HC-SR04 ultrasonic (single beam, 0°), 2× wheel encoders (20 CPR), dual IR obstacle sensors.

**Current state:** Firmware is flashed and robot attempts to balance but is unstable. Balance behavior not yet described in detail — needs characterization before PID tuning. BT has not been configured (HC-05 still at default 9600 baud; needs AT mode to switch to 115200).

**Known limitations:** Single-beam ultrasonic severely limits SLAM quality — slam_toolbox configured with `use_scan_matching: false` and `do_loop_closing: false`. Map quality depends heavily on encoder odometry accuracy. Wheel diameter 65mm, wheelbase 112mm, 20 CPR — odometry degrades with wheel slip on the self-balancing platform.

**ROS2 environment:** Kilted Kaiju on Ubuntu 24.04, Python 3.12, colcon build.

**Existing uncommitted work:** Several modified files across firmware and ROS2 (main.cpp, sensors.cpp, sim_bridge_node.py, Dockerfile, docker-compose.yml, Makefile, platformio.ini) indicate active in-progress development.

## Constraints

- **Hardware**: ATmega328P — no Nav2 on robot; all planning/SLAM/Nav2 runs on laptop
- **Platform**: ROS2 Kilted (Ubuntu 24.04) — no backporting or distro changes
- **Sensors**: No new hardware in v1 — squeeze maximum from MPU6050, HC-SR04, encoders
- **Protocol**: 115200 baud UART — 20 Hz sensor data budget is tight over BT
- **Balance**: Self-balancing constraint limits max speed and wheel slip behavior

## Key Decisions

| Decision | Rationale | Outcome |
|----------|-----------|---------|
| COBS binary protocol instead of text | Efficient framing, XOR checksum, easily extensible — existing implementation | — Pending |
| slam_toolbox over cartographer | Better single-beam support, ROS2-native, less config | — Pending |
| Nav2 on laptop, not robot | ATmega328P has no memory/compute for Nav2 | ✓ Good |
| BT over USB | Wireless enables free driving for mapping | — Pending |
| RViz2 over Foxglove | User preference; Nav2 visualization is better in RViz2 | — Pending |
| angle_zero = 0.0 | Mechanical zero offset not yet measured — needs empirical tuning | — Pending |

---

## Evolution

This document evolves at phase transitions and milestone boundaries.

**After each phase transition** (via `/gsd-transition`):
1. Requirements invalidated? → Move to Out of Scope with reason
2. Requirements validated? → Move to Validated with phase reference
3. New requirements emerged? → Add to Active
4. Decisions to log? → Add to Key Decisions
5. "What This Is" still accurate? → Update if drifted

**After each milestone** (via `/gsd-complete-milestone`):
1. Full review of all sections
2. Core Value check — still the right priority?
3. Audit Out of Scope — reasons still valid?
4. Update Context with current state

---
*Last updated: 2026-06-08 — Phase 1 complete: dev environment locked to Ubuntu 24.04 / Python 3.12, Nav2 packages provisioned*
