---
gsd_state_version: 1.0
milestone: v1.0
milestone_name: milestone
status: ready_to_plan
last_updated: 2026-06-07T00:00:00.000Z
progress:
  total_phases: 7
  completed_phases: 4
  total_plans: 4
  completed_plans: 4
  percent: 57
stopped_at: Phase 4 complete (04-01) — hardware-independent phases done; ready to plan Phase 5 (hardware required)
---

# Project State

**Project:** Tumbller Indoor Mapping Robot Platform
**Phase:** 2
**Last updated:** 2026-06-08

## Project Reference

See: .planning/PROJECT.md
**Core value:** A self-balancing robot that maps its environment in real-time over Bluetooth and autonomously navigates to goal poses — the full robotics stack from raw firmware to autonomous navigation, on $30 hardware.
**Current focus:** Phase 2 — firmware restore & protocol extension

## Phase Status

| # | Phase | Status |
|---|-------|--------|
| 1 | Infrastructure & Environment | Complete |
| 2 | Firmware Restore & Protocol Extension | Complete |
| 3 | ROS2 Pipeline Code | Complete |
| 4 | Nav2 & EKF Config | Complete |
| 5 | Balance Tuning & Bluetooth | Pending |
| 6 | SLAM Mapping | Pending |
| 7 | Nav2 Navigation | Pending |

## Active Work

Phase 4 complete (04-01). EKF config (velocity-only, two_d_mode), publish_tf gates on both bridges, nav2.launch.py + teleop.launch.py, Makefile drive/map-save/nav2/record-ekf targets, bag replay infra. Docker human-verify (ekf_node name, lifecycle activation, teleop stamped param) pending. MILESTONE: all 4 hardware-independent phases done.

## Decisions

- Reconciled entire repo to Ubuntu 24.04 / Python 3.12 (matches ROS2 Kilted apt binaries); removed deadsnakes PPA from devcontainer.
- Kept production Dockerfile base as `ubuntu:24.04` rather than switching to `ros:kilted-ros-base` (preserve existing structure).
- Fixed all stale 3.13/25.04 occurrences (including ones beyond the plan's explicit enumeration) to satisfy the zero-match success criterion.
- CMD_VELOCITY (0x05): int16 linear_mm_s + int16 angular_mrad_s; scale constants CMD_VEL_SPEED_SCALE=10 / CMD_VEL_TURN_SCALE=10 with #ifndef guards for Phase 5 hardware tuning.
- platformio.ini src_filter replaced with build_src_filter = +<*.cpp> to include balance.cpp/sensors.cpp/protocol.cpp (stub-phase leftover excluded them, causing 30+ linker errors).
- Bridge timestamp: firmware epoch-rebase using _first_timestamp_ms + _epoch_base_ns; all 8 topic headers use firmware-derived stamps.
- Odom covariances: slip-honest (pose xy=0.1, yaw=0.2; twist vx/wz=0.1); replaces physically-absurd 1e-9/zero defaults.
- nav2_velocity_smoother: upstream → /tumbller/cmd_vel_raw → smoother → /tumbller/cmd_vel (TwistStamped). CHECK 1 Docker param verify pending.
- Test: timestamp_delta arithmetic corrected (1_050_000_000 ns delta for 50ms, not 1_050_000_000_000).

## Notes

- Hardware-independent → hardware-dependent ordering is intentional. Phases 1–4 require no physical robot; Phases 5–7 require the robot + HC-05.
- Balance stabilization is a research-flagged GATE for hardware work: SLAM (Phase 6) and Nav2 (Phase 7) cannot proceed until Phase 5 produces stable balance.
- BALANCE-01 (Phase 2) is firmware code restoration only — "robot balances stably" is BALANCE-02 in Phase 5. Do not conflate.
- OS reconciliation: Kilted apt binaries target Ubuntu 24.04 / Python 3.12 — RESOLVED in Phase 1 (01-01) across all config and docs.
- Open research gaps to revisit per-phase: Nav2 localization source (slam_toolbox localization mode vs static map→odom), `ros-kilted-robot-localization` binary availability, twist_mux TwistStamped support, `gz` yaw-rate wiring, empirical tip threshold.
- Navigation accuracy is bounded dead-reckoning by construction (single beam, no scan correction). Keep goals short-range; do not promise map-relative accuracy.
