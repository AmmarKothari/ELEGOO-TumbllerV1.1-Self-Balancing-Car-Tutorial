---
plan_id: "04-01"
phase: "04-nav2-ekf-config"
status: complete_pending_human_verify
completed_by: claude-sonnet-4-6
date: 2026-06-08
---

# Phase 4 Execution Summary — Nav2 & EKF Config

## What Was Built

### Task 1 — EKF config, nav2_params, bridge publish_tf gates

**New files:**
- `ros2_ws/src/tumbller_bringup/config/ekf.yaml` — robot_localization EKF config with:
  - `two_d_mode: true`, `publish_tf: true`, frequency 20 Hz
  - `odom0: /tumbller/odom` — velocity-only fusion: vx (pos 6) + vyaw (pos 11) only
  - `imu0: /tumbller/imu/data` — angular_velocity.z (pos 11) only
  - Absolute pose positions (0-5) all false — avoids double-integration artifacts
  - 15×15 process noise and initial estimate covariance matrices from official template
- `ros2_ws/src/tumbller_bringup/config/nav2_params.yaml` — minimal Nav2 params:
  - RPP controller (`nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController`)
  - NavFn planner (`nav2_navfn_planner/NavfnPlanner`)
  - `lifecycle_manager_navigation.node_names`: map_server, planner_server, controller_server, behavior_server, bt_navigator

**Modified files:**
- `serial_bridge_node.py` — `publish_tf` parameter (default True) gating `sendTransform`
- `sim_bridge_node.py` — same `publish_tf` parameter gating `_publish_tf()` sendTransform
- `tumbller_bringup/setup.py` — added `config/*.yaml` glob to `data_files`

### Task 2 — nav2.launch.py and teleop.launch.py

- `ros2_ws/src/tumbller_bringup/launch/nav2.launch.py`:
  - EKF node (`executable='ekf_node'`, `name='ekf_filter_node'`) with ekf.yaml params
  - `map_server` with `yaml_filename` from `map:=` launch arg
  - Identity `map→odom` static TF (required for Nav2 costmap activation without AMCL)
  - `planner_server`, `controller_server`, `behavior_server`, `bt_navigator`
  - `lifecycle_manager_navigation` managing all 5 Nav2 lifecycle nodes
  - `use_sim_time` launch arg for bag replay support
- `ros2_ws/src/tumbller_bringup/launch/teleop.launch.py`:
  - `teleop_twist_keyboard` remapped to `/tumbller/cmd_vel_raw` with `stamped:=true`

### Task 3 + 4 — Makefile + docker-compose

- `drive` target: fixed to remap to `/tumbller/cmd_vel_raw` with `-p stamped:=true`
- `docker-compose.yml` drive service: same fix
- Added `MAP_PATH ?= /tmp/tumbller_map` and `EKF_BAG ?= ~/tumbller_bags/ekf_test` variables
- Added `map-save` target: `map_saver_cli -f $(MAP_PATH)` → produces .pgm + .yaml
- Added `nav2` target: `ros2 launch tumbller_bringup nav2.launch.py map:=$(MAP_PATH).yaml`
- Added `record-ekf` target: records only `/tumbller/odom` + `/tumbller/imu/data` (no /tf)
- Added `replay-ekf` target: `--clock --topics` filter + printed EKF startup instructions
- Updated `.PHONY` and `help` target

## Automated Checks Passed

All checks passed without Docker:
- `serial_bridge_node.py` and `sim_bridge_node.py`: `ast.parse()` OK
- `publish_tf` appears 3× in serial_bridge (declare, assign, guard), 5× in sim_bridge
- `two_d_mode` in ekf.yaml: ✓
- `RegulatedPurePursuitController` in nav2_params.yaml: ✓
- `config/*.yaml` in setup.py data_files: ✓
- `nav2.launch.py` and `teleop.launch.py`: `ast.parse()` OK
- `static_transform_publisher` in nav2.launch.py: ✓
- `lifecycle_manager` in nav2.launch.py (7 occurrences): ✓
- `cmd_vel_raw` in teleop.launch.py: ✓
- `cmd_vel_raw` + `stamped` in Makefile drive target: ✓
- `cmd_vel_raw` + `stamped` in docker-compose drive service: ✓
- `map-save`, `nav2`, `record-ekf`, `replay-ekf` in Makefile: ✓
- `--clock` and `--topics` in Makefile replay-ekf target: ✓

## Human-Verify Required (Task 5)

These checks require the Docker container and cannot be validated without it:

### CHECK 1 (BLOCKING if wrong) — EKF executable name
```bash
ros2 pkg executables robot_localization
```
`nav2.launch.py` uses `executable='ekf_node'`. If Kilted uses `ekf_filter_node` instead,
update `nav2.launch.py` line with `executable='ekf_filter_node'`.

### CHECK 2 — EKF node starts cleanly
```bash
ros2 run robot_localization <exe> --ros-args --params-file /ros2_ws/src/tumbller_bringup/config/ekf.yaml
```
Expected: no ERROR-level messages; subscribes to odom and imu topics.

### CHECK 3 (EXPECTED TO FAIL — see note below) — Nav2 lifecycle activation
```bash
ros2 launch tumbller_bringup nav2.launch.py map:=/tmp/dummy_map.yaml &
sleep 8
ros2 lifecycle list /map_server /planner_server /controller_server /behavior_server /bt_navigator
```
**Expected failure:** `planner_server` and `controller_server` may NOT reach `active`
because `nav2_params.yaml` has no `local_costmap` / `global_costmap` blocks.
This is the #1 expected failure for Phase 4 Docker testing.

**Remedy (if needed):** Add minimal costmap blocks to `nav2_params.yaml` — static_map plugin
for global, voxel_layer or static for local. Do NOT add inflation or tuning parameters
(Phase 6/7 scope). Only add the minimum needed for activation. Example:

```yaml
local_costmap:
  local_costmap:
    ros__parameters:
      update_frequency: 5.0
      publish_frequency: 2.0
      global_frame: odom
      robot_base_frame: base_link
      rolling_window: true
      width: 3
      height: 3
      resolution: 0.05
      use_sim_time: false

global_costmap:
  global_costmap:
    ros__parameters:
      update_frequency: 1.0
      publish_frequency: 1.0
      global_frame: map
      robot_base_frame: base_link
      resolution: 0.05
      use_sim_time: false
```

### CHECK 4 (BLOCKING if wrong) — Teleop stamped param name
```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --help 2>&1 | grep -i stamp
```
`teleop.launch.py` and Makefile use `-p stamped:=true`. If the actual param name differs,
update `teleop.launch.py` parameters and Makefile drive target.

### CHECK 5 — map_saver_cli output
```bash
ros2 run nav2_map_server map_saver_cli -f /tmp/test_phase4_map
ls -la /tmp/test_phase4_map.*
```
Expected: both `.pgm` and `.yaml` produced.

## Key Design Decisions Preserved

- NO AMCL in nav2.launch.py (single-beam HC-SR04 fails minimum beam requirement)
- NO sim_bridge Twist/TwistStamped subscription fix (pre-existing, out of scope)
- NO costmap tuning parameters (Phase 6/7)
- NO slam_toolbox localization mode (requires .posegraph from live run, Phase 6)
- Identity map→odom TF is temporary — Phase 6 replaces with slam_toolbox localization
- `publish_tf` default True in both bridge nodes — backwards compatible with existing launch files

## Commits Made

1. `3298bcd` — Add EKF config, nav2_params, bridge publish_tf gates (EKF-01)
2. `5098907` — Add nav2.launch.py and teleop.launch.py (NAV2-01, SLAM-04)
3. `d6ebeda` — Makefile/docker-compose: fix drive target, add map-save/nav2/record-ekf targets
