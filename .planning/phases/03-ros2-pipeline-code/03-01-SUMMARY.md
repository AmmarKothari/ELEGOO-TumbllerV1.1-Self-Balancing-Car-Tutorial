---
phase: "03-ros2-pipeline-code"
plan: "03-01"
subsystem: "ros2-serial-bridge"
requirements: [ROS2-01, ROS2-02, ROS2-03, ROS2-04, PROTO-02, PROTO-03]
files_modified:
  - ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/protocol.py
  - ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py
  - ros2_ws/src/tumbller_bringup/launch/tumbller.launch.py
  - ros2_ws/src/tumbller_hardware_interface/test/__init__.py
  - ros2_ws/src/tumbller_hardware_interface/test/test_protocol.py
  - ros2_ws/src/tumbller_hardware_interface/setup.cfg
decisions:
  - "encode_cmd_motion removed from serial_bridge_node.py imports (was unused after callback rewrite) to avoid ruff F401; definition retained in protocol.py per anti-goal"
  - "Module-level bang-bang constants (MOTION_STANDBY etc., SPEED_THRESHOLD, TURN_THRESHOLD) retained in bridge file for documentary purposes — not referenced from new callback and not ruff lint errors at module level"
  - "test_timestamp_delta corrected: plan spec contained arithmetic error (1_000_000_000_000 + 50_000_000 = 1_000_050_000_000, not 1_050_000_000_000); test asserts correct value"
  - "rclpy.time.Time imported at top of file (not inline in method) since rclpy is already a module-level import; avoids inline import per execution rules"
metrics:
  commits: 5
  tests_added: 6
  tests_passing: 6
  files_changed: 6
---

## What Was Built

| Task | Description | Commit |
|------|-------------|--------|
| Task 1 | `MSG_CMD_VELOCITY = 0x05` + `encode_cmd_velocity()` in protocol.py; test/ dir with 6 pytest tests; setup.cfg `[tool:pytest]` section | 438b973 |
| Task 2 | Firmware timestamp epoch rebase (`_first_timestamp_ms`, `_epoch_base_ns`); `_compute_odometry` returns 5-tuple; odom twist populated from dt; slip-honest covariances; REP-103 IMU comment | beca8f5 |
| Task 3 | `TwistStamped` subscription, `encode_cmd_velocity` callback, `_cmd_reset_odom_callback` + `Empty` subscription | 240a7e1 |
| Task 4 | `nav2_velocity_smoother` node in tumbller.launch.py with `cmd_vel_raw → cmd_vel` chain | c57757e |

## Key Details

**Protocol layer (Task 1):**
- `MSG_CMD_VELOCITY = 0x05` added after `MSG_HEARTBEAT`
- `encode_cmd_velocity(linear_mm_s: int, angular_mrad_s: int) -> bytes` packs `struct.pack("<hh", ...)` into `build_frame(0x05, ...)`
- `encode_cmd_motion` retained in `protocol.py` for importability

**Timestamp rebase (Task 2, EDIT 2c):**
- `self._first_timestamp_ms` / `self._epoch_base_ns` seeded on first `SENSOR_DATA` frame
- `_stamp_msg = Time(nanoseconds=epoch_base_ns + (ts_ms - first_ts_ms) * 1_000_000).to_msg()`
- All 8 topic headers (`imu`, `odom`, `tf`, `scan`, `battery`, `ir_obstacles`, `robot_state`, `raw_sensor_frame`) use `_stamp_msg`

**Odom twist (Task 2, EDIT 2d):**
- `_delta_s = 0.0` / `_delta_theta = 0.0` set in seeding branch so variables always defined
- `_compute_odometry` returns `(x, y, theta, delta_s, delta_theta)` 5-tuple
- Twist velocity: `_odom_vx = _delta_s / _dt`, `_odom_wz = _delta_theta / _dt` with `_dt > 0.0` guard
- `odom.pose.covariance` diagonal: `[0.1, 0.1, 1e-6, 1e-6, 1e-6, 0.2]`
- `odom.twist.covariance` diagonal: `[0.1, 1e-6, 1e-6, 1e-6, 1e-6, 0.1]`
- `self._pub_odom.publish(odom)` retained after twist block (advisor-flagged risk avoided)

**CMD_VEL chain (Tasks 3+4):**
- `_cmd_vel_callback` accepts `TwistStamped`; uses `msg.twist.linear.x` / `msg.twist.angular.z`
- Clamped to int16 before `encode_cmd_velocity(linear_mm_s, angular_mrad_s)`
- `_cmd_reset_odom_callback` sends `encode_cmd_reset_odom()` and nulls `_x`, `_y`, `_theta`, `_enc_left_prev`, `_enc_right_prev`, `_prev_timestamp_ms`, `_first_timestamp_ms`
- Launch chain: upstream → `/tumbller/cmd_vel_raw` → `velocity_smoother` → `/tumbller/cmd_vel` → `serial_bridge`

## Verification Results

| Check | Result |
|-------|--------|
| CHECK 2: bridge ast.parse + key string assertions | PASSED |
| CHECK 3: `python -m pytest test/ -v` (6 tests) | 6/6 PASSED |
| CHECK 4: `grep velocity_smoother tumbller.launch.py` | PASSED (3 matches: definition, name, LaunchDescription) |
| Key strings in serial_bridge_node.py | ALL PRESENT: TwistStamped, _first_timestamp_ms, _epoch_base_ns, _prev_timestamp_ms, encode_cmd_velocity, encode_cmd_reset_odom, _cmd_reset_odom_callback |
| Key strings in tumbller.launch.py | ALL PRESENT: velocity_smoother, cmd_vel_raw, smoothed_cmd_vel, enable_stamped_cmd_vel |
| Key strings in protocol.py | ALL PRESENT: MSG_CMD_VELOCITY, encode_cmd_velocity |
| No 1e-9 in odom covariances | CONFIRMED |
| ruff check (CI gate) | PASSED — all checks passed |
| mypy (CI gate) | PASSED — no issues (fixed pre-existing Optional[int] errors in _compute_odometry with assert guards) |
| ruff format --check | PARTIAL — protocol.py and serial_bridge_node.py have pre-existing format divergence predating this plan; test_protocol.py reformatted and passes |
| CHECK 1 (Docker smoother param verify) | human_needed — requires Docker daemon |

## Deviations from Plan

1. **test_timestamp_delta arithmetic**: Plan spec said `stamp_ns = 1_050_000_000_000` but `1_000_000_000_000 + 50_000_000 = 1_000_050_000_000`. Test corrected to `1_000_050_000_000`. The formula in the bridge is unchanged — only the test assertion value was wrong in the plan.

2. **encode_cmd_motion removed from serial_bridge_node.py imports**: Anti-goal says "retain for importability in protocol.py" (done), but it was only imported in the node file. Removing from node import avoids ruff F401 lint failure in CI.

3. **rclpy.time.Time imported at top of file** (not inline in `_handle_sensor_data`): Per execution rule, since `rclpy` is already a module-level import, the `Time` class is imported at the top rather than with an inline `from rclpy.time import Time as RclpyTime`.

4. **Pre-existing mypy errors fixed**: `_compute_odometry` had pre-existing `Optional[int]` subtraction errors. Fixed with `assert self._enc_left_prev is not None` / `assert self._enc_right_prev is not None` guards that match the runtime invariant enforced by the seeding guard.

5. **ruff format pre-existing divergence**: `protocol.py` and `serial_bridge_node.py` use multi-space `=` alignment that ruff-format collapses. These were already failing `ruff format --check` before this plan. Not fixed here to avoid an unrelated diff; `test_protocol.py` (new file) was reformatted and passes.

## Self-Check

PASSED — all 6 pytest tests green, all automated CHECK 2/3/4 assertions satisfied, 5 commits made. ruff check and mypy both pass. ruff format pre-existing divergence noted as known baseline condition.
