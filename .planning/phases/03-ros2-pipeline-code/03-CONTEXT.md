# Phase 3: ROS2 Pipeline Code — Context
**Gathered:** 2026-06-07
**Status:** Ready for planning
**Mode:** Auto-generated

<domain>
## Phase Boundary and Goal

Bridge parses COBS frames and publishes all 8 topics with honest odometry, SI IMU, firmware timestamps, and the Kilted cmd_vel/velocity-smoother chain wired correctly.

**Requirements in scope:** ROS2-01, ROS2-02, ROS2-03, ROS2-04, PROTO-02, PROTO-03

**What is IN scope:**
- `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py` — timestamp source, odom twist population, odom covariance, cmd_vel message type change, CMD_VELOCITY sender, cmd_reset_odom subscription
- `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/protocol.py` — add `MSG_CMD_VELOCITY = 0x05` and `encode_cmd_velocity()` (required for PROTO-02; omitting it from the plan would break the cmd_vel rewrite)
- `ros2_ws/src/tumbller_bringup/launch/tumbller.launch.py` — add `nav2_velocity_smoother` node to the cmd_vel chain
- `ros2_ws/src/tumbller_msgs/msg/` — verify no new message types needed for PROTO-03 (`std_msgs/Empty` is sufficient for cmd_reset_odom)

**What is OUT of scope:**
- EKF configuration or robot_localization setup (Phase 4)
- Nav2 lifecycle stack or costmaps (Phase 4)
- PID tuning or any firmware changes (Phase 5)
- Physical hardware bring-up or Bluetooth (Phase 5)
- SLAM mapping runs (Phase 6)
</domain>

<decisions>
## Decisions

### Locked

**Firmware timestamp usage (ROS2-04):**
All published message headers must derive from `sd.timestamp_ms` (firmware uptime, uint32 ms), not `self.get_clock().now()`. The firmware timestamp is ms-since-boot, not epoch. The bridge must capture a base epoch at the first SENSOR_DATA frame: `epoch_base = ros_wall_time - timedelta(ms=first_timestamp_ms)`. Subsequent stamps = `epoch_base + timedelta(ms=timestamp_ms)`. This keeps header stamps in wall-clock domain so TF lookups are valid for SLAM/EKF in Phase 4. Using laptop receive time (current code) causes headers to drift from TF tree. Using raw `timestamp_ms` naively would place headers in 1970.

**cmd_vel message type (ROS2-03):**
The bridge must subscribe to `geometry_msgs/TwistStamped` (Kilted default), not `geometry_msgs/Twist` (Humble/Foxy default). Current code uses `Twist` at line 22 (import) and line 182 (subscription). The callback signature at line 486 must accept `TwistStamped` and use `msg.twist.linear.x` / `msg.twist.angular.z`.

**nav2_velocity_smoother in cmd_vel chain (ROS2-03):**
A `nav2_velocity_smoother` node must be added to `tumbller.launch.py` with conservative accel/decel limits appropriate for a self-balancing robot. The smoother sits between upstream cmd_vel publishers and the bridge's cmd_vel subscription. The launch file currently has no smoother node.

**CMD_VELOCITY encoding — Phase 2 locked contract (PROTO-02):**
The Python bridge must match the firmware Phase 2 protocol exactly (02-CONTEXT, locked section): MSG_CMD_VELOCITY = 0x05, payload = int16 linear_mm_s + int16 angular_mrad_s (4 bytes, little-endian). Conversion in the bridge: `linear_mm_s = int(msg.twist.linear.x * 1000)`, `angular_mrad_s = int(msg.twist.angular.z * 1000)`. Both must be clamped to int16 range (-32768..32767). The `protocol.py` file must gain `MSG_CMD_VELOCITY` constant and `encode_cmd_velocity(linear_mm_s, angular_mrad_s)` function. The current `encode_cmd_motion` bang-bang path in `_cmd_vel_callback` must be replaced with this continuous-velocity path.

**cmd_reset_odom subscription (PROTO-03):**
The bridge must subscribe to `/tumbller/cmd_reset_odom` with `std_msgs/Empty` (no new custom message needed) and call `encode_cmd_reset_odom()` to send MSG_CMD_RESET_ODOM (0x03) over serial. The `encode_cmd_reset_odom()` function already exists in `protocol.py` at line 252 but is currently unused.

**Odom twist field (ROS2-02):**
`odom.twist.twist.linear.x` and `odom.twist.twist.angular.z` must be populated from the encoder deltas each frame. This requires storing the previous firmware timestamp alongside the previous encoder counts and computing `dt = (timestamp_ms - prev_timestamp_ms) / 1000.0`. The odom twist is thus naturally tied to the firmware timestamp — both changes belong in the same handler edit.

**Odom covariance values (ROS2-02):**
Current pose covariance diagonal values of 1e-9 for z, roll, pitch and 0.001 for x, y are overconfident for a self-balancing robot with 20-CPR encoders subject to slip and tilt. The slip-honest values must be raised. Minimum: `pose_xx = 0.05`, `pose_yy = 0.05`, `pose_yaw = 0.02`. Twist covariance must also be non-zero (not the default all-zeros). Specific values are at implementer discretion within "slip-honest" framing.

**Physical constants (Confident — already correct, do not change):**
- `_meters_per_count = (math.pi * 0.065) / 20` — correct at line 119
- `_wheelbase_m = 0.112` — correct at line 118
- Encoder seeding guard (`_enc_left_prev = None`) — already implemented at lines 128-134, 265-275
- Midpoint integration in `_compute_odometry` — already correct at lines 456-480

**IMU SI conversion (Confident — already correct, do not change):**
Angular velocity conversion `gx / 131.0 * math.pi / 180.0` (lines 296-298) and linear acceleration conversion `ax / 16384.0 * G` (lines 305-307) are already correct. IMU covariances are already non-zero (lines 299-312). These should not be regressed.

### Claude's Discretion

**IMU tilt axis documentation:**
The bridge comments that orientation represents "pitch from vertical" and places non-trivial covariance on orientation X (index 0). Per REP-103, X-rotation is roll, not pitch. The correct axis depends on how the MPU6050 is mounted in the robot (which physical axis the Kalman angle represents). The planner should document this with a comment but need not change the covariance values — the mount orientation is only verifiable on hardware (Phase 5).

**Velocity smoother parameters:**
Exact accel/decel limits for `nav2_velocity_smoother` are at implementer discretion. Suggested starting values: `max_velocity: [0.15, 0.0, 0.5]`, `min_velocity: [-0.15, 0.0, -0.5]`, `max_accel: [0.5, 0.0, 1.0]`, `max_decel: [-0.5, 0.0, -1.0]`. These are conservative relative to typical Nav2 defaults.

**int16 clamping strategy:**
Whether to clamp silently or log a warning when cmd_vel values exceed int16 representation is at implementer discretion.

### Deferred

- EKF robot_localization configuration (Phase 4)
- teleop_twist_keyboard launch remapping (Phase 4)
- Actual Bluetooth/serial testing against firmware (Phase 5)
</decisions>

<code_context>
## Key Existing File State and What Needs Changing

### `serial_bridge_node.py` — primary target
File: `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py`

**Already correct — do not change:**
- `_meters_per_count` calculation (line 119)
- `_wheelbase_m` (line 118)
- Encoder seeding guard with `_enc_left_prev = None` (lines 128-134, 265-275)
- `_compute_odometry` midpoint integration (lines 456-480)
- IMU SI unit conversions (lines 296-307)
- IMU covariances already non-zero (lines 299-312)
- All 8 publisher declarations (lines 149-171)
- TF broadcaster for odom → base_link (line 177)
- Reader thread and COBS byte accumulation (lines 202-225)

**Must change — timestamp source:**
Line 260: `now = self.get_clock().now().to_msg()` is used for ALL 8 topic headers. Must be replaced with firmware-derived timestamp. Requires: (a) new instance variables `_first_timestamp_ms: Optional[int] = None` and `_epoch_base_sec: float`; (b) on first frame, store `self._first_timestamp_ms = sd.timestamp_ms` and `self._epoch_base_sec = time.time()`; (c) each frame: compute stamp from `epoch_base + (sd.timestamp_ms - first_timestamp_ms) / 1000.0`.

**Must change — odom twist field:**
Lines 340-341: `# Twist (linear.x and angular.z) left as zero — not tracked here` followed by `self._pub_odom.publish(odom)`. Must populate `odom.twist.twist.linear.x` and `odom.twist.twist.angular.z`. Requires storing `_prev_timestamp_ms` alongside encoder prevs and computing dt per frame.

**Must change — odom covariance:**
Lines 331-338: pose covariance has 1e-9 on z/roll/pitch (overconfident) and 0.001 on x/y. Raise to slip-honest values. Twist covariance must also be filled (currently all-zero defaults).

**Must change — cmd_vel subscription type:**
Lines 18-22: imports `Twist` from `geometry_msgs.msg`. Must change import to `TwistStamped`.
Line 182: `create_subscription(Twist, ...)` → `create_subscription(TwistStamped, ...)`.
Line 486: callback signature `def _cmd_vel_callback(self, msg: Twist)` → `TwistStamped`, all `msg.linear.x` → `msg.twist.linear.x`, `msg.angular.z` → `msg.twist.angular.z`.

**Must change — cmd_vel callback behavior:**
Lines 486-511: current callback sends `encode_cmd_motion(motion, func)` (bang-bang). Must be rewritten to call `encode_cmd_velocity(linear_mm_s, angular_mrad_s)` from protocol.py after conversion.

**Net-new — cmd_reset_odom subscription:**
No subscription to `/tumbller/cmd_reset_odom` exists anywhere in the node. Must add `create_subscription(Empty, "/tumbller/cmd_reset_odom", self._cmd_reset_odom_callback, _RELIABLE_5)` and a callback that calls `encode_cmd_reset_odom()` and writes to serial under lock.

### `protocol.py` — secondary target
File: `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/protocol.py`

**Already present and correct:**
- `MSG_CMD_RESET_ODOM = 0x03` (line 19)
- `encode_cmd_reset_odom()` (line 252)
- `encode_cmd_motion()` (line 246) — keep for potential legacy use

**Net-new additions needed for PROTO-02:**
- `MSG_CMD_VELOCITY = 0x05` constant (after `MSG_HEARTBEAT = 0x04`)
- `encode_cmd_velocity(linear_mm_s: int, angular_mrad_s: int) -> bytes` — packs two int16 LE, calls `build_frame(MSG_CMD_VELOCITY, payload)`

### `tumbller.launch.py` — add velocity smoother
File: `ros2_ws/src/tumbller_bringup/launch/tumbller.launch.py`

Currently launches: `robot_state_publisher`, `serial_bridge`, `foxglove_bridge` (lines 29-64). No velocity smoother present.

Must add: `nav2_velocity_smoother` node with conservative limits. The smoother's `smoothed_cmd_vel` output topic must be remapped to `/tumbller/cmd_vel` so the bridge subscribes to the smoothed output, not raw teleop.

### `tumbller_msgs/msg/` — no changes needed
Three existing message types: `IrObstacles.msg`, `RobotState.msg`, `SensorFrame.msg`. All 8 ROS2 topics use standard sensor_msgs/nav_msgs/std_msgs types or these three custom types, which are correct as-is. PROTO-03 uses `std_msgs/Empty` — no new .msg file needed.
</code_context>

<specifics>
## Implementation Hints

**Timestamp derivation — epoch base pattern:**
```python
import time
# In __init__:
self._first_timestamp_ms: Optional[int] = None
self._epoch_base_ns: int = 0  # nanoseconds

# In _handle_sensor_data, before building headers:
if self._first_timestamp_ms is None:
    self._first_timestamp_ms = sd.timestamp_ms
    self._epoch_base_ns = self.get_clock().now().nanoseconds
delta_ns = (sd.timestamp_ms - self._first_timestamp_ms) * 1_000_000
stamp_ns = self._epoch_base_ns + delta_ns
# Convert to ROS Time msg: sec = stamp_ns // 1_000_000_000, nanosec = stamp_ns % 1_000_000_000
```
Using `self.get_clock().now()` for the base (rather than `time.time()`) ensures sim-time compatibility is preserved for future use.

**Timestamp verification semantics (SC3):**
SC3 ("headers carry firmware timestamp, verifiable by replaying a stream with known timestamps") does NOT mean `header.stamp == firmware_timestamp_ms`. After the epoch rebase, header stamps will be wall-clock values derived from firmware timestamps — inter-frame stamp deltas will match firmware `timestamp_ms` deltas, but absolute stamp values will differ from raw ms. Validation must check delta consistency, not absolute equality. Note that `raw_sensor_frame.firmware_timestamp_ms` (bridge line 422, already correct) carries the exact raw ms losslessly — that field satisfies the "carry the firmware timestamp" requirement directly. The header rebase decision is about keeping header stamps in wall-clock domain for TF/SLAM compatibility.

**Odom twist — dt computation:**
Store `self._prev_timestamp_ms: Optional[int] = None`. On each frame after seeding: `dt = (sd.timestamp_ms - self._prev_timestamp_ms) / 1000.0`. Guard against dt=0 before division. `twist.linear.x = delta_s / dt`, `twist.angular.z = delta_theta / dt`. Update `_prev_timestamp_ms = sd.timestamp_ms` at end of each frame alongside `_enc_left_prev`/`_enc_right_prev`.

**encode_cmd_velocity signature:**
```python
def encode_cmd_velocity(linear_mm_s: int, angular_mrad_s: int) -> bytes:
    """Build the wire frame for CMD_VELOCITY (msg type 0x05, 4-byte payload)."""
    payload = struct.pack("<hh", linear_mm_s, angular_mrad_s)
    return build_frame(MSG_CMD_VELOCITY, payload)
```

**Velocity smoother topic wiring — critical type-compatibility check:**
The smoother node subscribes to a raw topic (e.g., `/tumbller/cmd_vel_raw`) and publishes to `/tumbller/cmd_vel`. Teleop and Nav2 publish to `/tumbller/cmd_vel_raw`. The bridge subscribes to `/tumbller/cmd_vel`. The launch file must declare the smoother with appropriate topic remappings.

The smoother's output message type must be `geometry_msgs/TwistStamped` to match the bridge subscription — if the smoother emits `Twist` while the bridge subscribes `TwistStamped` on the same topic, no data flows and the failure is silent (no error, no echo). The `nav2_velocity_smoother` in Kilted gates this behind a parameter (historically named `enable_stamped_cmd_vel` or similar; the exact name varies by Nav2 release). The planner must verify the installed Kilted smoother's stamped-output parameter name and confirm I/O type compatibility before committing to the launch config. Do not assume the default is correct.

**PROTO-03 callback pattern:**
```python
from std_msgs.msg import Empty

self.create_subscription(Empty, "/tumbller/cmd_reset_odom",
    self._cmd_reset_odom_callback, _RELIABLE_5)

def _cmd_reset_odom_callback(self, msg: Empty) -> None:
    wire = encode_cmd_reset_odom()
    with self._serial_lock:
        self._serial.write(wire)
    # Also reset local odometry state so host and firmware stay in sync
    self._x = 0.0
    self._y = 0.0
    self._theta = 0.0
    self._enc_left_prev = None
    self._enc_right_prev = None
```
Resetting local odom state ensures the next SENSOR_DATA frame re-seeds encoder prevs cleanly (existing seeding guard handles this).

**int16 clamping:**
```python
import numpy as np
linear_mm_s   = int(np.clip(msg.twist.linear.x  * 1000, -32768, 32767))
angular_mrad_s = int(np.clip(msg.twist.angular.z * 1000, -32768, 32767))
```
Or use Python's `max(-32768, min(32767, int(...)))` without numpy.
</specifics>

<deferred>
## Out of Scope for Phase 3

- `robot_localization` EKF node configuration (Phase 4: EKF-01)
- Nav2 lifecycle stack launch, costmap, or planner config (Phase 4: NAV2-01)
- `map_saver_cli` / `map_server` static map workflow (Phase 4: SLAM-03, SLAM-04)
- `teleop_twist_keyboard` launch remapping onto cmd_vel chain (Phase 4)
- PID tuning of `angle_zero`, `KP_BALANCE`, `KD_BALANCE` (Phase 5: BALANCE-02, BALANCE-03)
- HC-05 AT mode configuration and Bluetooth bring-up (Phase 5: BT-01 through BT-04)
- Physical serial/Bluetooth testing against real hardware (Phase 5)
- SLAM mapping runs with live robot (Phase 6)
- Nav2 autonomous navigation (Phase 7)
</deferred>
