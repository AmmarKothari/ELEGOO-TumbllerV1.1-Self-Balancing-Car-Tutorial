# Phase 3: ROS2 Pipeline Code — Research

**Researched:** 2026-06-07
**Domain:** ROS2 Kilted serial bridge, COBS protocol, odometry, cmd_vel chain
**Confidence:** HIGH (all findings from direct codebase inspection; one finding from official Nav2 docs)

---

<user_constraints>
## User Constraints (from CONTEXT.md)

### Locked Decisions

**Firmware timestamp usage (ROS2-04):**
All published message headers must derive from `sd.timestamp_ms` (firmware uptime, uint32 ms), not `self.get_clock().now()`. The firmware timestamp is ms-since-boot, not epoch. The bridge must capture a base epoch at the first SENSOR_DATA frame: `epoch_base = ros_wall_time - timedelta(ms=first_timestamp_ms)`. Subsequent stamps = `epoch_base + timedelta(ms=timestamp_ms)`. This keeps header stamps in wall-clock domain so TF lookups are valid for SLAM/EKF in Phase 4.

**cmd_vel message type (ROS2-03 per CONTEXT.md):**
The bridge must subscribe to `geometry_msgs/TwistStamped` (Kilted default), not `geometry_msgs/Twist`. Current code uses `Twist` at line 22 (import) and line 182 (subscription). The callback at line 486 must accept `TwistStamped` and use `msg.twist.linear.x` / `msg.twist.angular.z`.

**nav2_velocity_smoother in cmd_vel chain (ROS2-03 per CONTEXT.md):**
A `nav2_velocity_smoother` node must be added to `tumbller.launch.py` with conservative accel/decel limits. The smoother sits between upstream cmd_vel publishers and the bridge's cmd_vel subscription.

**CMD_VELOCITY encoding — PROTO-02 (per CONTEXT.md):**
`protocol.py` must gain `MSG_CMD_VELOCITY = 0x05` and `encode_cmd_velocity(linear_mm_s: int, angular_mrad_s: int) -> bytes`. Payload = int16 linear_mm_s + int16 angular_mrad_s (4 bytes, little-endian). The bang-bang `encode_cmd_motion` path in `_cmd_vel_callback` must be replaced with this continuous-velocity call.

**cmd_reset_odom subscription (PROTO-03 per CONTEXT.md):**
The bridge must subscribe to `/tumbller/cmd_reset_odom` with `std_msgs/Empty` and call `encode_cmd_reset_odom()`. The function already exists in `protocol.py` line 252 but is unused. Local odom state must also be reset in the callback.

**Odom twist field (ROS2-02 per CONTEXT.md):**
`odom.twist.twist.linear.x` and `odom.twist.twist.angular.z` must be populated from encoder deltas per frame, using `dt = (timestamp_ms - prev_timestamp_ms) / 1000.0`.

**Odom covariance values (ROS2-02 per CONTEXT.md):**
Raise from overconfident values to slip-honest minimum: `pose_xx = 0.05`, `pose_yy = 0.05`, `pose_yaw = 0.02`. Twist covariance must also be non-zero.

**Physical constants (already correct — do not change):**
`_meters_per_count`, `_wheelbase_m`, encoder seeding guard, `_compute_odometry` midpoint integration, IMU SI conversions, IMU covariances.

### Claude's Discretion

- IMU tilt axis documentation (roll vs pitch comment — only verifiable on hardware)
- Exact accel/decel limits for velocity smoother (suggested: max_velocity [0.15, 0.0, 0.5], max_accel [0.5, 0.0, 1.0])
- int16 clamping: silent clamp or log-warning — implementer choice

### Deferred Ideas (OUT OF SCOPE)

- EKF robot_localization configuration (Phase 4)
- teleop_twist_keyboard launch remapping (Phase 4)
- Actual Bluetooth/serial testing against firmware (Phase 5)
</user_constraints>

---

<phase_requirements>
## Phase Requirements

| ID | Description | Research Support |
|----|-------------|------------------|
| ROS2-01 | Serial bridge parses COBS frames and publishes all 8 ROS2 topics correctly end-to-end | Confirmed: all 8 publishers exist; COBS decode + parse_frame pipeline functional; primary gap is timestamp source |
| ROS2-02 | Odometry twist populated with velocity; covariances set high to reflect wheel slip | Confirmed: twist is all-zero at line 340; _compute_odometry returns only (x,y,theta), not velocity; fix requires dt tracking |
| ROS2-03 | IMU data published in SI units with non-zero covariance; orientation documented as balance pitch | Confirmed: IMU SI conversions already correct (lines 296-312); axis documentation is the remaining item |
| ROS2-04 | All published messages use timestamp_ms from firmware header, not laptop receive time | Confirmed: line 260 uses self.get_clock().now() — must be replaced with epoch-rebased firmware timestamp |
| PROTO-02 | Serial bridge cmd_vel subscription updated to TwistStamped; CMD_VELOCITY sent on wire | Confirmed: bridge uses Twist (lines 18-22, 182-186, 486); encode_cmd_velocity() missing from protocol.py |
| PROTO-03 | nav2_velocity_smoother applied in cmd_vel chain with conservative accel/decel limits | Confirmed: no smoother in tumbller.launch.py; cmd_reset_odom subscription also absent from bridge |

**Note on requirement ID labeling:** REQUIREMENTS.md and CONTEXT.md use conflicting labels for PROTO-02 and PROTO-03. REQUIREMENTS.md defines PROTO-02 as "TwistStamped subscription update" and PROTO-03 as "velocity smoother chain." CONTEXT.md redefines PROTO-02 as "CMD_VELOCITY encoding" and PROTO-03 as "cmd_reset_odom subscription." Both sets of behaviors are in scope for this phase. This research uses CONTEXT.md definitions (the most recent authority) for implementation guidance but the REQUIREMENTS.md table above for traceability.
</phase_requirements>

---

## Summary

**All nine research questions are answered by direct codebase inspection.** The codebase is in a partially-complete state: the eight topic publishers are correctly declared, the COBS framing and frame dispatch pipeline is sound, and the IMU SI conversions are already correct. Five specific gaps prevent the requirements from being met.

**Gap 1 — Timestamp source (ROS2-04):** Line 260 calls `self.get_clock().now().to_msg()` for all message headers. The firmware `timestamp_ms` (uint32 ms-since-boot) is decoded but used only in the `SensorFrame.firmware_timestamp_ms` passthrough field. The rebase pattern (capture `epoch_base_ns` at first frame, compute `stamp_ns = epoch_base_ns + (timestamp_ms - first_timestamp_ms) * 1_000_000`) is specified in CONTEXT.md and is not yet implemented.

**Gap 2 — Odom twist (ROS2-02):** Lines 340-341 explicitly leave `odom.twist` at zero defaults. `_compute_odometry()` (lines 456-480) computes `delta_s` and `delta_theta` as local variables but returns only `(x, y, theta)` — velocities are not available at the publish site without either extending the return tuple or re-computing. A `_prev_timestamp_ms` field is also needed for dt.

**Gap 3 — CMD_VELOCITY protocol (PROTO-02 per CONTEXT.md):** `protocol.py` has `MSG_CMD_MOTION = 0x02`, `encode_cmd_motion()`, `encode_cmd_reset_odom()` — but no `MSG_CMD_VELOCITY = 0x05` constant and no `encode_cmd_velocity()` function. The bridge `_cmd_vel_callback` (lines 486-511) uses bang-bang `encode_cmd_motion` and must be rewritten for continuous-velocity `encode_cmd_velocity` after the TwistStamped change.

**Gap 4 — TwistStamped and velocity smoother (PROTO-02 / ROS2-03 per CONTEXT.md):** The bridge imports `Twist` and subscribes `geometry_msgs/Twist`. No `nav2_velocity_smoother` node is present in any launch file.

**Gap 5 — cmd_reset_odom subscription (PROTO-03 per CONTEXT.md):** `encode_cmd_reset_odom()` exists in protocol.py at line 252 but is never called. No subscription to `/tumbller/cmd_reset_odom` exists in the bridge.

**Primary recommendation:** Work in this order — (1) add `MSG_CMD_VELOCITY`/`encode_cmd_velocity` to `protocol.py`; (2) update `serial_bridge_node.py` for timestamp rebase, odom twist, odom covariance, TwistStamped import, TwistStamped subscription, new callback, cmd_reset_odom subscription; (3) add velocity smoother node to `tumbller.launch.py`. All changes are in three files. No new message definitions are needed.

---

## Architectural Responsibility Map

| Capability | Primary Tier | Secondary Tier | Rationale |
|------------|-------------|----------------|-----------|
| COBS encode/decode | `protocol.py` | — | Pure byte manipulation, no ROS dependency |
| Frame build/parse/checksum | `protocol.py` | — | Protocol layer; testable in isolation |
| CMD_VELOCITY encoding | `protocol.py` | — | Matches existing CMD_MOTION pattern |
| Timestamp epoch rebase | `serial_bridge_node.py` | — | Requires ROS clock access |
| Odometry dead-reckoning | `serial_bridge_node.py` | — | Requires per-frame encoder state |
| Odom twist velocity | `serial_bridge_node.py` | — | Requires dt from firmware timestamps |
| Topic publishing (all 8) | `serial_bridge_node.py` | — | Already wired; stamp source is the change |
| TF broadcasting | `serial_bridge_node.py` | — | Already wired; stamp source is the change |
| cmd_vel rate limiting | `nav2_velocity_smoother` (launch) | — | Hardware protection; outside bridge node |
| cmd_vel topic routing | `tumbller.launch.py` | — | Topic remapping is a launch concern |

---

## Findings (per research question)

### Q1: Firmware timestamp rebasing

**Finding:** No epoch-rebasing code exists. Line 260 is:
```python
now = self.get_clock().now().to_msg()
```
This single `now` variable is used for all 8 topic headers, the TF transform, IMU, LaserScan, BatteryState, IrObstacles, RobotState, and SensorFrame. The firmware's `sd.timestamp_ms` is decoded (type `int`, uint32 ms-since-boot) but is only copied to `raw_frame.firmware_timestamp_ms` at line 422.

**Correct formula (from CONTEXT.md specifics section):**
```python
# In __init__:
self._first_timestamp_ms: Optional[int] = None
self._epoch_base_ns: int = 0

# In _handle_sensor_data, before building headers:
if self._first_timestamp_ms is None:
    self._first_timestamp_ms = sd.timestamp_ms
    self._epoch_base_ns = self.get_clock().now().nanoseconds
delta_ns = (sd.timestamp_ms - self._first_timestamp_ms) * 1_000_000
stamp_ns = self._epoch_base_ns + delta_ns
# sec = stamp_ns // 1_000_000_000, nanosec = stamp_ns % 1_000_000_000
```
Use `self.get_clock().now()` for the base (not `time.time()`) to preserve sim-time compatibility. After rebase, header stamps are wall-clock values derived from firmware timestamps — inter-frame stamp deltas equal firmware `timestamp_ms` deltas. Absolute stamp values differ from raw ms; verifier must check delta-consistency, not absolute equality. The `raw_sensor_frame.firmware_timestamp_ms` field already carries the exact raw ms losslessly. [VERIFIED: direct codebase inspection, lines 260, 422]

### Q2: Odom twist population

**Finding:** `_compute_odometry()` (lines 456-480) computes `delta_s` and `delta_theta` as local variables but returns only `(x, y, theta)`. At line 340, the velocities are **not available** in the caller — they are discarded inside `_compute_odometry`. Comment at line 340 confirms: "Twist (linear.x and angular.z) left as zero — not tracked here".

**What must change:**
- `_compute_odometry` must either return `(x, y, theta, delta_s, delta_theta)` (extend tuple) or velocities must be computed in `_handle_sensor_data` separately after calling `_compute_odometry`.
- A new instance variable `self._prev_timestamp_ms: Optional[int] = None` is needed alongside `_enc_left_prev`/`_enc_right_prev`.
- `dt = (sd.timestamp_ms - self._prev_timestamp_ms) / 1000.0` — guard against `dt <= 0` before dividing.
- `odom.twist.twist.linear.x = delta_s / dt`, `odom.twist.twist.angular.z = delta_theta / dt`.
- Update `_prev_timestamp_ms = sd.timestamp_ms` at end of each frame.

The odom twist change and the timestamp-rebase change are naturally co-located: both belong in the same `_handle_sensor_data` edit. [VERIFIED: direct codebase inspection, lines 340-341, 456-480]

### Q3: TwistStamped availability — current cmd_vel setup in launch files

**Finding:** No launch file sets up TwistStamped or a velocity smoother.

- `tumbller.launch.py`: launches `robot_state_publisher`, `serial_bridge`, `foxglove_bridge`. No smoother node. cmd_vel wiring: the bridge subscribes to `/tumbller/cmd_vel` with `Twist` QoS BEST_EFFORT depth=10. No remapping in launch file.
- `slam.launch.py`: includes `tumbller.launch.py` + slam_toolbox. No smoother.
- `data_collection.launch.py`: includes `slam.launch.py` + `bag_record`. No smoother.
- `sim.launch.py`: includes `sim_bridge` (also uses `Twist` at line 231-236). No smoother.

The smoother must be added to `tumbller.launch.py` with topic remappings: upstream publishers → `/tumbller/cmd_vel_raw`, smoother output → `/tumbller/cmd_vel`. [VERIFIED: direct codebase inspection of all 4 launch files]

### Q4: nav2_velocity_smoother TwistStamped parameter in Kilted

**Finding:** `enable_stamped_cmd_vel` defaults to `false` in Jazzy and older. **In Kilted and newer, `enable_stamped_cmd_vel` defaults to `true`**, meaning the smoother outputs `geometry_msgs/TwistStamped` by default. [CITED: https://docs.nav2.org/migration/Jazzy.html — "Kilted or newer uses TwistStamped by default"]

**Critical implication:** If the smoother is launched with default parameters in Kilted, it emits `TwistStamped`. The bridge (after the TwistStamped subscription change) will receive these messages correctly. However, the smoother also subscribes to an input topic — that input topic type is also `TwistStamped` in Kilted when the parameter is true. Teleop tools (e.g., `teleop_twist_keyboard`) that publish plain `Twist` will not reach the smoother input without their own remapping or `enable_stamped_cmd_vel: false` configuration. This is a Phase 4 concern (teleop remapping is deferred) but the launch config must not break the smoother I/O type consistency.

**Residual uncertainty:** The exact parameter name in the Kilted-specific Nav2 release (package `ros-kilted-navigation2` inside Docker) has not been verified against the installed binary. The parameter name `enable_stamped_cmd_vel` is confirmed from official Nav2 docs for Jazzy-to-Kilted migration, but the Docker image was not available for local inspection. [ASSUMED for "exact installed param name matches docs"] — if it differs, smoother I/O type mismatch causes silent data loss.

### Q5: PROTO-02 — encode_cmd_velocity in protocol.py

**Finding:** `encode_cmd_velocity()` does **not exist** in `protocol.py`. The file contains:
- `MSG_CMD_MOTION = 0x02` (line 18)
- `MSG_CMD_RESET_ODOM = 0x03` (line 19)
- `MSG_HEARTBEAT = 0x04` (line 20)
- `encode_cmd_motion(motion_mode: int, function_mode: int) -> bytes` (line 246-249)
- `encode_cmd_reset_odom() -> bytes` (line 252-254)

**What must be added:**
```python
MSG_CMD_VELOCITY = 0x05

def encode_cmd_velocity(linear_mm_s: int, angular_mrad_s: int) -> bytes:
    """Build the wire frame for CMD_VELOCITY (msg type 0x05, 4-byte payload).

    payload = int16 linear_mm_s (little-endian) + int16 angular_mrad_s (little-endian)
    Both values must be pre-clamped to int16 range (-32768..32767) by the caller.
    """
    payload = struct.pack("<hh", linear_mm_s, angular_mrad_s)
    return build_frame(MSG_CMD_VELOCITY, payload)
```

The existing `build_frame()` function (lines 162-173) handles COBS encoding and XOR checksum — `encode_cmd_velocity` calls it identically to `encode_cmd_motion` and `encode_cmd_reset_odom`. `encode_cmd_motion` must be retained (it remains importable even if unused in the bridge after the rewrite, for potential legacy use). [VERIFIED: direct codebase inspection of protocol.py lines 1-255]

### Q6: PROTO-03 — cmd_reset_odom in protocol.py and bridge

**Finding:** `encode_cmd_reset_odom()` exists at `protocol.py` line 252:
```python
def encode_cmd_reset_odom() -> bytes:
    """Build the wire frame for CMD_RESET_ODOM (msg type 0x03, no payload)."""
    return build_frame(MSG_CMD_RESET_ODOM, b"")
```

However, it is **not imported** in `serial_bridge_node.py`. Line 32-39 shows the imports from protocol:
```python
from tumbller_hardware_interface.protocol import (
    MSG_HEARTBEAT,
    MSG_SENSOR_DATA,
    cobs_decode,
    decode_sensor_data,
    encode_cmd_motion,
    parse_frame,
)
```
`encode_cmd_reset_odom` is absent from this import list.

No subscription to `/tumbller/cmd_reset_odom` exists anywhere in the bridge node. Must add: import `encode_cmd_reset_odom`, add `std_msgs/Empty` import, create subscription with `_RELIABLE_5` QoS, implement callback. Callback must also reset local odom state (`_x`, `_y`, `_theta`, `_enc_left_prev`, `_enc_right_prev` → None) so the next SENSOR_DATA frame re-seeds encoder prevs via the existing seeding guard. [VERIFIED: direct codebase inspection, lines 32-39, full search for cmd_reset_odom in serial_bridge_node.py]

### Q7: Slip-honest covariances

**Current values in serial_bridge_node.py (lines 331-338):**
```python
odom.pose.covariance = [
    0.001, 0.0,   0.0,   0.0,   0.0,   0.0,    # x: 0.001 — overconfident
    0.0,   0.001, 0.0,   0.0,   0.0,   0.0,    # y: 0.001 — overconfident
    0.0,   0.0,   1e-9,  0.0,   0.0,   0.0,    # z: 1e-9 — severely overconfident
    0.0,   0.0,   0.0,   1e-9,  0.0,   0.0,    # roll: 1e-9
    0.0,   0.0,   0.0,   0.0,   1e-9,  0.0,    # pitch: 1e-9
    0.0,   0.0,   0.0,   0.0,   0.0,   0.005,  # yaw: 0.005
]
# Twist covariance: all zero (default — not set)
```

**Problem:** 1e-9 covariance means the filter trusts the odometry source to 0.00000003 m (sub-micron). For a 20-CPR encoder (one count = 10.2 mm), 1e-9 is physically absurd. A self-balancing robot is additionally subject to tilt-coupled wheel slip.

**Minimum slip-honest values per CONTEXT.md:**
- `pose_xx = 0.05` (±0.22 m 1-sigma), `pose_yy = 0.05`
- `pose_yaw = 0.02` (±0.14 rad 1-sigma)
- z, roll, pitch: these DOFs are constrained (robot stays on floor); 1e-9 for z is acceptable if interpreted as "not observed"; keeping 1e-6 is safer
- Twist covariance diagonal: `vx = 0.01`, `omega = 0.01` (non-zero but modest)

**sim_bridge_node.py uses the same overconfident values** at lines 402-409, 416-423 — but sim node changes are deferred (not in scope for Phase 3 per CONTEXT.md). [VERIFIED: direct codebase inspection, lines 331-338]

### Q8: SensorFrame and RobotState message definitions

**SensorFrame.msg** (fully listed):
```
std_msgs/Header header
uint32 firmware_timestamp_ms
int16 ax, ay, az, gx, gy, gz
float32 kalman_angle
int32 encoder_left_cumulative, encoder_right_cumulative
float32 ultrasonic_cm, battery_voltage
uint8 motion_mode, function_mode
bool left_ir_obstacle, right_ir_obstacle
```

**RobotState.msg:**
```
std_msgs/Header header
uint8 motion_mode, function_mode
float32 kalman_angle, battery_voltage
bool low_battery
```

**IrObstacles.msg:**
```
std_msgs/Header header
bool left_obstacle, right_obstacle
```

All three are used in the bridge (lines 396-438). `SensorFrame` already has `firmware_timestamp_ms` as a dedicated field (line 422 in bridge) — the raw firmware timestamp is preserved losslessly. **No changes to any .msg file are needed for Phase 3.** PROTO-03 uses `std_msgs/Empty` which requires no new message definition. [VERIFIED: direct inspection of all 3 .msg files and bridge usage at lines 396-438]

### Q9: Existing test infrastructure

**Finding:** No test infrastructure exists for `tumbller_hardware_interface`.

- No `test/` directory under `ros2_ws/src/tumbller_hardware_interface/`
- `setup.cfg` contains only `[develop]` and `[install]` sections — no `[tool:pytest]` or test runner config
- No pytest.ini, no conftest.py, no `*_test.py` or `test_*.py` files found anywhere in `ros2_ws/src/`

**Key enabler for testability:** `protocol.py` is pure Python with no ROS or hardware dependencies. All functions (`cobs_encode`, `cobs_decode`, `build_frame`, `parse_frame`, `decode_sensor_data`, `encode_cmd_motion`, `encode_cmd_reset_odom`, and the new `encode_cmd_velocity`) can be exercised with `pytest` against synthetic byte sequences.

**Wave 0 gaps to create:**
- `ros2_ws/src/tumbller_hardware_interface/test/test_protocol.py` — covers ROS2-01, PROTO-02 round-trip
- `pytest.ini` or `[tool:pytest]` in `setup.cfg`
- pytest installable via: `pip install pytest` (already in venv for ruff/mypy environment) [VERIFIED: no tests found; ASSUMED: pytest available via existing venv]

---

## Risks and Uncertainties

### Risk 1: Smoother I/O type mismatch — silent data loss
The most dangerous failure mode: `nav2_velocity_smoother` subscribes `TwistStamped` for its input but the launch config wires it to a topic that receives `Twist`, or vice versa. ROS2 does not error on type mismatch between publishers and subscribers on the same topic — it simply delivers no messages. The cmd_vel chain must have consistent types end-to-end: upstream publisher → smoother input → smoother output → bridge subscription — all `TwistStamped` in Kilted when `enable_stamped_cmd_vel` defaults to true.

**Mitigation:** Before committing the launch config, verify the installed smoother's parameter name and default by running `ros2 param list /velocity_smoother` inside the Docker container. This is a one-command check.

### Risk 2: Requirement ID label divergence
REQUIREMENTS.md and CONTEXT.md assign different behaviors to the same IDs (PROTO-02, PROTO-03). Both sets of behaviors are in scope — the confusion is labeling-only. Planner should use CONTEXT.md's behavior mapping as authoritative and note the traceability divergence.

### Risk 3: dt = 0 guard on odom twist
If two consecutive SENSOR_DATA frames carry the same `timestamp_ms` (possible if firmware sends at > 1 kHz resolution), `dt = 0` causes division by zero. Must guard: `if dt <= 0.0: return` or `if dt <= 0.0: skip twist computation`.

### Risk 4: sim_bridge_node.py parity
`sim_bridge_node.py` subscribes to `Twist` (line 231-236). After the hardware bridge changes to `TwistStamped`, the sim bridge will diverge from the hardware bridge. The CONTEXT.md deferred list does not explicitly defer this — but no CONTEXT.md decision requires the sim node change in Phase 3 either. The planner must decide whether to update `sim_bridge_node.py` in Phase 3 or defer to Phase 4/5. If deferred, `sim.launch.py` will only work with `Twist` teleop (not TwistStamped Nav2 output) until updated.

### Risk 5: ROS2-04 verification semantics
After epoch rebase, `header.stamp != firmware_timestamp_ms`. Verifier must check that inter-frame stamp deltas (in ns) match inter-frame `firmware_timestamp_ms` deltas (converted from ms to ns), not that absolute values match. `raw_sensor_frame.firmware_timestamp_ms` is the ground truth for this comparison.

---

## Implementation Guidance

### Change 1: `protocol.py` — add MSG_CMD_VELOCITY and encode_cmd_velocity

**File:** `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/protocol.py`

After line 20 (`MSG_HEARTBEAT = 0x04`), add:
```python
MSG_CMD_VELOCITY = 0x05
```

After the `encode_cmd_reset_odom()` function (after line 254), add:
```python
def encode_cmd_velocity(linear_mm_s: int, angular_mrad_s: int) -> bytes:
    """Build the wire frame for CMD_VELOCITY (msg type 0x05, 4-byte payload).

    Both arguments must be pre-clamped to int16 range [-32768, 32767].
    """
    payload = struct.pack("<hh", linear_mm_s, angular_mrad_s)
    return build_frame(MSG_CMD_VELOCITY, payload)
```

Keep `encode_cmd_motion` unchanged (retain for importability even after rewrite).

### Change 2: `serial_bridge_node.py` — five edits

**File:** `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py`

**Edit 2a — imports:**
Remove `Twist` from geometry_msgs import, add `TwistStamped`. Add `Empty` from std_msgs. Add `import time` (needed for epoch base). Add `encode_cmd_reset_odom` and `encode_cmd_velocity` to protocol imports.

```python
from geometry_msgs.msg import (
    Quaternion,
    TransformStamped,
    TwistStamped,          # was: Twist
)
from std_msgs.msg import Empty, Float32
```

**Edit 2b — new instance variables in `__init__`:**
After the existing odometry state block (after line 134):
```python
self._first_timestamp_ms: Optional[int] = None
self._epoch_base_ns: int = 0
self._prev_timestamp_ms: Optional[int] = None
```

**Edit 2c — cmd_vel subscription type and cmd_reset_odom subscription:**
Change line 182 subscription from `Twist` to `TwistStamped`.
After the cmd_vel subscription (after line 186), add:
```python
self.create_subscription(
    Empty,
    "/tumbller/cmd_reset_odom",
    self._cmd_reset_odom_callback,
    _RELIABLE_5,
)
```

**Edit 2d — `_handle_sensor_data` body (lines 260-438):**

Replace line 260 (`now = self.get_clock().now().to_msg()`) with the epoch-rebase block:
```python
# Firmware timestamp → wall-clock stamp (ms-since-boot → epoch-rebased ns)
if self._first_timestamp_ms is None:
    self._first_timestamp_ms = sd.timestamp_ms
    self._epoch_base_ns = self.get_clock().now().nanoseconds
delta_ns = (sd.timestamp_ms - self._first_timestamp_ms) * 1_000_000
stamp_ns = self._epoch_base_ns + delta_ns
from rclpy.time import Time
stamp_msg = Time(nanoseconds=stamp_ns).to_msg()
```
Replace all uses of `now` with `stamp_msg` in this method.

After the existing odometry update block (around line 275), compute velocities for twist:
```python
# Compute velocity for odom twist (guard dt=0)
if self._prev_timestamp_ms is not None:
    dt = (sd.timestamp_ms - self._prev_timestamp_ms) / 1000.0
    if dt > 0.0:
        odom_vx = delta_s / dt
        odom_wz = delta_theta / dt
    else:
        odom_vx = 0.0
        odom_wz = 0.0
else:
    odom_vx = 0.0
    odom_wz = 0.0
self._prev_timestamp_ms = sd.timestamp_ms
```
Note: `delta_s` and `delta_theta` must be available at this scope — either extend `_compute_odometry` return tuple to `(x, y, theta, delta_s, delta_theta)`, or compute them inline in `_handle_sensor_data` using the same formulas.

Replace lines 331-341 (odom covariance + zero-twist comment) with slip-honest values:
```python
odom.pose.covariance = [
    0.05,  0.0,   0.0,   0.0,   0.0,   0.0,
    0.0,   0.05,  0.0,   0.0,   0.0,   0.0,
    0.0,   0.0,   1e-6,  0.0,   0.0,   0.0,
    0.0,   0.0,   0.0,   1e-6,  0.0,   0.0,
    0.0,   0.0,   0.0,   0.0,   1e-6,  0.0,
    0.0,   0.0,   0.0,   0.0,   0.0,   0.02,
]
odom.twist.twist.linear.x  = odom_vx
odom.twist.twist.angular.z = odom_wz
odom.twist.covariance = [
    0.01,  0.0,   0.0,   0.0,   0.0,   0.0,
    0.0,   1e-6,  0.0,   0.0,   0.0,   0.0,
    0.0,   0.0,   1e-6,  0.0,   0.0,   0.0,
    0.0,   0.0,   0.0,   1e-6,  0.0,   0.0,
    0.0,   0.0,   0.0,   0.0,   1e-6,  0.0,
    0.0,   0.0,   0.0,   0.0,   0.0,   0.01,
]
```

**Edit 2e — `_cmd_vel_callback` and new `_cmd_reset_odom_callback`:**

Replace `_cmd_vel_callback` entirely:
```python
def _cmd_vel_callback(self, msg: TwistStamped) -> None:
    """Convert TwistStamped to CMD_VELOCITY and send over serial."""
    linear_x  = msg.twist.linear.x
    angular_z = msg.twist.angular.z
    # Convert to int16 mm/s and mrad/s, clamped to wire range
    linear_mm_s   = max(-32768, min(32767, int(linear_x  * 1000)))
    angular_mrad_s = max(-32768, min(32767, int(angular_z * 1000)))
    wire = encode_cmd_velocity(linear_mm_s, angular_mrad_s)
    with self._serial_lock:
        self._serial.write(wire)
```

Add new callback after it:
```python
def _cmd_reset_odom_callback(self, msg: Empty) -> None:
    """Send CMD_RESET_ODOM to firmware and reset local odometry state."""
    wire = encode_cmd_reset_odom()
    with self._serial_lock:
        self._serial.write(wire)
    # Reset local state — next SENSOR_DATA frame will re-seed encoder prevs
    self._x = 0.0
    self._y = 0.0
    self._theta = 0.0
    self._enc_left_prev  = None
    self._enc_right_prev = None
    self._prev_timestamp_ms = None
```

### Change 3: `tumbller.launch.py` — add velocity smoother

**File:** `ros2_ws/src/tumbller_bringup/launch/tumbller.launch.py`

Add `nav2_velocity_smoother` node. The smoother subscribes to the raw cmd_vel topic and publishes the smoothed output. Topic wiring: raw publishers → `/tumbller/cmd_vel_raw`, smoother output → `/tumbller/cmd_vel`.

```python
smoother_node = Node(
    package='nav2_velocity_smoother',
    executable='velocity_smoother',
    name='velocity_smoother',
    parameters=[{
        'smoothing_frequency': 20.0,
        'scale_velocities': False,
        'feedback': 'OPEN_LOOP',
        'max_velocity': [0.15, 0.0, 0.5],
        'min_velocity': [-0.15, 0.0, -0.5],
        'max_accel': [0.5, 0.0, 1.0],
        'max_decel': [-0.5, 0.0, -1.0],
        'deadband_velocity': [0.0, 0.0, 0.0],
        'velocity_timeout': 1.0,
        # enable_stamped_cmd_vel defaults to true in Kilted — matches bridge TwistStamped sub
    }],
    remappings=[
        ('cmd_vel', '/tumbller/cmd_vel_raw'),
        ('smoothed_cmd_vel', '/tumbller/cmd_vel'),
    ],
    output='screen',
)
```

**VERIFY before committing:** Inside the Docker container, run `ros2 param list /velocity_smoother` to confirm the exact parameter name for stamped output. If the parameter is named differently in the installed Kilted Nav2, adjust accordingly. The smoother must emit `TwistStamped` to match the bridge subscription.

---

## Don't Hand-Roll

| Problem | Don't Build | Use Instead | Why |
|---------|-------------|-------------|-----|
| Velocity rate limiting | Custom timer + accumulator in bridge | `nav2_velocity_smoother` | Nav2 smoother handles edge cases (decel from non-zero, direction reversal, timeout) |
| COBS encoding | New implementation | Existing `protocol.py::cobs_encode/cobs_decode` | Already correct, tested by existing usage |
| Int16 clamping | Custom saturation logic | `max(-32768, min(32767, int(v)))` | Two-expression Python — no library needed |
| Timestamp arithmetic | `time.time()` float math | `self.get_clock().now().nanoseconds` + integer ns arithmetic | Avoids float precision loss at nanosecond resolution |

---

## Validation Architecture

nyquist_validation is enabled in config.json.

### Test Framework

| Property | Value |
|----------|-------|
| Framework | pytest (not yet configured) |
| Config file | none — Wave 0 gap |
| Quick run command | `pytest ros2_ws/src/tumbller_hardware_interface/test/ -x` |
| Full suite command | `pytest ros2_ws/src/tumbller_hardware_interface/test/ -v` |

### Phase Requirements → Test Map

| Req ID | Behavior | Test Type | Automated Command | File Exists? |
|--------|----------|-----------|-------------------|--------------|
| ROS2-01 | COBS frame decode → correct SensorData fields | unit | `pytest test/test_protocol.py::test_decode_sensor_data_roundtrip -x` | No — Wave 0 |
| PROTO-02 | encode_cmd_velocity round-trips correctly via build_frame/parse_frame | unit | `pytest test/test_protocol.py::test_encode_cmd_velocity -x` | No — Wave 0 |
| PROTO-03 | encode_cmd_reset_odom produces correct wire bytes | unit | `pytest test/test_protocol.py::test_encode_cmd_reset_odom -x` | No — Wave 0 |
| ROS2-04 | Timestamp rebase: inter-frame stamp deltas match firmware ms deltas | unit | `pytest test/test_protocol.py::test_timestamp_rebase_delta -x` | No — Wave 0 |
| ROS2-02 | Odom twist velocity computes correctly from synthetic encoder deltas | unit | `pytest test/test_protocol.py::test_odom_twist_velocity -x` | No — Wave 0 |

ROS2-03 (IMU SI units + orientation comment) is manual-verify only — requires hardware to confirm axis assignment.

### Wave 0 Gaps

- [ ] `ros2_ws/src/tumbller_hardware_interface/test/__init__.py` — make test dir a package
- [ ] `ros2_ws/src/tumbller_hardware_interface/test/test_protocol.py` — protocol unit tests
- [ ] pytest configuration in `setup.cfg` or new `pytest.ini` at workspace root
- [ ] pytest install: `pip install pytest` in Docker venv (likely already present via dev dependencies)

---

## Security Domain

security_enforcement is enabled (ASVS level 1) per config.json.

### Applicable ASVS Categories

| ASVS Category | Applies | Standard Control |
|---------------|---------|-----------------|
| V2 Authentication | No | Serial bridge has no auth surface |
| V3 Session Management | No | No sessions |
| V4 Access Control | No | Single-node internal process |
| V5 Input Validation | Yes | Firmware frame payloads (COBS decode + length + checksum already present) |
| V6 Cryptography | No | No crypto in this phase |

### Known Threat Patterns

| Pattern | STRIDE | Standard Mitigation |
|---------|--------|---------------------|
| Malformed COBS frame from serial | Tampering | `cobs_decode` returns None on invalid code byte; `parse_frame` checks length + XOR checksum — already implemented |
| int16 overflow in CMD_VELOCITY encoding | Tampering | Clamp `linear_mm_s` and `angular_mrad_s` to `[-32768, 32767]` before `struct.pack("<hh", ...)` |
| Stale cmd_vel commanding robot after operator disconnect | Spoofing/DoS | `nav2_velocity_smoother velocity_timeout` param stops motion on silence; TwistStamped stamp enables age rejection |
| Division by zero in odom twist (dt=0) | DoS (node crash) | Guard `if dt > 0.0:` before velocity computation |

---

## Assumptions Log

| # | Claim | Section | Risk if Wrong |
|---|-------|---------|---------------|
| A1 | `enable_stamped_cmd_vel` parameter name in installed Kilted Nav2 binary matches Nav2 docs | Q4 / Change 3 | Silent smoother I/O type mismatch → no cmd_vel reaches bridge, robot uncontrollable |
| A2 | pytest is available in the Docker venv (already installed alongside ruff/mypy) | Wave 0 Gaps | Minor — install with `pip install pytest` |
| A3 | `nav2_velocity_smoother` executable name is `velocity_smoother` in Kilted `ros-kilted-navigation2` package | Change 3 | Launch fails at startup with "executable not found" — diagnosable immediately |

**A1 is the only assumption with serious runtime impact.** Verify with `ros2 param list /velocity_smoother` inside Docker before committing the launch config.

---

## Open Questions

1. **nav2_velocity_smoother exact param name in installed Kilted binary**
   - What we know: Nav2 migration docs say `enable_stamped_cmd_vel`, default true in Kilted
   - What's unclear: Whether the exact installed package in the Docker image (`ros-kilted-navigation2`) uses this name or a variant
   - Recommendation: Run `ros2 param list /velocity_smoother` inside Docker as the first Wave 1 task

2. **sim_bridge_node.py TwistStamped parity**
   - What we know: `sim_bridge_node.py` subscribes `Twist` (line 231-236), same as current hardware bridge
   - What's unclear: CONTEXT.md does not explicitly defer or include the sim node in Phase 3 scope
   - Recommendation: Update `sim_bridge_node.py` in the same pass as `serial_bridge_node.py` — the changes are identical (import swap, subscription type, callback field access). Omitting it breaks `make sim` immediately after the hardware bridge changes.

3. **`_compute_odometry` return signature extension**
   - What we know: Currently returns `(x, y, theta)` — `delta_s`/`delta_theta` needed for twist
   - What's unclear: Whether to extend the return tuple to `(x, y, theta, delta_s, delta_theta)` or compute deltas inline in `_handle_sensor_data`
   - Recommendation: Extend return tuple — keeps computation in one place and avoids repeating encoder delta arithmetic.

---

## Environment Availability

| Dependency | Required By | Available | Version | Fallback |
|------------|------------|-----------|---------|----------|
| ROS2 Kilted | All ROS2 changes | Docker only | Kilted | — |
| nav2_velocity_smoother | tumbller.launch.py | Docker (via ros-kilted-navigation2) | Kilted | — |
| pytest | Protocol unit tests | Docker venv (assumed) | any | pip install pytest |
| Serial hardware | PROTO-02/03 live test | No (deferred Phase 5) | — | Unit test with synthetic frames |

---

## Sources

### Primary (HIGH confidence — direct codebase inspection)
- `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py` — full read, lines 1-554
- `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/protocol.py` — full read, lines 1-255
- `ros2_ws/src/tumbller_bringup/launch/` — all 4 launch files
- `ros2_ws/src/tumbller_msgs/msg/` — all 3 .msg files
- `ros2_ws/src/tumbller_slam/config/mapper_params_online_async.yaml`
- `.planning/phases/03-ros2-pipeline-code/03-CONTEXT.md`
- `.planning/REQUIREMENTS.md`

### Secondary (MEDIUM confidence — official Nav2 docs)
- [Jazzy to Kilted — Nav2 migration guide](https://docs.nav2.org/migration/Jazzy.html) — `enable_stamped_cmd_vel` default change to `true` in Kilted
- [nav2_velocity_smoother configuration](https://docs.nav2.org/configuration/packages/configuring-velocity-smoother.html) — parameter reference

### Tertiary (LOW confidence — training knowledge not verified against installed binary)
- `nav2_velocity_smoother` executable name and exact parameter names in Kilted — marked `[ASSUMED]`

---

## Metadata

**Confidence breakdown:**
- Protocol changes (protocol.py): HIGH — direct code inspection, pattern is identical to existing functions
- Bridge changes (serial_bridge_node.py): HIGH — all gaps confirmed by line-level code reading
- Velocity smoother launch config: MEDIUM — parameter name from official docs; installed binary unverified
- Test infrastructure: HIGH — confirmed absent; test approach is standard ament_python pytest

**Research date:** 2026-06-07
**Valid until:** 2026-07-07 (Nav2 Kilted stable; no moving targets except smoother param name)
