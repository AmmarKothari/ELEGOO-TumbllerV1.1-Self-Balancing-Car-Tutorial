---
phase: 03-ros2-pipeline-code
reviewed: 2026-06-08T00:00:00Z
depth: deep
files_reviewed: 4
files_reviewed_list:
  - ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/protocol.py
  - ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py
  - ros2_ws/src/tumbller_bringup/launch/tumbller.launch.py
  - ros2_ws/src/tumbller_hardware_interface/test/test_protocol.py
findings:
  critical: 3
  warning: 2
  info: 2
  total: 7
status: issues_found
---

# Phase 3: ROS2 Pipeline Code Review

**Reviewed:** 2026-06-08
**Depth:** deep (cross-file analysis, call-chain tracing)
**Files Reviewed:** 4
**Status:** issues_found

## Summary

The `protocol.py` module is well-implemented — COBS encode/decode are correct, the XOR
checksum logic is sound, and the struct format matches the 40-byte SENSOR_DATA layout.

`serial_bridge_node.py` has one **catastrophic blocking bug** (CR-01): `_process_frame`
calls `cobs_decode` and then feeds the already-decoded bytes into `parse_frame`, which
calls `cobs_decode` a second time. All sensor frames contain zero bytes in the payload;
the double-decode produces garbage that fails `parse_frame`'s checksum. The node starts,
logs no errors, and publishes zero topics. This was verified empirically against a full
40-byte SENSOR_DATA frame.

A secondary critical issue (CR-02/CR-03) is that firmware `timestamp_ms` is `uint32`
(wraps at ~49.7 days) and the timestamp arithmetic uses plain Python subtraction. After a
wrap, `delta_ns` becomes a large negative number, producing a negative ROS2 timestamp.
`tf2` rejects negative-epoch transforms; slam_toolbox drops all scans; mapping stops
permanently. A separate but identical subtraction is used for the twist-velocity `dt`
(CR-03), which would yield huge inverted velocities on the frame immediately after a wrap.

Two warnings: a `_cmd_reset_odom_callback` race condition that can permanently kill the
reader thread (WR-01), and a test coverage gap where `test_protocol.py` never exercises
the node's `_process_byte`/`_process_frame` byte-framing path, giving false green
confidence that masked CR-01 (WR-02).

Explicitly reviewed focus areas that are **not defects**:

- **`get_clock().now()` from reader thread** — safe. `rclpy`'s clock is backed by
  `rcl_clock_get_now` which is thread-safe; the GIL is held during the call.
- **Twist covariance values** (0.1 m² and 0.1 rad²/s²) — large but honest for
  20-CPR encoders with wheel slip on a self-balancing robot. Acceptable for Phase 4
  EKF initial tuning.
- **`test_timestamp_delta` arithmetic** — correct. 50 ms × 1 000 000 = 50 000 000 ns.
  `stamp_ns = 1_000_050_000_000` is right. The alternative value `1_050_000_000_000`
  (which appeared in planning notes) would represent a 50-second delta — that is the
  error; the test is correct.

---

## Critical Issues

### CR-01: Double COBS Decode in `_process_frame` — Node Publishes Nothing

**File:** `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py:243-251`

**Issue:** `_process_frame` first calls `cobs_decode(raw_cobs)` to get `decoded`, then
passes `decoded` to `parse_frame(decoded)`. However, `parse_frame` internally calls
`cobs_decode` again (see `protocol.py:184`). The result is that `parse_frame` tries to
COBS-decode already-decoded bytes. Any payload with zero bytes — which is every real
SENSOR_DATA frame (the 40-byte struct always contains zeros: zero-initialized fields,
timestamp high bytes, float zero bytes) — causes `cobs_decode` to return `None`,
so `parse_frame` returns `None`. All frames are silently dropped.

Empirically confirmed: `parse_frame(cobs_decode(raw_cobs))` returns `None` for a
representative SENSOR_DATA frame; `parse_frame(raw_cobs)` succeeds and recovers the
payload correctly.

The tests in `test_protocol.py` call `parse_frame(wire[:-1])` directly (the correct
path) and never route bytes through `_process_byte`/`_process_frame`, so they pass and
give no signal about this failure.

**Fix:** Remove the manual `cobs_decode` call in `_process_frame`. Pass `raw_cobs`
directly to `parse_frame`:

```python
def _process_frame(self, raw_cobs: bytes) -> None:
    """Decode a COBS frame and dispatch to the appropriate handler."""
    result = parse_frame(raw_cobs)   # parse_frame handles COBS internally
    if result is None:
        self.get_logger().debug("Frame parse / checksum failed")
        return

    msg_type, payload = result

    if msg_type == MSG_SENSOR_DATA:
        self._handle_sensor_data(payload)
    elif msg_type == MSG_HEARTBEAT:
        self._handle_heartbeat(payload)
    else:
        self.get_logger().debug(f"Unknown msg_type=0x{msg_type:02X}")
```

Also remove the now-unused `cobs_decode` import from the node's `from ... protocol import`
block.

---

### CR-02: Firmware `timestamp_ms` uint32 Wrap Produces Negative ROS2 Timestamp

**File:** `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py:283-285`

**Issue:** The epoch-rebase formula is:

```python
delta_ns = (sd.timestamp_ms - self._first_timestamp_ms) * 1_000_000
stamp_ns = self._epoch_base_ns + delta_ns
```

`sd.timestamp_ms` is a `uint32` value unpacked from the wire struct (`<I` format). After
~49.7 days of continuous uptime (2³² ms = 4 294 967 295 ms), the firmware counter wraps
to zero. Python stores the values as arbitrary-precision `int` so there is no Python-level
overflow, but the subtraction yields a large negative number (e.g., `-4 294 800 000` ms),
making `delta_ns ≈ −4.29 × 10¹⁵`. The resulting `stamp_ns` is a large negative value:
`Time(nanoseconds=stamp_ns).to_msg()` produces a `builtin_interfaces/Time` with
`sec ≈ −4 293 900` — a timestamp from before the Unix epoch.

Consequence: `tf2` rejects all transforms with a negative `sec` field. `slam_toolbox`
drops all incoming scans. Mapping stops permanently and silently.

A typical mapping session is well under 49.7 days, so this will not trigger in normal
use. However, a node that connects, disconnects, and reconnects to a robot that has been
running for weeks could encounter `_first_timestamp_ms` near the end of the uint32 range.

**Fix:** Apply uint32 modular arithmetic to the subtraction:

```python
UINT32_MAX = (1 << 32)

def _firmware_delta_ns(self, current_ms: int) -> int:
    """Compute nanoseconds since epoch, handling uint32 wraparound."""
    assert self._first_timestamp_ms is not None
    delta_ms = (current_ms - self._first_timestamp_ms) % UINT32_MAX
    return delta_ms * 1_000_000
```

Then:
```python
delta_ns = self._firmware_delta_ns(sd.timestamp_ms)
stamp_ns  = self._epoch_base_ns + delta_ns
```

---

### CR-03: Same uint32 Wrap Bug in `dt` for Odom Twist Velocity

**File:** `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py:307`

**Issue:** The twist velocity `dt` uses the same unguarded subtraction:

```python
_dt = (sd.timestamp_ms - self._prev_timestamp_ms) / 1000.0
```

On the frame immediately after a uint32 wrap, `_dt ≈ −4 294 967` seconds (instead of
~0.05 s). The guard `if _dt > 0.0` will catch this and publish `_odom_vx = 0` and
`_odom_wz = 0` for that one frame — so this does not produce wildly wrong velocities.
However, it means one frame of twist data is zeroed out silently without any log
message, which could be confusing during post-hoc bag analysis.

**Fix:** Apply the same modular arithmetic as CR-02:

```python
_dt = ((sd.timestamp_ms - self._prev_timestamp_ms) % UINT32_MAX) / 1000.0
```

---

## Warnings

### WR-01: Race Condition in `_cmd_reset_odom_callback` Can Permanently Kill the Reader Thread

**File:** `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py:557-575`

**Issue:** `_cmd_reset_odom_callback` runs on the ROS2 spin thread and writes shared
mutable state (`_enc_left_prev`, `_enc_right_prev`, `_first_timestamp_ms`,
`_prev_timestamp_ms`, `_x`, `_y`, `_theta`) with no lock. The reader thread reads and
writes the same state from `_handle_sensor_data`. The GIL ensures individual Python
attribute assignments are atomic, but the compound check-then-use pattern across lines
290–297 is not:

```python
# Line 290 — reader thread: checks None
if self._enc_left_prev is None:
    self._enc_left_prev = sd.encoder_left_cumulative   # seed
else:
    # Line 297 — spin thread can set _enc_left_prev = None HERE
    (self._x, ...) = self._compute_odometry(...)
```

Inside `_compute_odometry` (line 527):
```python
assert self._enc_left_prev is not None   # FIRES if spin thread reset between check and here
```

`AssertionError` is not caught by the `except (ValueError, struct.error)` handler in
`_handle_sensor_data`, nor by the `except serial.SerialException` in `_serial_reader`.
It propagates to the top of the reader thread, killing it permanently. The node stays
alive (ROS2 spin continues), appears healthy, but publishes nothing. This is the same
outward symptom as CR-01, making it particularly hard to diagnose.

The race window is narrow (a few Python opcodes between the `None` check and the `assert`)
and requires a user-triggered odom reset to occur concurrently. It is not a theoretical
risk in production use but it is a real one.

**Fix:** Protect shared reset state with a threading lock:

```python
self._state_lock = threading.Lock()

def _cmd_reset_odom_callback(self, msg: Empty) -> None:
    wire = encode_cmd_reset_odom()
    with self._serial_lock:
        self._serial.write(wire)
    with self._state_lock:
        self._x = 0.0
        self._y = 0.0
        self._theta = 0.0
        self._enc_left_prev   = None
        self._enc_right_prev  = None
        self._prev_timestamp_ms  = None
        self._first_timestamp_ms = None

# In _handle_sensor_data, wrap all state reads/writes with the same lock.
```

A lighter alternative that avoids adding a lock throughout `_handle_sensor_data` is to
set a `_reset_pending` flag atomically (assignment is GIL-safe for simple bool), and have
the reader thread consume it at the top of each frame, resetting state on its own thread.

---

### WR-02: Test Suite Does Not Exercise the `_process_byte`/`_process_frame` Path

**File:** `ros2_ws/src/tumbller_hardware_interface/test/test_protocol.py`

**Issue:** Every test calls `parse_frame(wire[:-1])` directly, bypassing the
`_process_byte`/`_process_frame` byte-framing path in `serial_bridge_node`. This is why
the double-decode bug (CR-01) went undetected: the tests exercise the correct path
through `protocol.py` but never test how the node actually calls it. An integration test
that feeds raw wire bytes one-at-a-time through a test shim matching the node's framing
logic would have caught CR-01 immediately.

**Fix:** Add a framing integration test (no ROS2 runtime needed — the logic is pure Python):

```python
def test_framing_roundtrip_via_process_byte() -> None:
    """Feed raw wire bytes through the framing path and confirm frame recovery."""
    from tumbller_hardware_interface.protocol import (
        build_frame, parse_frame, MSG_CMD_VELOCITY, encode_cmd_velocity
    )
    import struct

    wire = encode_cmd_velocity(1000, 500)  # ends with 0x00 delimiter

    # Simulate _process_byte / _process_frame logic
    rx_buf = bytearray()
    recovered = None
    for b in wire:
        if b != 0x00:
            rx_buf.append(b)
        else:
            if rx_buf:
                result = parse_frame(bytes(rx_buf))  # correct path
                if result is not None:
                    recovered = result
            rx_buf.clear()

    assert recovered is not None, "Frame not recovered through byte-by-byte path"
    msg_type, payload = recovered
    assert msg_type == MSG_CMD_VELOCITY
    assert payload == struct.pack("<hh", 1000, 500)
```

---

## Info

### IN-01: `int()` Truncation in `encode_cmd_velocity` Should Use `round()`

**File:** `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py:551-552`

**Issue:** The conversion from m/s to mm/s uses truncation:

```python
linear_mm_s    = max(-32768, min(32767, int(linear_x  * 1000)))
angular_mrad_s = max(-32768, min(32767, int(angular_z * 1000)))
```

`int()` truncates toward zero, introducing a systematic negative bias for positive
velocities and positive bias for negative velocities. Example: `0.1499 m/s → 149 mm/s`
instead of `150 mm/s`. The effect is below the motor control noise floor (~1 mm/s error
against a 50 mm/s threshold) and does not cause incorrect behavior. However, `round()`
is semantically correct for unit conversion.

**Fix:**
```python
linear_mm_s    = max(-32768, min(32767, round(linear_x  * 1000)))
angular_mrad_s = max(-32768, min(32767, round(angular_z * 1000)))
```

---

### IN-02: Unused Import `cobs_decode` Should Be Removed After CR-01 Fix

**File:** `ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/serial_bridge_node.py:36`

**Issue:** Once CR-01 is fixed by removing the manual `cobs_decode` call from
`_process_frame`, the `cobs_decode` import in the node becomes unused. Leaving it
creates a false impression that the node does its own COBS decoding and may confuse
future readers about the decode architecture.

**Fix:** After applying CR-01 fix, remove `cobs_decode` from the import:

```python
from tumbller_hardware_interface.protocol import (
    MSG_HEARTBEAT,
    MSG_SENSOR_DATA,
    decode_sensor_data,
    encode_cmd_reset_odom,
    encode_cmd_velocity,
    parse_frame,
)
```

---

_Reviewed: 2026-06-08_
_Reviewer: Claude (gsd-code-reviewer)_
_Depth: deep_
