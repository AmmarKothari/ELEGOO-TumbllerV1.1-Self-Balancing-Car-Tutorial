---
phase: 02-firmware-restore-protocol-extension
reviewed: 2026-06-08T06:06:48Z
depth: deep
files_reviewed: 4
files_reviewed_list:
  - firmware/include/protocol.h
  - firmware/src/protocol.cpp
  - firmware/src/main.cpp
  - firmware/platformio.ini
findings:
  critical: 0
  warning: 2
  info: 4
  total: 6
status: issues_found
---

# Phase 02: Code Review Report

**Reviewed:** 2026-06-08T06:06:48Z
**Depth:** deep (cross-file analysis including balance.cpp, sensors.cpp, balance.h, modes.h, sensors.h)
**Files Reviewed:** 4 (+ 5 supporting files for context)
**Status:** issues_found

## Summary

Phase 2 restored the full COBS firmware and added the `MSG_CMD_VELOCITY` (0x05) protocol message.
The COBS encode/decode implementation is correct. The CMD_VELOCITY dispatch is functionally sound:
`balanceCar()` **reads** `setting_car_speed` as a PID setpoint (it does not overwrite it in FORWARD
mode), so velocity commands persist across ISR ticks as intended. ISR safety for the new dispatch
path is correct: the `noInterrupts()`/`interrupts()` pair both guards atomicity and, because
avr-libc defines `cli()`/`sei()` with `"memory"` clobbers, provides a full compiler barrier at
all optimization levels. No MOTOR_ON_MS kill-timer remnant was found.

Two warnings were found: debug ASCII prints corrupt the binary COBS stream at boot, and integer
truncation in the CMD_VELOCITY scaler creates a ±9-unit dead zone. Four info items round out the
review. No critical issues — this code is safe to flash in Phase 5 once the warnings are resolved.

---

## Warnings

### WR-01: `Serial.println("DBG:...")` lines in `setup()` corrupt the COBS binary stream at startup

**File:** `firmware/src/main.cpp:231,234,242,245,252`

**Issue:**
Five `Serial.println()` calls emit ASCII text on the same UART used for the binary COBS protocol:

```
DBG:start\r\n
DBG:sensors\r\n
DBG:rgb\r\n
DBG:carinit\r\n
DBG:ready\r\n
```

These strings do not contain `0x00`, so the host-side COBS parser accumulates them into the
incoming buffer. When the first real COBS frame arrives and its trailing `0x00` delimiter appears,
the parser attempts to decode the concatenation of all the DBG text plus the COBS-encoded frame.
That combined buffer will fail COBS decode or fail the XOR checksum and be discarded. The host
resyncs after the second valid frame, but:

- At least one complete SENSOR_DATA frame (50 ms of state) is silently dropped at every power cycle.
- The DBG bytes extend the host's accumulated buffer, potentially pushing it past the serial
  bridge's own buffer limit and causing an extra flush/resync cycle.
- Production firmware should not emit ASCII on a binary channel.

**Fix:** Remove or conditionally compile out all five `Serial.println` calls. If startup
diagnostics are needed during development, guard them with a build flag:

```cpp
#ifdef TUMBLLER_DEBUG_SERIAL
    Serial.println("DBG:start");
#endif
```

Add `-DTUMBLLER_DEBUG_SERIAL` to a separate `[env:nano328old_debug]` build environment in
`platformio.ini`. Do not define it in the production environment.

---

### WR-02: Integer truncation in CMD_VELOCITY scaler creates a ±9-unit dead zone

**File:** `firmware/src/main.cpp:206-207`

**Issue:**
```cpp
setting_car_speed  = (int)(cmd_vel.linear_mm_s  / CMD_VEL_SPEED_SCALE);   // line 206
setting_turn_speed = (int)(cmd_vel.angular_mrad_s / CMD_VEL_TURN_SCALE);  // line 207
```

Both scale factors are 10 (integer). Integer division truncates toward zero, so any
`|linear_mm_s| <= 9` or `|angular_mrad_s| <= 9` silently produces `setting_car_speed = 0` or
`setting_turn_speed = 0`. A host commanding 5 mm/s receives the same PID setpoint as a stop
command. The truncation reduces the effective wire resolution from 1 mm/s to 10 mm/s per step,
rendering most of the `int16_t` range unusable for fine control.

Note: the `motion_mode = STANDBY` check on line 211 tests the raw wire values (before scaling),
so the mode selection is correct — the dead zone affects only the PID setpoints.

**Fix (two options):**

Option A — round to nearest using floating-point intermediate:
```cpp
setting_car_speed  = (int)((float)cmd_vel.linear_mm_s  / CMD_VEL_SPEED_SCALE + 0.5f);
setting_turn_speed = (int)((float)cmd_vel.angular_mrad_s / CMD_VEL_TURN_SCALE + 0.5f);
```
(Rounding for negative values also needs handling: use `roundf()` or the explicit
`(v >= 0) ? (int)(v + 0.5f) : -(int)(-v + 0.5f)` pattern.)

Option B — reduce scale factors to 1 during Phase 5 tuning. If the target PID setpoint units map
1:1 to mm/s, the dead zone disappears and the scale macro becomes a no-op until the tuned physical
mapping is known.

---

## Info

### IN-01: `CmdVelocityPayload` lacks a `static_assert` size check

**File:** `firmware/include/protocol.h:46-49`

**Issue:**
`SensorDataPayload` has `static_assert(sizeof(SensorDataPayload) == 40, ...)` on line 35, but
the new `CmdVelocityPayload` struct has no equivalent. The struct is `__attribute__((packed))`
with two `int16_t` fields and should be exactly 4 bytes; `CMD_VELOCITY_PAYLOAD_LEN` is also 4.
A `static_assert` would catch any future accidental padding or field-type change before the
build succeeds.

**Fix:**
```cpp
static_assert(sizeof(CmdVelocityPayload) == 4, "CmdVelocityPayload must be exactly 4 bytes");
```

Add it directly below the struct definition, following the same pattern as `SensorDataPayload`.

---

### IN-02: `proto_parse_frame` frame-length guard uses uint8 arithmetic that wraps for large `payload_len`

**File:** `firmware/src/protocol.cpp:157`

**Issue:**
```cpp
if ((uint8_t)(2u + payload_len + 1u) != raw_len) return 0x00;
```

`payload_len` is `uint8_t`. For `payload_len >= 253`, the sum `2 + payload_len + 1` exceeds 255
and wraps in uint8, yielding values 0, 1, or 2. In practice this cannot accept a malformed frame
because `raw_len` here is bounded to [3, 44] by the prior `raw_len < 3` guard and the fixed
`decoded[]` buffer size — so wrapped values (0–2) never equal a valid `raw_len`. The guard
accidentally rejects correctly. However, the intent is clearly to compare declared vs. actual
frame length, and the wrapping makes it logically incorrect for any `payload_len >= 253`.

**Fix:** Widen the arithmetic:
```cpp
if ((uint16_t)payload_len + 3u != (uint16_t)raw_len) return 0x00;
```

---

### IN-03: `CMD_VELOCITY` sets `motion_mode = FORWARD` for pure-rotation commands

**File:** `firmware/src/main.cpp:211-213`

**Issue:**
```cpp
motion_mode = (cmd_vel.linear_mm_s == 0 && cmd_vel.angular_mrad_s == 0)
              ? STANDBY : FORWARD;
```

When `linear_mm_s == 0` but `angular_mrad_s != 0` (pure in-place rotation), `motion_mode` is set
to `FORWARD`. The ISR does not gate rotation on `motion_mode`; it uses `setting_turn_speed`
directly (`balance.cpp:195`), so the robot will rotate correctly. However, telemetry will report
`FORWARD` while the robot is turning in place — misleading for any diagnostic or logging consumer.

This is not a runtime bug. Deferred to Phase 5 tuning.

**Fix (optional):** Use a dedicated mode or `BLUETOOTH` to signal velocity-controlled operation:
```cpp
motion_mode = (cmd_vel.linear_mm_s == 0 && cmd_vel.angular_mrad_s == 0)
              ? STANDBY : BLUETOOTH;   // BLUETOOTH = 4 in FUNCTION_MODE; or add VELOCITY_CTRL
```
Alternatively, add `VELOCITY_CTRL = 7` to the `MOTION_MODE` enum to make the distinction explicit.

---

### IN-04: Buffer-full reset may consume a valid 0x00 delimiter

**File:** `firmware/src/main.cpp:162-176`

**Issue:**
The byte is stored into `rx_buf` at line 163 before the overflow check at line 172. When
`rx_idx` reaches 47 (the buffer size), the overflow check resets `rx_idx = 0` and returns before
the `if (b == 0x00)` branch at line 178 is evaluated. If that 47th byte is a frame delimiter, it
is consumed without triggering frame dispatch, delaying resync by one additional frame.

In practice this cannot occur: legitimate frames are at most 45 COBS bytes + 1 delimiter = 46
bytes, so `rx_idx` can only reach 47 on garbage input. The path is a noise guard, not a protocol
path. No functional impact, but the code comment should document this bound.

**Fix (documentation only):**
```cpp
// rx_buf is PROTO_MAX_WIRE_FRAME+2 = 47 bytes.
// Valid frames are at most 45 COBS bytes + 1 delimiter = 46 bytes total,
// so rx_idx == 47 can only be reached on noise/garbage input.
```

---

_Reviewed: 2026-06-08T06:06:48Z_
_Reviewer: Claude (gsd-code-reviewer)_
_Depth: deep_
