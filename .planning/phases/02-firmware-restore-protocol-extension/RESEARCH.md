# Phase 2 Research: Firmware Restore & Protocol Extension

**Researched:** 2026-06-07
**Domain:** ATmega328P firmware, COBS binary protocol, PID setpoint injection
**Confidence:** HIGH (all findings from direct source-file inspection)

---

<user_constraints>
## User Constraints (from CONTEXT.md)

### Locked Decisions
- `main.cpp` must be replaced with the full COBS implementation from `main.cpp.full`
- `MOTOR_ON_MS` 5-second kill timer must be removed (prevents any run longer than 5s)
- `CMD_VELOCITY` message ID: 0x05 (next available after 0x04 HEARTBEAT)
- `CMD_VELOCITY` payload: int16 linear_mm_s (mm/s, signed) + int16 angular_mrad_s (mrad/s, signed) = 4 bytes
- The CMD_VELOCITY handler must feed into existing `KP_SPEED`/`KI_SPEED` speed loop setpoints
- The CMD_VELOCITY handler must feed into existing `KP_TURN`/`KD_TURN` turn loop setpoints

### Claude's Discretion
- Variable naming, exact injection point in the speed/turn loop
- Whether to keep CMD_MOTION (legacy) alongside CMD_VELOCITY or deprecate it
- Exact type of the CMD_VELOCITY speed/turn state variables (float vs int16)

### Deferred Ideas (OUT OF SCOPE)
- PID calibration of angle_zero (needs physical robot, Phase 5)
- Motor/encoder sign verification (needs physical robot, Phase 5)
- HC-05 Bluetooth bringup (Phase 5)
- Actually flashing to hardware (Phase 5)
</user_constraints>

---

## Summary

The current `firmware/src/main.cpp` is a self-contained sign-test stub with no COBS framing, no protocol headers, and a `MOTOR_ON_MS` 5-second kill timer baked in. The real firmware lives in `firmware/src/main.cpp.full` and is complete: it has a full COBS RX state machine, all sensor integrations, heartbeat/telemetry TX, and the proper modular header includes. MOTOR_ON_MS does not exist in `balance.cpp` or `protocol.cpp` — it is defined only in the stub `main.cpp` and will disappear entirely when main.cpp is replaced. Adding CMD_VELOCITY requires: one new `#define` and one new struct in `protocol.h`; one new `case` in `proto_parse_frame()` in `protocol.cpp`; and one new dispatch block in `processSerialByte()` in `main.cpp.full` (which becomes `main.cpp`).

---

## Findings

### main.cpp Current vs Full

**Current stub (`firmware/src/main.cpp`):**
- 196-line self-contained file with no `#include "protocol.h"`, no `#include "balance.h"`, no sensors, no COBS
- Defines its own `MPU6050`, `KalmanFilter`, `balanceISR()` inline — completely parallel to balance.cpp
- Has `#define MOTOR_ON_MS 5000` on line 24 and uses it as a kill timer: `bool timed_out = (millis() - g_start_ms) > MOTOR_ON_MS;` (line 122)
- `loop()` outputs human-readable text (`angle=`, `cmd=`, `spd=`) on Serial at 200 ms intervals — no COBS output whatsoever
- This file cannot be used for Nav2: it has no CMD_MOTION handler, no binary protocol, no sensor telemetry

**Full firmware (`firmware/src/main.cpp.full`):**
- 291 lines; includes `protocol.h`, `balance.h`, `sensors.h`, `modes.h`, `pins.h`, `PinChangeInt.h`, `Adafruit_NeoPixel`
- Relies on `balanceCar()` ISR from `balance.cpp` and `carInitialize()`/`carCalibrate()` from `balance.cpp`
- Has a proper COBS RX state machine in `processSerialByte()` (lines 160–210)
- Sends SENSOR_DATA at 50 ms intervals (20 Hz) and HEARTBEAT at 1000 ms (1 Hz)
- **No `MOTOR_ON_MS` anywhere** — the kill timer is wholly a stub artifact

**Conclusion:** The replacement is a full overwrite of `main.cpp` with the content of `main.cpp.full`. No merging is required. The stub's unique content (kill timer, inline PID) is intentionally discarded.

### MOTOR_ON_MS Kill Timer

**Location:** `firmware/src/main.cpp`, line 24 (`#define MOTOR_ON_MS 5000`) and line 122–132 (usage in `balanceISR()`).

**How it works in the stub:** `g_start_ms` is set to `millis()` at the end of `setup()`. Inside `balanceISR()`, `bool timed_out = (millis() - g_start_ms) > MOTOR_ON_MS;`. If timed out OR fallen, sets `g_fallen = true`, calls `setMotors(0)`, and returns. After 5 seconds the motors are permanently killed until reboot.

**How to remove:** Replace `main.cpp` with `main.cpp.full`. MOTOR_ON_MS does not appear in any other file. Verified by inspection:
- `firmware/src/balance.cpp` — not present
- `firmware/src/protocol.cpp` — not present
- `firmware/src/sensors.cpp` — not present
- `firmware/include/balance.h` — not present
- `firmware/include/protocol.h` — not present

**Action:** Zero changes needed beyond the file replacement. No grep-and-delete step required.

### CMD_VELOCITY Integration Point

The speed and turn setpoint injection variables are declared in `balance.h` (lines 60–61) and defined in `balance.cpp` (lines 43–44):

```c
// balance.h — extern declarations
extern volatile int setting_car_speed;
extern volatile int setting_turn_speed;

// balance.cpp — definitions
volatile int setting_car_speed  = 0;
volatile int setting_turn_speed = 0;
```

**How the speed loop uses `setting_car_speed`** (balance.cpp, line 189):
```c
car_speed_integeral += speed_filter - (float)setting_car_speed;
```
The integrator accumulates `(measured_speed - setpoint)`. A positive `setting_car_speed` target pushes the robot to accelerate forward. Units are encoder counts per 40 ms speed-loop period.

**How the turn loop uses `setting_turn_speed`** (balance.cpp, line 195):
```c
rotation_control_output = (float)setting_turn_speed + kd_turn * kalmanfilter.Gyro_z;
```
`setting_turn_speed` is a direct additive feed-forward to the rotation output.

**CMD_VELOCITY handler must:**
1. Receive `linear_mm_s` (int16) and `angular_mrad_s` (int16) from the 4-byte payload
2. Scale `linear_mm_s` to encoder-counts-per-40ms units and write to `setting_car_speed` under `noInterrupts()`
3. Scale `angular_mrad_s` to PWM-compatible turn units and write to `setting_turn_speed` under `noInterrupts()`

**Scaling (Claude's discretion):** The existing CMD_MOTION handler in `main.cpp.full` sets `motion_mode` and `function_mode`, not `setting_car_speed`/`setting_turn_speed` directly. The speed/turn setpoints are currently populated by the autonomous function modes (follow, obstacle) or left at zero for STANDBY. CMD_VELOCITY will be the first direct setpoint writer from the host. A reasonable starting scale: `setting_car_speed = linear_mm_s / 10` (roughly maps ±100 mm/s to ±10 counts/period). Final values need hardware tuning (Phase 5), so the planner should use a commented constant.

### Protocol Structure

**Existing message IDs (`include/protocol.h`, lines 6–9):**
| ID | Name | Direction | Payload |
|----|------|-----------|---------|
| 0x01 | `MSG_SENSOR_DATA` | fw→host | 40 bytes |
| 0x02 | `MSG_CMD_MOTION` | host→fw | 2 bytes |
| 0x03 | `MSG_CMD_RESET_ODOM` | host→fw | 0 bytes |
| 0x04 | `MSG_HEARTBEAT` | fw→host | 4 bytes |

**What to add in `protocol.h`:**
1. `#define MSG_CMD_VELOCITY   0x05` (after line 9)
2. `#define CMD_VELOCITY_PAYLOAD_LEN  4` (after line 13)
3. New struct (after `CmdMotionPayload`):
   ```c
   struct CmdVelocityPayload {
       int16_t linear_mm_s;
       int16_t angular_mrad_s;
   } __attribute__((packed));
   ```

**What to add in `protocol.cpp` — `proto_parse_frame()`:**
- The function signature currently outputs only `CmdMotionPayload* cmd_motion` and `uint8_t* reset_odom`
- Two options (Claude's discretion):
  - **Option A:** Add `CmdVelocityPayload* cmd_vel` parameter to `proto_parse_frame()` — requires updating all call sites
  - **Option B:** Have `proto_parse_frame()` return `MSG_CMD_VELOCITY` and let the caller re-parse the payload pointer — the `payload` pointer is locally scoped but the raw buffer is available in `processSerialByte()`

  **Recommended (Option A):** Add `CmdVelocityPayload* cmd_vel` to the signature. There is exactly one call site: `processSerialByte()` in `main.cpp.full` (line 188). The signature change is clean and follows the existing pattern.

- New switch case in `proto_parse_frame()`:
  ```c
  case MSG_CMD_VELOCITY:
      if (payload_len < CMD_VELOCITY_PAYLOAD_LEN) return 0x00;
      memcpy(cmd_vel, payload, sizeof(CmdVelocityPayload));
      return MSG_CMD_VELOCITY;
  ```

**What to add in `main.cpp.full` (becomes `main.cpp`) — `processSerialByte()`:**
- Extend `proto_parse_frame()` call to include `&cmd_vel`
- Add dispatch block for `MSG_CMD_VELOCITY`:
  ```c
  } else if (result == MSG_CMD_VELOCITY) {
      noInterrupts();
      setting_car_speed  = (int)(cmd_vel.linear_mm_s  / SPEED_SCALE);
      setting_turn_speed = (int)(cmd_vel.angular_mrad_s / TURN_SCALE);
      interrupts();
      frame_processed = true;
  }
  ```

**`PROTO_MAX_RAW_FRAME` note:** Currently 43 (for 40-byte SENSOR_DATA payload). CMD_VELOCITY raw frame is 7 bytes (1 type + 1 len + 4 payload + 1 checksum). No changes to `PROTO_MAX_RAW_FRAME` or `PROTO_MAX_WIRE_FRAME` needed — both accommodate it.

### Build Target

PlatformIO environment name: **`nano328old`**

Compile check command (no hardware needed):
```bash
cd /home/ammar/projects/ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial/firmware && pio run -e nano328old
```

The `platformio.ini` has `src_filter = +<main.cpp>` — this is already correct; it will compile the replaced `main.cpp`.

`main.cpp.full` is not compiled by PlatformIO (it has the `.full` extension, not `.cpp` in the src filter). This is intentional — it is storage for the real firmware alongside the stub.

Note: `main.cpp.full` includes `PinChangeInt.h` and `Adafruit_NeoPixel.h`. Both are declared in `lib_deps` (`adafruit/Adafruit NeoPixel @ ^1.12.3`) or vendored in `lib/` (PinChangeInt). The build will find them. `sensors.h` is referenced and `sensors.cpp` exists in `firmware/src/` — it will be compiled automatically by PlatformIO's src directory sweep.

### Risks & Uncertainties

**1. `processSerialByte()` signature change propagation**
Extending `proto_parse_frame()` to accept a `CmdVelocityPayload*` parameter requires updating the call site. There is exactly one call site (`main.cpp.full` line 188). Low risk; straightforward change.

**2. Speed/turn scaling constants**
`setting_car_speed` and `setting_turn_speed` are `volatile int` in encoder-count and PWM units respectively. The correct scale factors from mm/s and mrad/s can only be verified on hardware. The planner must include clearly named `#define` constants (e.g., `CMD_VEL_SPEED_SCALE` and `CMD_VEL_TURN_SCALE`) that can be tuned in Phase 5 without changing the protocol logic.

**3. Motion mode interaction with CMD_VELOCITY**
When CMD_VELOCITY is received, `motion_mode` should be set to `FORWARD` or `STANDBY` depending on whether `linear_mm_s` is non-zero, to allow the balance ISR's fall-detection gate to pass. Currently, `motion_mode == STOP` causes `balanceCar()` to zero the setpoints and call `carStop()` (balance.cpp lines 217–221). If CMD_VELOCITY arrives while `motion_mode == STOP`, the setpoints will be written but immediately overridden in the ISR. The handler should also set `motion_mode = (linear_mm_s == 0 && angular_mrad_s == 0) ? STANDBY : FORWARD` to enable the motors. This also requires `function_mode = IDLE` to prevent autonomous modes from overriding the setpoint.

**4. `noInterrupts()` guard is sufficient for `setting_car_speed`/`setting_turn_speed`**
These are `volatile int` (2 bytes on AVR), written from `loop()` (main context) and read from `balanceCar()` ISR context. A `noInterrupts()` / `interrupts()` guard around the write is both necessary and sufficient — no additional synchronization needed. This matches the existing pattern for `encoder_left_cumulative` and `motion_mode` resets.

**5. No `sei()` risk in this phase**
The warning in CLAUDE.md about `sei()` inside the ISR applies only to `balanceCar()` in `balance.cpp`. This phase does not touch `balance.cpp`. The `processSerialByte()` RX handler runs in `loop()` (main context), not inside an ISR, so there is no re-entrancy risk.

**6. `main.cpp.full` telemetry interval is 50 ms (not 20 Hz / 50 ms = correct)**
The stub's `loop()` printed at 200 ms. `main.cpp.full` transmits SENSOR_DATA every 50 ms (`if (now - last_sensor_tx_ms >= 50)`). This is 20 Hz — consistent with the protocol spec in CLAUDE.md. No discrepancy.

---

## Implementation Guidance

**Step 1 — Replace main.cpp (BALANCE-01, part 1)**
Copy the content of `firmware/src/main.cpp.full` to `firmware/src/main.cpp`. This is a full file replacement, not a merge. The stub is discarded entirely.

**Step 2 — MOTOR_ON_MS removal (BALANCE-01, part 2)**
MOTOR_ON_MS does not exist in `main.cpp.full`. Completion of Step 1 is sufficient. No additional edits required.

**Step 3 — Add CMD_VELOCITY ID and struct to protocol.h (PROTO-01, part 1)**
- Add `#define MSG_CMD_VELOCITY   0x05` after existing message ID defines
- Add `#define CMD_VELOCITY_PAYLOAD_LEN  4` after existing payload length defines
- Add `CmdVelocityPayload` struct (2× int16, packed)
- Add `extern` function declaration for `proto_parse_frame` with updated signature (or keep old signature and add a separate parse helper — both are valid, see Risks section)

**Step 4 — Add CMD_VELOCITY parse case to protocol.cpp (PROTO-01, part 2)**
- Update `proto_parse_frame()` signature to include `CmdVelocityPayload* cmd_vel`
- Add `case MSG_CMD_VELOCITY:` to the switch statement
- No changes to `cobs_encode`, `cobs_decode`, `proto_build_sensor_data`, or `proto_build_heartbeat`

**Step 5 — Add CMD_VELOCITY dispatch in main.cpp (PROTO-01, part 3)**
- In `processSerialByte()`, add `CmdVelocityPayload cmd_vel = {};` alongside the existing `CmdMotionPayload cmd_motion = {};`
- Pass `&cmd_vel` to the updated `proto_parse_frame()` call
- Add dispatch block for `MSG_CMD_VELOCITY` that:
  1. Writes scaled values to `setting_car_speed` and `setting_turn_speed` under `noInterrupts()`
  2. Sets `motion_mode` and `function_mode` appropriately under the same guard

**Step 6 — Compile check**
```bash
cd /home/ammar/projects/ELEGOO-TumbllerV1.1-Self-Balancing-Car-Tutorial/firmware && pio run -e nano328old
```
Expected: zero errors, zero warnings (or only pre-existing warnings from vendored libraries). This is the primary verifiable success criterion for this phase without hardware.

---

## Package Legitimacy Audit

Not applicable — this phase installs no new packages. All dependencies (PlatformIO, vendored libraries in `lib/`, `adafruit/Adafruit NeoPixel`) were established in Phase 1.

---

## Assumptions Log

| # | Claim | Section | Risk if Wrong |
|---|-------|---------|---------------|
| A1 | Scale factor `setting_car_speed = linear_mm_s / 10` is a reasonable starting default | CMD_VELOCITY Integration Point | Robot may not move or may be unstable; correctable in Phase 5 with hardware |
| A2 | CMD_MOTION should be kept (not deprecated) for teleop compatibility | Protocol Structure | No functional risk — CMD_MOTION removal would break teleop; keeping it is safe |

---

## Sources

All findings are from direct inspection of source files in the repository. No external documentation was consulted because all required information was present in the codebase.

- `firmware/src/main.cpp` — current stub; inspected fully [VERIFIED: codebase]
- `firmware/src/main.cpp.full` — full firmware; inspected fully [VERIFIED: codebase]
- `firmware/include/protocol.h` — message IDs, structs [VERIFIED: codebase]
- `firmware/src/protocol.cpp` — COBS encode/decode, frame parse [VERIFIED: codebase]
- `firmware/include/balance.h` — extern declarations for setpoint variables [VERIFIED: codebase]
- `firmware/src/balance.cpp` — setpoint usage in speed loop and turn loop [VERIFIED: codebase]
- `firmware/platformio.ini` — build environment name [VERIFIED: codebase]
- `firmware/include/modes.h` — MOTION_MODE enum values [VERIFIED: codebase]
