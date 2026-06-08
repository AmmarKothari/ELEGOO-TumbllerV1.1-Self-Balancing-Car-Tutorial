---
phase: "02-firmware-restore-protocol-extension"
plan: "02-01"
subsystem: firmware
requirements:
  - BALANCE-01
  - PROTO-01
files_modified:
  - firmware/include/protocol.h
  - firmware/src/protocol.cpp
  - firmware/src/main.cpp
  - firmware/platformio.ini  # deviation: required to fix stub-phase src_filter blocking link
decisions:
  - "Replaced deprecated src_filter = +<main.cpp> with build_src_filter = +<*.cpp> to include all firmware source files (balance.cpp, protocol.cpp, sensors.cpp). main.cpp.full is excluded naturally by the .full extension not matching *.cpp."
  - "platformio.ini not in plan's files_modified list — added because it was the direct cause of linker failure (all symbols from balance.cpp/sensors.cpp/protocol.cpp undefined). Anti-goals did not forbid it."
  - "Committed pre-existing uncommitted platformio.ini changes (board target nanoatmega328, upload_speed 115200, I2CDEV_BUILTIN_FASTWIRE) in the same commit as the src_filter fix since they are functionally coupled."
metrics:
  duration: "~10 minutes"
  completed: true
  tasks: 3
  files_changed: 4
---

## What Was Built

| Task | Action | Commit |
|------|--------|--------|
| 1: Extend protocol layer | Added MSG_CMD_VELOCITY (0x05), CMD_VELOCITY_PAYLOAD_LEN, CmdVelocityPayload struct, CMD_VEL_SPEED_SCALE / CMD_VEL_TURN_SCALE constants, updated proto_parse_frame signature and implementation | b1d5899 |
| 2: Restore main.cpp | Overwrote stub with full 291-line COBS firmware from main.cpp.full; wired CMD_VELOCITY dispatch with noInterrupts() guard | 10e1705 |
| 3: Compile verification + fix | Fixed build_src_filter in platformio.ini (stub-phase leftover excluded all source files); full firmware compiled SUCCESS | 7876c37 |

## Key Details

**Protocol extension (protocol.h / protocol.cpp):**
- `MSG_CMD_VELOCITY 0x05` and `CMD_VELOCITY_PAYLOAD_LEN 4` added after existing message ID block
- `CmdVelocityPayload { int16_t linear_mm_s; int16_t angular_mrad_s; } __attribute__((packed))` added after HeartbeatPayload
- Scale constants `CMD_VEL_SPEED_SCALE 10` and `CMD_VEL_TURN_SCALE 10` wrapped in `#ifndef` guards for Phase 5 tunability
- `proto_parse_frame` gains `CmdVelocityPayload* cmd_vel` as third parameter; new case handles payload_len guard and memcpy

**main.cpp restore:**
- `cp main.cpp.full main.cpp` — exact overwrite, no merging; MOTOR_ON_MS and the 5s kill timer are gone
- EDIT 1: `CmdVelocityPayload cmd_vel = {}` declared alongside `cmd_motion`; `proto_parse_frame` call updated to 3-param form
- EDIT 2: `MSG_CMD_VELOCITY` dispatch branch sets `setting_car_speed`, `setting_turn_speed`, `motion_mode` (STANDBY for zero velocity, FORWARD otherwise), and `function_mode = IDLE` inside a single `noInterrupts()` / `interrupts()` block

**platformio.ini fix (deviation from plan):**
- `src_filter = +<main.cpp>` was a stub-phase leftover that excluded balance.cpp, sensors.cpp, and protocol.cpp from the build — causing 30+ linker errors
- Replaced with `build_src_filter = +<*.cpp>` (also fixes the PlatformIO deprecation warning)
- `*.cpp` glob naturally excludes `main.cpp.full` — the reference file is preserved

## Verification Results

```
# MOTOR_ON_MS absent from all firmware sources:
PASS: zero hits

# MSG_CMD_VELOCITY present in each file:
firmware/include/protocol.h:1
firmware/src/protocol.cpp:2
firmware/src/main.cpp:1

# CmdVelocityPayload present in each file:
firmware/include/protocol.h:2
firmware/src/main.cpp:1
firmware/src/protocol.cpp:2

# CMD_VEL_SPEED_SCALE and CMD_VEL_TURN_SCALE in protocol.h:
4

# pio run -e nano328old:
[SUCCESS] RAM: 41.3% (845/2048 bytes), Flash: 50.9% (15626/30720 bytes)
All 4 TUs compiled: balance.cpp, main.cpp, protocol.cpp, sensors.cpp
One pre-existing warning: kp_turn defined but not used (balance.cpp) — not related to this phase
```

## Self-Check: PASSED

All plan success criteria met:
1. firmware/src/main.cpp contains full COBS implementation; MOTOR_ON_MS absent from all firmware files
2. pio run -e nano328old exits 0, zero errors
3. MSG_CMD_VELOCITY (0x05), CmdVelocityPayload, CMD_VEL_SPEED_SCALE, CMD_VEL_TURN_SCALE defined in protocol.h; parsed in proto_parse_frame; dispatched in processSerialByte with noInterrupts() guard
