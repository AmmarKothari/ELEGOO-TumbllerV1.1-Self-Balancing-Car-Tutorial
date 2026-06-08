# Phase 2: Firmware Restore & Protocol Extension - Context

**Gathered:** 2026-06-08
**Status:** Ready for planning
**Mode:** Auto-generated (--auto mode; firmware/protocol phase — concrete requirements fully specified in ROADMAP.md and REQUIREMENTS.md)

<domain>
## Phase Boundary

Restore the full COBS-speaking firmware and extend the binary protocol with a continuous-velocity command for Nav2 control.

**BALANCE-01:** Replace the current sign-test stub `main.cpp` with the full COBS firmware from `main.cpp.full`. Remove the `MOTOR_ON_MS` 5-second kill timer.

**PROTO-01:** Add a new `CMD_VELOCITY` protocol message (ID 0x05, int16 linear + int16 angular velocities) to replace bang-bang motion modes for Nav2 continuous-velocity control.

This phase does NOT tune PID constants (hardware required), does NOT flash firmware (hardware required), and does NOT modify the ROS2 workspace.

Phase boundary:
- IN SCOPE: firmware/src/main.cpp (replace with main.cpp.full content, remove MOTOR_ON_MS), include/protocol.h (add CMD_VELOCITY struct and ID), firmware/src/protocol.cpp (add CMD_VELOCITY parser)
- OUT OF SCOPE: balance.cpp PID tuning, sensor calibration, flashing, ROS2 workspace

</domain>

<decisions>
## Implementation Decisions

### Locked
- `main.cpp` must be replaced with the full COBS implementation from `main.cpp.full`
- `MOTOR_ON_MS` 5-second kill timer must be removed (prevents any run longer than 5s)
- `CMD_VELOCITY` message ID: 0x05 (next available after 0x04 HEARTBEAT)
- `CMD_VELOCITY` payload: int16 linear_mm_s (mm/s, signed) + int16 angular_mrad_s (mrad/s, signed) = 4 bytes
- The CMD_VELOCITY handler must feed into existing `KP_SPEED`/`KI_SPEED` speed loop setpoints (the speed loop already accepts setpoints — this is the correct injection point)
- The CMD_VELOCITY handler must feed into existing `KP_TURN`/`KD_TURN` turn loop setpoints

### Claude's Discretion
- Variable naming, exact injection point in the speed/turn loop
- Whether to keep CMD_MOTION (legacy) alongside CMD_VELOCITY or deprecate it
- Exact type of the CMD_VELOCITY speed/turn state variables (float vs int16)

</decisions>

<code_context>
## Existing Code Insights

### Critical Files
- `firmware/src/main.cpp` — CURRENTLY A SIGN-TEST STUB (not COBS firmware). Must be replaced entirely with content from `firmware/src/main.cpp.full`
- `firmware/src/main.cpp.full` — The real full COBS firmware (committed alongside stub). Content to copy to main.cpp
- `include/protocol.h` — Wire structs and message IDs; add `CMD_VELOCITY` struct and `MSG_CMD_VELOCITY = 0x05`
- `firmware/src/protocol.cpp` — COBS encode/decode, frame build/parse; add CMD_VELOCITY parse case
- `include/balance.h` — PID tuning macros, extern declarations; `speed_setpoint` and `turn_setpoint` are the injection points for CMD_VELOCITY

### The MOTOR_ON_MS Kill Timer
The `MOTOR_ON_MS` constant (likely in balance.cpp or main.cpp) arms a timer that kills the motors after ~5 seconds to prevent damage during testing. It must be removed before Nav2 can drive continuous runs.

### Existing Protocol Messages
- 0x01 SENSOR_DATA (fw→host, 40 bytes)
- 0x02 CMD_MOTION (host→fw, 2 bytes — bang-bang modes, keep for teleop compatibility)
- 0x03 CMD_RESET_ODOM (host→fw, 0 bytes)
- 0x04 HEARTBEAT (fw→host, 4 bytes)
- 0x05 CMD_VELOCITY (NEW — host→fw, 4 bytes: int16 linear_mm_s + int16 angular_mrad_s)

### Integration Points
- After adding CMD_VELOCITY, the ROS2 serial_bridge_node.py needs a matching sender (Phase 3 PROTO-02 handles this — NOT Phase 2's responsibility)

</code_context>

<specifics>
## Specific Ideas

- Read main.cpp.full before planning to understand what serial RX state machine changes are needed
- The CMD_VELOCITY case in the RX state machine follows the same pattern as CMD_MOTION (2-byte payload) but with 4-byte payload (two int16)
- Scale factor: Nav2 publishes m/s; firmware works in mm/s internally. Bridge will handle conversion (Phase 3), so firmware just stores raw int16 values
- Compile check: `cd firmware && pio run -e nano328old` must succeed with zero errors — this is the primary verifiable success criterion without hardware

</specifics>

<deferred>
## Deferred Ideas

- PID calibration of angle_zero (needs physical robot, Phase 5)
- Motor/encoder sign verification (needs physical robot, Phase 5)
- HC-05 Bluetooth bringup (Phase 5)
- Actually flashing to hardware (Phase 5)

</deferred>
