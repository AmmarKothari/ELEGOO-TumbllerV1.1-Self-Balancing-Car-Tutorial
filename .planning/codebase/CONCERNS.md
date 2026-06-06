# CONCERNS
_Last updated: 2026-06-05_

## Summary

The firmware is currently in a stripped-down diagnostic/sign-verification state — the working COBS binary protocol, IR/ultrasonic sensors, Bluetooth motion commands, RGB LED, and all multi-mode autonomous behaviours have been removed from `firmware/src/main.cpp`. This means the running firmware does **not** match the protocol the ROS2 `serial_bridge_node` expects, making the hardware pipeline non-functional in its current form. Additionally, several in-progress changes across Docker, Makefile, and the sim node are uncommitted and interdependent, creating a fragile mid-refactor state.

---

## Critical Concerns

### Firmware stripped to bare balance test — binary protocol not present

- **Issue:** `firmware/src/main.cpp` (working tree) is a minimalist motor sign-test sketch. It does not include `protocol.h`, does not transmit SENSOR_DATA/HEARTBEAT COBS frames, does not parse CMD_MOTION or CMD_RESET_ODOM, and has no serial RX state machine.
- **Files:** `firmware/src/main.cpp`, `firmware/src/main.cpp.full`
- **Impact:** `serial_bridge_node.py` will receive only plain-text lines (`angle=... cmd=... spd=...`) instead of COBS frames. The entire ROS2 pipeline (odometry, IMU, LaserScan, SLAM) is non-functional against real hardware until the protocol firmware is restored. `firmware/src/main.cpp.full` appears to be the preserved full implementation (291 lines) but is excluded from the build via `src_filter = +<main.cpp>` in `platformio.ini`.
- **Fix:** Rename/restore `main.cpp.full` as `main.cpp` (or revert the working-tree changes) once the motor sign and balance gains are verified.

### MOTOR_ON_MS 5-second kill window never resets

- **Issue:** `balanceISR()` sets `g_fallen = true` and stops motors permanently after `(millis() - g_start_ms) > MOTOR_ON_MS` (5 000 ms). There is no mechanism in `loop()` to reset `g_start_ms` or `g_fallen`, so the robot can only run for 5 seconds per power cycle.
- **Files:** `firmware/src/main.cpp` lines 122–132
- **Impact:** Intentional for a sign test but catastrophically wrong for a mapping platform. Any code promoting this firmware to production must remove or reset the time-box.

### I2C blocking calls inside 5 ms ISR

- **Issue:** `mpu.getMotion6()` performs an I2C read (blocking, up to ~400 µs at 400 kHz) inside `balanceISR()`. If the I2C bus stalls (clock stretching, NACK, bus contention), the ISR will overrun its 5 ms budget, causing missed ticks or stack corruption.
- **Files:** `firmware/src/main.cpp` line 83, `firmware/lib/I2Cdev/src/I2Cdev.h`
- **Impact:** Observed in the original balance.cpp design too, but the new `platformio.ini` adds `-DI2CDEV_IMPLEMENTATION=I2CDEV_BUILTIN_FASTWIRE` which overrides the header guard workaround (`#ifndef I2CDEV_IMPLEMENTATION`) added to `I2Cdev.h`. This could silently change bus behaviour if FASTWIRE is not correctly available.
- **Mitigation in place:** `I2Cdev.h` now wraps the `#define` in `#ifndef`, preventing double-definition. But FASTWIRE timeout behaviour is untested.

### platformio.ini board changed — bootloader mismatch risk

- **Issue:** `board` changed from `nanoatmega328old` (57 600 baud bootloader) to `nanoatmega328` (115 200 baud bootloader) and `upload_speed` from 57 600 to 115 200. The physical robot uses the old bootloader.
- **Files:** `firmware/platformio.ini`
- **Impact:** Flashing will fail silently or corrupt the device if the physical Arduino Nano still has the old bootloader. `scripts/flash.sh` wraps the upload step, but if it does not compensate for bootloader type, the change will brick the upload cycle.
- **Fix:** Confirm physical bootloader version before committing; restore `nanoatmega328old` / 57600 if old bootloader is present.

### `enc_left_count` / `enc_right_count` — non-atomic 8-bit read on AVR

- **Issue:** `balanceISR()` reads and zeroes `enc_left_count` and `enc_right_count` with two separate instructions (`uint8_t l = enc_left_count; enc_left_count = 0;`). On AVR this is safe only because the ISR runs with interrupts disabled (MsTimer2 disables them). However, `encoderLeft()` is attached to INT0, which can fire during the main ISR if global interrupts are re-enabled inside any called function. `mpu.getMotion6()` (via I2Cdev) calls `Wire.endTransmission()`, which internally may call `sei()` on timeout paths in some I2Cdev versions.
- **Files:** `firmware/src/main.cpp` lines 74–75, `firmware/lib/I2Cdev/src/I2Cdev.cpp`
- **Impact:** Potential encoder count corruption / lost counts under I2C timeout conditions.

---

## Known Issues

### No TODO/FIXME markers found in source

A grep of `firmware/src/`, `firmware/include/`, and `ros2_ws/src/` found no `TODO`, `FIXME`, `HACK`, or `XXX` comments. Concerns are implicit in code structure rather than annotated.

### Turn control removed from in-progress firmware

- **Issue:** The working-tree `main.cpp` has no turn PID, no yaw control, and no CMD_MOTION receiver. The robot can only drive straight (or fall over). This is expected for a PID sign-test phase but needs to be resolved before mapping runs.
- **Files:** `firmware/src/main.cpp`

### `angle_zero` is hardcoded to 0.0 — no auto-calibration

- **Issue:** `ANGLE_ZERO = 0.0f` assumes perfect mechanical balance. The original `carCalibrate()` call (present in `main.cpp.full`) measured the actual balance point. The current stripped firmware removed this.
- **Files:** `firmware/src/main.cpp` line 19
- **Impact:** Robot will drive forward or backward at rest unless physical tilt coincidentally equals 0°.

### `kalman.gyro_z_bias` calibrated but `gz` not used

- **Issue:** `setup()` calibrates `kalman.gyro_z_bias` from 100 samples, but `KalmanFilter::Angle()` only uses `gx` for the tilt axis. `gz` is passed but likely unused in the Kalman update, making the z-bias calibration dead code.
- **Files:** `firmware/src/main.cpp` lines 161–170

### `sim_bridge_node.py` path trail uses Python list slice for capping

- **Issue:** `self._path_poses = self._path_poses[-_PATH_MAX_POSES:]` creates a new list every tick at the cap threshold, producing GC pressure at 20 Hz in Python.
- **Files:** `ros2_ws/src/tumbller_sim/tumbller_sim/sim_bridge_node.py` line approx. 468
- **Impact:** Minor; use `collections.deque(maxlen=500)` for O(1) rotation.

---

## Modified / In-Progress Files

All files below have uncommitted working-tree changes.

### `firmware/src/main.cpp` — stripped to motor sign-test (CRITICAL)
The full production firmware (`main.cpp.full`, preserved alongside) has been replaced by a 197-line diagnostic sketch that only runs balance+speed loops for 5 seconds and prints human-readable serial output. COBS protocol, sensors, Bluetooth, RGB LED, and motion modes are all absent. This is clearly a temporary state for PID sign verification.

### `firmware/src/main.cpp.full` — untracked reference copy
The original full firmware preserved as a parallel file. Not compiled (`src_filter = +<main.cpp>` excludes it). Serves as the restore target once sign testing is complete.

### `firmware/platformio.ini` — board/bootloader + build flags changed
Switched board from `nanoatmega328old` to `nanoatmega328`, upload speed from 57 600 to 115 200, added `src_filter` to exclude `main.cpp.full`, and added `-DI2CDEV_IMPLEMENTATION=I2CDEV_BUILTIN_FASTWIRE`. This is a potentially breaking change if the physical device has the old bootloader.

### `firmware/lib/I2Cdev/src/I2Cdev.h` — guard added around `I2CDEV_IMPLEMENTATION`
Wrapped the hardcoded `#define I2CDEV_IMPLEMENTATION I2CDEV_ARDUINO_WIRE` in `#ifndef` so the build-flag override from `platformio.ini` takes effect. Vendor file modification; will be lost if the library is updated.

### `firmware/src/sensors.cpp` — single line added (unreviewed)
One-line change; exact content not examined. Low risk but should be reviewed before restoring full firmware.

### `Makefile` — workflow shifted to Docker-first
`flash` now calls `scripts/flash.sh` instead of `pio run ... -t upload`. `monitor` delegates to `scripts/serial_monitor.py`. `run`, `slam`, `drive` now launch via `docker run` rather than sourcing the local workspace. `record` still sources local workspace (`ros2_ws/install/setup.bash`), creating an inconsistency.

### `docker/Dockerfile.kilted` — base OS downgraded to Ubuntu 24.04
Changed from `ubuntu:25.04` to `ubuntu:24.04` and Python from 3.13 to 3.12. Added `--system-site-packages` to venv, added `numpy` and `ros-kilted-teleop-twist-keyboard`. Cleaned build artifacts before colcon build. This is a substantive environment change that requires a full image rebuild.

### `docker/docker-compose.yml` — services added, security hardened
`privileged: true` and bind-mount of `/dev` replaced with explicit `devices:` list. New `sim` and `drive` services added. `ros2_ws` volume mount removed (workspace now baked into image). These are correct hardening steps but untested against the new image.

### `ros2_ws/src/tumbller_sim/tumbller_sim/sim_bridge_node.py` — visualization enhancements
Added `JointState` publishing for wheel rotation, `Path` topic for odometry trail, and pitch tilt in the `odom→base_link` TF using a combined yaw+pitch quaternion. The pitch encoding in TF may confuse `slam_toolbox` if it expects a purely 2D transform.

### `.foxglove/layout.json` — panel layout updated (large diff)
144-line diff to the Foxglove Studio layout. Untracked companion file `.foxglove/layout.foxe` also present.

---

## Technical Debt

### Binary protocol removed from working firmware creates drift risk
The full firmware (`main.cpp.full`) and the ROS2 `serial_bridge_node.py` were designed together around the COBS binary protocol. The current stripped firmware is human-readable ASCII. If sign-testing continues for long, the two sides risk diverging further (e.g., if `main.cpp.full` is not kept in sync with protocol changes).

### `src_filter` excludes all files except `main.cpp`
`platformio.ini` now has `src_filter = +<main.cpp>`, which means `balance.cpp`, `protocol.cpp`, `sensors.cpp` are not compiled. These files still exist but are silently excluded. Easy to miss when restoring the full build.
- **Files:** `firmware/platformio.ini`, `firmware/src/balance.cpp`, `firmware/src/protocol.cpp`, `firmware/src/sensors.cpp`

### `record` Makefile target still uses local workspace
```makefile
record:
    . ros2_ws/install/setup.bash && ...
```
All other targets now use Docker. This inconsistency means `make record` fails if the local workspace is not built.
- **Files:** `Makefile`

### Odometry uses encoder count magnitude, not direction from hardware
The encoder ISRs count only rising/falling edges; directional sign is inferred from `cmd_prev` (last motor command). If a motor command changes direction mid-tick window, the sign assignment is wrong. This is a known limitation of single-channel encoders but is undocumented.
- **Files:** `firmware/src/main.cpp` lines 78–79

### `sim_bridge_node.py` pitch-in-TF may break 2D nav stack
Adding pitch to the `odom→base_link` transform is visually correct in Foxglove but non-standard for ROS2 nav2/slam_toolbox. Those tools assume `base_link` is a planar frame. If the sim is used for SLAM testing, this will produce incorrect map transforms.
- **Files:** `ros2_ws/src/tumbller_sim/tumbller_sim/sim_bridge_node.py`

---

## Dependency Risks

### Vendored libraries — no version pinning or update path
All firmware libraries are vendored under `firmware/lib/` with no version tags or lockfile:
- `firmware/lib/I2Cdev/` — manually patched (`I2Cdev.h` guard added). Any upstream update will overwrite the patch.
- `firmware/lib/KalmanFilter/` — custom/unknown provenance, not from a registry.
- `firmware/lib/MPU6050/` — version unknown.
- `firmware/lib/MsTimer2/` — version unknown.
- `firmware/lib/PinChangeInt/` — unused in current `main.cpp` (removed from includes) but still present.

### `Adafruit_NeoPixel` referenced in `platformio.ini` lib_deps but not in active firmware
`platformio.ini` still declares `adafruit/Adafruit NeoPixel @ ^1.12.3` as a dependency, but the current `main.cpp` does not include or use it. This wastes flash and compile time. More importantly, `PinChangeInt` (also in lib_deps) conflicts with the PCINT2 vector defined directly in `main.cpp` (`ISR(PCINT2_vect)`); compiling both will produce a duplicate vector linker error if `src_filter` is ever relaxed.
- **Files:** `firmware/platformio.ini`

### ROS Kilted — rolling/unreleased distro
Kilted Kaiju is a newer ROS2 distribution. Package availability, API stability, and community support are narrower than LTS distros (Humble, Jazzy). `slam_toolbox` and `nav2` compatibility should be verified on each system update.

### Ubuntu base image mismatch between devcontainer and Docker
`.devcontainer/Dockerfile` was not updated alongside `docker/Dockerfile.kilted`. If the devcontainer still targets Ubuntu 25.04 / Python 3.13, developers using VS Code Remote Containers will have a different Python version from the production Docker image.
- **Files:** `.devcontainer/Dockerfile`, `docker/Dockerfile.kilted`

### `scripts/` directory untracked
`scripts/flash.sh` and `scripts/serial_monitor.py` are referenced by the updated `Makefile` but are not tracked by git (listed as `??` in git status). If these files are not committed, `make flash` and `make monitor` will break for any other developer or CI run.
- **Files:** `scripts/flash.sh`, `scripts/serial_monitor.py`
