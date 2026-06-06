# Testing Patterns
_Last updated: 2026-06-05_

## Summary

There are no automated tests in the project source tree. The CI pipeline performs linting (`ruff`) and type checking (`mypy`) on Python code, and attempts a `colcon build` of `tumbller_msgs` when ROS2 Kilted is available (which it is not on the standard `ubuntu-24.04` CI runner). Firmware has no unit tests; correctness is validated by flashing and observing serial output.

---

## Test Framework

**Runner:** None — no `pytest`, `unittest`, `ament_cmake_gtest`, or PlatformIO `test/` directory exists.

**Assertion Library:** N/A

**Run Commands:**
```bash
# There are no test commands. The following are the closest substitutes:

# Python lint (what CI runs)
ruff check ros2_ws/src/
ruff format --check ros2_ws/src/

# Python type checking
mypy ros2_ws/src/tumbller_hardware_interface/tumbller_hardware_interface/ \
      ros2_ws/src/tumbller_data_collection/tumbller_data_collection/ \
      --ignore-missing-imports

# Firmware compile check (no upload)
cd firmware && pio run -e nano328old
```

---

## CI/CD Configuration

**File:** `.github/workflows/ci.yml`

**Triggers:** Push to `main` or `dev`; pull requests to `main`

**Jobs:**

### `lint` (ubuntu-24.04, Python 3.13)
1. `pip install ruff mypy types-pyserial`
2. `ruff check ros2_ws/src/` — style and correctness
3. `ruff format --check ros2_ws/src/` — formatting
4. `mypy` on `tumbller_hardware_interface` and `tumbller_data_collection` packages

**Scope of mypy:** Only `tumbller_hardware_interface` and `tumbller_data_collection` are type-checked. `tumbller_sim`, `tumbller_bringup`, and `tumbller_slam` are excluded.

### `build-and-test` (ubuntu-24.04, Python 3.13)
1. Checks for `/opt/ros/kilted/setup.bash`
2. If ROS2 Kilted is present: `colcon build --packages-select tumbller_msgs`
3. If absent (the normal CI case): prints "Skipping colcon build" and exits 0

**Practical result:** The `build-and-test` job always passes in CI because the runner does not have ROS2 Kilted installed. It is a placeholder that verifies the workflow syntax and Python toolchain, not the ROS2 build.

---

## Test Types Present

| Type | Present | Notes |
|------|---------|-------|
| Unit tests (Python) | No | `protocol.py` has `assert SENSOR_DATA_SIZE == 40` as a module-level sanity check only |
| Unit tests (C++) | No | No PlatformIO `test/` directory |
| Integration tests | No | |
| E2E / hardware-in-loop | No | |
| Static analysis (Python) | Yes | ruff + mypy in CI |
| Compile check (firmware) | Manual only | `pio run` not wired into CI |
| ROS2 launch tests | No | |

---

## What Is Not Tested and Why

### Protocol Layer (`protocol.py`, `firmware/src/protocol.cpp`)

The COBS encode/decode and frame build/parse functions are the most critical shared logic — a bug here breaks all firmware/host communication. Neither the Python nor C++ implementations have tests. The Python `cobs_decode` function is called on every received serial byte; edge cases (empty frame, truncated frame, run-overflow group at 0xFF) are handled in code but not validated.

**Risk:** High. A subtle COBS regression would silently drop all sensor data.

### Odometry Math (`serial_bridge_node.py::_compute_odometry`)

The midpoint integration algorithm is correct-by-inspection but has no property-based or unit tests. Edge cases like encoder wraparound, reconnect seeding, and backward motion sign correction are all untested.

**Risk:** Medium. Incorrect odometry produces a bad map silently.

### `tumbller_sim` (`sim_bridge_node.py`)

The simulation node has no type checking (excluded from mypy) and no behavioral tests to verify it matches `serial_bridge_node` output under equivalent inputs.

**Risk:** Low for production; medium for development if sim is used to validate SLAM configs.

### Firmware Balance ISR (`firmware/src/main.cpp::balanceISR`)

The 5 ms balance loop, encoder snapshot, speed filter, and anti-windup logic cannot be unit tested on-device. Hardware-in-loop validation is the only path; currently done by observing `angle=`, `cmd=`, `spd=` serial output.

**Risk:** Medium. ISR bugs manifest as instability or motor runaway.

### `tumbller_msgs` Message Definitions

The colcon build in CI only attempts `tumbller_msgs`; it does not verify the other packages build. Verified locally only.

---

## Coverage Gaps (Priority Order)

1. **`protocol.py` COBS round-trip tests** — highest ROI, pure Python, no ROS2 dependency
2. **`_compute_odometry` unit tests** — pure Python math, easy to parameterize
3. **mypy coverage for `tumbller_sim`** — add to CI mypy invocation
4. **Firmware compile in CI** — add a Docker-based step using the existing `docker/Dockerfile.kilted` image to run `pio run` without a physical board
5. **Full colcon build in CI** — use the ROS2 Kilted Docker image to build all packages, not just `tumbller_msgs`

---

## How to Add Tests (When Ready)

### Python unit tests (recommended: pytest)

```bash
# Install
pip install pytest

# Place tests at:
ros2_ws/src/tumbller_hardware_interface/test/test_protocol.py
ros2_ws/src/tumbller_hardware_interface/test/test_odometry.py

# Run
cd ros2_ws
pytest src/tumbller_hardware_interface/test/
```

For ROS2 integration with `colcon test`, add to `setup.py`:
```python
tests_require=['pytest'],
```
and add a `pytest.ini` or `setup.cfg` `[tool:pytest]` section.

### Firmware unit tests (PlatformIO native)

PlatformIO supports native unit tests without hardware using the `native` environment:
```ini
# In platformio.ini
[env:native_test]
platform = native
test_build_src = yes
```

Tests go in `firmware/test/` as `test_<name>.cpp` files using the Unity test framework bundled with PlatformIO.

```bash
cd firmware
pio test -e native_test
```
