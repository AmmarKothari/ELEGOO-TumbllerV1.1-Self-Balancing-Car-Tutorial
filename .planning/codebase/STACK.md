# Technology Stack
_Last updated: 2026-06-05_

## Summary

This project is a dual-layer system: an AVR microcontroller running Arduino-framework firmware for real-time balance control, and a ROS2 Kilted host-side workspace for data processing, SLAM, and visualization. The firmware is built with PlatformIO and the ROS2 layer is built with colcon, both containerized via Docker for reproducibility.

---

## Firmware Layer

**Language:** C++17 (Arduino framework subset, AVR target)

**Platform:**
- MCU: ATmega328P (Arduino Nano, old bootloader variant)
- Clock: 16 MHz (`-DF_CPU=16000000L`)
- Build system: PlatformIO
- Board target: `nanoatmega328` (`env:nano328old` in `firmware/platformio.ini`)
- Framework: Arduino

**Build & Upload:**
- PlatformIO CLI (`pio run -e nano328old -t upload`)
- Upload speed: 115200 baud
- Serial monitor: 115200 baud
- Flash script: `scripts/flash.sh`

**Key Build Flags:**
- `-DI2CDEV_IMPLEMENTATION=I2CDEV_BUILTIN_FASTWIRE` — uses fast I2C (Fastwire) implementation
- `-DARDUINO_AVR_NANO`

**PlatformIO Registry Dependency:**
- `adafruit/Adafruit NeoPixel @ ^1.12.3` — RGB LED strip driver

**Vendored Libraries** (under `firmware/lib/`):
- `MPU6050` — 6-axis IMU driver (I2C)
- `KalmanFilter` — single-axis Kalman filter for tilt estimation
- `I2Cdev` — I2C abstraction layer (Fastwire variant)
- `MsTimer2` — hardware Timer2 interrupt library for 5 ms ISR cadence
- `PinChangeInt` — pin-change interrupt library for encoder edges

---

## ROS2 / Host Layer

**Language:** Python 3.12 (ROS2 packages), CMake (ament_cmake packages)

**ROS2 Distro:** Kilted Kaiju

**OS Target:** Ubuntu 24.04 (Noble) — Docker, devcontainer, CI, and CLAUDE.md all aligned

**Build System:** colcon (`colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release`)

**Python Runtime:**
- Python 3.12 in CI (`actions/setup-python@v5`)
- Python 3.12 in Docker container (`python3.12-venv`, `/opt/tumbller_venv`)
- Virtual environment at `/opt/tumbller_venv` (Docker), `--system-site-packages` for ROS2 bindings

**Key Python Dependencies (pip):**
- `pyserial` — UART communication with firmware
- `numpy` — numerical computation for odometry
- `ruff` — linting and formatting
- `mypy` — static type checking
- `colcon-common-extensions` — ROS2 build tooling

**ROS2 Package Types:**
- `ament_python` — `tumbller_hardware_interface`, `tumbller_bringup`, `tumbller_data_collection`, `tumbller_sim`
- `ament_cmake` — `tumbller_msgs`, `tumbller_description`, `tumbller_slam`

**ROS2 System Packages (installed via apt in Docker):**
- `ros-kilted-ros-base`
- `ros-kilted-slam-toolbox` — 2D SLAM with Ceres solver
- `ros-kilted-foxglove-bridge` — WebSocket bridge at port 8765
- `ros-kilted-robot-state-publisher`
- `ros-kilted-joint-state-publisher`
- `ros-kilted-tf2-ros`, `ros-kilted-tf2-tools`
- `ros-kilted-nav-msgs`, `ros-kilted-sensor-msgs`, `ros-kilted-geometry-msgs`
- `ros-kilted-rmw-cyclonedds-cpp` — DDS middleware
- `ros-kilted-xacro` — URDF macro processor
- `ros-kilted-teleop-twist-keyboard`
- `ros-dev-tools`

**DDS Middleware:** CycloneDDS (`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`)

---

## Containerization

**Docker:**
- Image: `tumbller-ros2:kilted`
- Dockerfile: `docker/Dockerfile.kilted` (base: `ubuntu:24.04`)
- Compose: `docker/docker-compose.yml`
- Network mode: `host` (required for ROS2 DDS discovery)
- `ROS_DOMAIN_ID=42`

**DevContainer:**
- Config: `.devcontainer/devcontainer.json`
- Setup script: `.devcontainer/setup.sh`

---

## CI/CD

**Platform:** GitHub Actions

**Workflow:** `.github/workflows/ci.yml` — runs on push/PR to `main` and `dev`

**Jobs:**
- `lint`: Python 3.12, runs `ruff check`, `ruff format --check`, `mypy` on `tumbller_hardware_interface` and `tumbller_data_collection`
- `build-and-test`: colcon build of `tumbller_msgs`; full workspace build skipped if ROS2 Kilted not available in runner

**Linting/Formatting Config:**
- `ruff` — formatter and linter (config expected at project root or pyproject.toml)
- `mypy` with `--ignore-missing-imports`

---

## Tooling Summary

| Tool | Version / Notes | Purpose |
|------|-----------------|---------|
| PlatformIO | Current stable | Firmware build & flash |
| colcon | pip-installed | ROS2 workspace build |
| Docker | Compose v2 | Reproducible ROS2 runtime |
| ruff | pip-installed | Python lint + format |
| mypy | pip-installed | Python static typing |
| GitHub Actions | ubuntu-24.04 runners | CI |
| Foxglove Studio | External desktop app | Live data visualization (ws://localhost:8765) |
| rosbag2 / MCAP | Bundled with ROS2 | Data recording and replay |
