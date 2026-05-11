#!/usr/bin/env bash
# postCreateCommand — runs once after the container is created.
# Safe to re-run manually: idempotent.
set -euo pipefail

WORKSPACE=/workspace

echo "==> Updating rosdep index..."
rosdep update --rosdistro kilted

echo "==> Installing ROS2 dependencies from workspace..."
# ROS2 setup scripts reference variables that may be unset; disable nounset temporarily.
set +u
source /opt/ros/kilted/setup.bash
set -u
cd "$WORKSPACE/ros2_ws"
rosdep install --from-paths src --ignore-src -r -y

echo "==> Cleaning stale build artifacts..."
rm -rf "$WORKSPACE/ros2_ws/build" "$WORKSPACE/ros2_ws/install" "$WORKSPACE/ros2_ws/log"

echo "==> Building ROS2 workspace..."
set +u
colcon build \
    --symlink-install \
    --cmake-args \
        -DCMAKE_BUILD_TYPE=RelWithDebInfo \
        -DPython3_EXECUTABLE=/usr/bin/python3.12 \
    --event-handlers console_cohesion+
set -u

echo "==> Setting up PlatformIO udev rules for firmware flashing..."
# Allows /dev/ttyUSB* access without sudo inside the container
curl -fsSL https://raw.githubusercontent.com/platformio/platformio-core/develop/platformio/assets/system/99-platformio-udev.rules \
    -o /etc/udev/rules.d/99-platformio-udev.rules 2>/dev/null || true

echo ""
echo "=========================================="
echo " Tumbller dev container ready!"
echo ""
echo "  Sim (no hardware):  make sim"
echo "  Drive:              ros2 run teleop_twist_keyboard teleop_twist_keyboard \\"
echo "                          --ros-args --remap cmd_vel:=/tumbller/cmd_vel"
echo "  Foxglove:           ws://localhost:8765"
echo "  Flash firmware:     make flash SERIAL_PORT=/dev/ttyUSB0"
echo "=========================================="
