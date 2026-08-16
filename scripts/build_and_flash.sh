#!/usr/bin/env bash
# Build and flash the factory ELEGOO Tumbller sketch.
#
#   scripts/build_and_flash.sh [PORT]     (default /dev/ttyUSB0)
#
# Handles the unplug/replug bootloader dance needed when the currently running
# firmware holds the serial port through the bootloader window.
set -euo pipefail

PORT="${1:-/dev/ttyUSB0}"
FQBN="arduino:avr:nano:cpu=atmega328old"
SKETCH="$(cd "$(dirname "$0")/.." && pwd)/Tumbller_Code_20191012/Tumbller"

echo "==> Building $SKETCH"
arduino-cli compile --fqbn "$FQBN" "$SKETCH"

echo
echo "==> Flashing to $PORT"
if arduino-cli upload --fqbn "$FQBN" -p "$PORT" "$SKETCH"; then
    echo "SUCCESS"
    exit 0
fi

echo
echo "Direct upload failed — the running firmware is probably blocking the"
echo "bootloader window. Unplug the USB cable now..."
while [ -e "$PORT" ]; do sleep 0.1; done
echo "Unplugged. Plug it back in..."
while [ ! -e "$PORT" ]; do sleep 0.05; done
sleep 0.15

echo "==> Retrying in the bootloader window"
arduino-cli upload --fqbn "$FQBN" -p "$PORT" "$SKETCH"
echo "SUCCESS"
