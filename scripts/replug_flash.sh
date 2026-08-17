#!/usr/bin/env bash
# Flash in the clean bootloader window that follows a USB replug.
#
# A replug gives a true power-on reset, which clears any state the running
# sketch left behind (including a watchdog that would otherwise re-trigger
# during the bootloader window). This waits for the port to disappear and come
# back, then goes straight in -- far more reliable than trying to hand-time a
# RESET press against avrdude's sync attempts.
#
#   scripts/replug_flash.sh <input-dir> [port]
#
# Then physically unplug the USB cable and plug it back in.
set -uo pipefail

DIR="${1:?usage: replug_flash.sh <input-dir> [port]}"
PORT="${2:-/dev/ttyUSB0}"
FQBN="arduino:avr:nano"

echo "Waiting for you to UNPLUG the USB cable..."
while [ -e "$PORT" ]; do sleep 0.1; done
echo "Unplugged. Now PLUG IT BACK IN..."
while [ ! -e "$PORT" ]; do sleep 0.05; done

echo "Detected. Flashing immediately..."
# Small settle so the tty is fully registered, but well inside the window.
sleep 0.2

for i in 1 2 3 4 5; do
    if timeout 25 arduino-cli upload --fqbn "$FQBN" -p "$PORT" --input-dir "$DIR" >/dev/null 2>&1; then
        echo "FLASH SUCCEEDED on attempt $i"
        exit 0
    fi
    echo "attempt $i failed"
done

echo "ALL ATTEMPTS FAILED"
exit 1
