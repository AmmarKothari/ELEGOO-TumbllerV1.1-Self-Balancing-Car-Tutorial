#!/usr/bin/env bash
# Flash firmware to the Tumbller. Handles the unplug/replug dance when the
# running firmware is blocking the bootloader window.
set -e

AVRDUDE="$HOME/.platformio/packages/tool-avrdude/avrdude"
CONF="$HOME/.platformio/packages/tool-avrdude/avrdude.conf"
HEX="$(dirname "$0")/../firmware/.pio/build/nano328old/firmware.hex"
PORT="${1:-/dev/ttyUSB0}"

do_flash() {
    "$AVRDUDE" -C "$CONF" -p atmega328p -c arduino -P "$PORT" -b 115200 \
        -U "flash:w:$HEX:i" 2>&1
}

echo "Trying direct flash..."
if do_flash | grep -q "verified"; then
    echo "SUCCESS"
    exit 0
fi

echo "Direct flash failed. Unplug the USB cable now..."
while ls "$PORT" 2>/dev/null; do sleep 0.1; done
echo "Unplugged. Plug it back in..."
while ! ls "$PORT" 2>/dev/null; do sleep 0.05; done
echo "Device detected — flashing in bootloader window..."
sleep 0.15

if do_flash | tee /dev/stderr | grep -q "verified"; then
    echo "SUCCESS"
else
    echo "FAILED — try pressing the reset button on the board during the next attempt"
    exit 1
fi
