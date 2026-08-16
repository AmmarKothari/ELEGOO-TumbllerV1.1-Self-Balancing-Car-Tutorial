#!/usr/bin/env bash
# Retry an upload until the bootloader answers.
#
# On battery power the DTR auto-reset does not reliably drop the board into the
# bootloader, so avrdude reports "programmer is not responding". Tapping the
# RESET button on the Nano opens a short bootloader window; this loop keeps
# attempting so one attempt lands inside it.
#
#   scripts/retry_flash.sh <input-dir> [port] [attempts]
set -uo pipefail

DIR="${1:?usage: retry_flash.sh <input-dir> [port] [attempts]}"
PORT="${2:-/dev/ttyUSB0}"
TRIES="${3:-25}"
FQBN="arduino:avr:nano"

for i in $(seq 1 "$TRIES"); do
    if timeout 20 arduino-cli upload --fqbn "$FQBN" -p "$PORT" --input-dir "$DIR" >/dev/null 2>&1; then
        echo "FLASH SUCCEEDED on attempt $i"
        exit 0
    fi
    echo "attempt $i failed"
done

echo "ALL ATTEMPTS FAILED"
exit 1
