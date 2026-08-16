#!/usr/bin/env bash
# Force a DTR reset pulse, then flash inside the bootloader window.
#
# avrdude normally does this itself, but if its auto-reset is not reaching the
# ATmega this makes the pulse explicit: with hupcl set, closing the port drops
# DTR, and the next open asserts it, which is the edge the Nano's auto-reset
# capacitor turns into a reset.
#
#   scripts/dtr_reset_flash.sh <input-dir> [port]
set -uo pipefail

DIR="${1:?usage: dtr_reset_flash.sh <input-dir> [port]}"
PORT="${2:-/dev/ttyUSB0}"
FQBN="arduino:avr:nano"

stty -F "$PORT" 115200 hupcl

# Open and close the port to generate the DTR edge.
exec 3<>"$PORT"
exec 3<&-
exec 3>&-

# Bootloader window is roughly a second; go straight in.
timeout 25 arduino-cli upload --fqbn "$FQBN" -p "$PORT" --input-dir "$DIR" 2>&1 | tail -3
