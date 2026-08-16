#!/usr/bin/env python3 -u
"""Simple serial monitor. Ctrl+C to quit."""
import serial
import sys

PORT = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
BAUD = int(sys.argv[2]) if len(sys.argv) > 2 else 115200

with serial.Serial(PORT, BAUD, timeout=1) as s:
    print(f"Monitoring {PORT} @ {BAUD} baud  (Ctrl+C to quit)\n", flush=True)
    while True:
        line = s.readline()
        if line:
            print(line.decode("utf-8", errors="replace").rstrip(), flush=True)
