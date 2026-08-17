#!/usr/bin/env python3
"""Stream the Tumbller's telemetry over Bluetooth — no USB cable needed.

The robot's module is an ELEGOO BT16: serial-over-BLE, not classic Bluetooth
SPP, so rfcomm does not apply. It exposes the HM-10 style service FFE0 with a
notify/write characteristic FFE1, and it is wired to the Nano's hardware UART —
the same port as USB — so everything the sketch prints with Serial.println is
already going out over the air. No firmware change is needed.

    scripts/bt_monitor.py [--seconds N] [--address AA:BB:..] [--raw]

Requires bleak:  python3 -m venv .venv && .venv/bin/pip install bleak
Then run with:   .venv/bin/python scripts/bt_monitor.py
"""

import argparse
import asyncio
import sys

from bleak import BleakClient, BleakScanner

# HM-10 / BT16 serial-over-BLE service and characteristic.
UART_SERVICE = "0000ffe0-0000-1000-8000-00805f9b34fb"
UART_CHAR = "0000ffe1-0000-1000-8000-00805f9b34fb"

DEFAULT_NAME = "ELEGOO BT16"


async def find_device(name: str, timeout: float):
    print(f"Scanning for {name!r} ...", flush=True)
    devices = await BleakScanner.discover(timeout=timeout)
    for d in devices:
        if d.name and name.lower() in d.name.lower():
            print(f"Found {d.name} at {d.address}", flush=True)
            return d.address
    # Fall back to anything advertising the serial service.
    for d in devices:
        print(f"  (seen: {d.name or '?'} {d.address})", flush=True)
    return None


async def stream(address: str, seconds: float, raw: bool) -> int:
    # BLE delivers arbitrary chunks, not lines; reassemble so output is
    # readable line-by-line the way a serial monitor would show it.
    buf = bytearray()

    def on_notify(_handle, data: bytearray) -> None:
        if raw:
            print(data, flush=True)
            return
        buf.extend(data)
        while b"\n" in buf:
            line, _, rest = buf.partition(b"\n")
            del buf[:]
            buf.extend(rest)
            text = line.decode("utf-8", "replace").rstrip("\r")
            if text:
                print(text, flush=True)

    print(f"Connecting to {address} ...", flush=True)
    async with BleakClient(address) as client:
        if not client.is_connected:
            print("Failed to connect.", file=sys.stderr)
            return 1
        print("Connected. Streaming telemetry (Ctrl+C to stop)\n", flush=True)

        try:
            await client.start_notify(UART_CHAR, on_notify)
        except Exception as exc:  # noqa: BLE001 - surface the real reason
            print(f"Could not subscribe to {UART_CHAR}: {exc}", file=sys.stderr)
            print("\nCharacteristics this device actually offers:", file=sys.stderr)
            for service in client.services:
                for ch in service.characteristics:
                    print(f"  {ch.uuid}  {ch.properties}", file=sys.stderr)
            return 1

        try:
            await asyncio.sleep(seconds)
        except asyncio.CancelledError:
            pass
        finally:
            try:
                await client.stop_notify(UART_CHAR)
            except Exception:
                pass
    return 0


async def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("--address", default=None, help="skip the scan")
    ap.add_argument("--name", default=DEFAULT_NAME)
    ap.add_argument("--scan-timeout", type=float, default=12.0)
    ap.add_argument("--raw", action="store_true", help="dump chunks, not lines")
    args = ap.parse_args()

    address = args.address
    if not address:
        address = await find_device(args.name, args.scan_timeout)
        if not address:
            print(
                f"Could not find {args.name!r}. Is the robot's battery on?",
                file=sys.stderr,
            )
            return 1

    return await stream(address, args.seconds, args.raw)


if __name__ == "__main__":
    try:
        sys.exit(asyncio.run(main()))
    except KeyboardInterrupt:
        pass
