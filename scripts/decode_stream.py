#!/usr/bin/env python3 -u
"""Decode the Tumbller COBS serial stream and print a human-readable summary.

Bring-up aid: verifies framing, checksum, and that every sensor field looks
sane. Use it right after flashing to confirm the firmware is alive before
touching balance tuning.

    scripts/decode_stream.py [PORT] [SECONDS]
"""

import struct
import sys
import time
from collections import Counter

import serial

MSG_SENSOR_DATA = 0x01
MSG_HEARTBEAT = 0x04
MSG_DEBUG = 0x06

NAMES = {
    0x01: "SENSOR_DATA",
    0x02: "CMD_MOTION",
    0x03: "CMD_RESET_ODOM",
    0x04: "HEARTBEAT",
    0x05: "CMD_VELOCITY",
    0x06: "DEBUG",
}

SENSOR_FMT = "<I6hfiiffBBBB"
assert struct.calcsize(SENSOR_FMT) == 40, struct.calcsize(SENSOR_FMT)

# Fall-detect window from firmware/include/balance.h
FALL_LIMIT = 22.0


def cobs_decode(data: bytes) -> bytes | None:
    out = bytearray()
    i = 0
    while i < len(data):
        code = data[i]
        if code == 0:
            return None
        i += 1
        end = i + code - 1
        if end > len(data):
            return None
        out += data[i:end]
        i = end
        if code < 0xFF and i < len(data):
            out.append(0)
    return bytes(out)


def parse_frame(raw: bytes):
    """raw = COBS-decoded [TYPE][LEN][PAYLOAD][XOR]."""
    if len(raw) < 3:
        return None
    msg_type, length = raw[0], raw[1]
    if len(raw) != 2 + length + 1:
        return None
    payload = raw[2 : 2 + length]
    checksum = raw[2 + length]
    calc = 0
    for b in raw[: 2 + length]:
        calc ^= b
    if calc != checksum:
        return ("BADSUM", msg_type, payload)
    return (NAMES.get(msg_type, f"0x{msg_type:02x}"), msg_type, payload)


def main() -> int:
    port = sys.argv[1] if len(sys.argv) > 1 else "/dev/ttyUSB0"
    duration = float(sys.argv[2]) if len(sys.argv) > 2 else 15.0

    counts: Counter[str] = Counter()
    bad = 0
    first_sensor = None
    last_sensor = None
    angle_min = angle_max = None

    print(f"Listening on {port} @115200 for {duration:.0f}s ...\n", flush=True)
    with serial.Serial(port, 115200, timeout=0.2) as s:
        buf = bytearray()
        deadline = time.time() + duration
        while time.time() < deadline:
            chunk = s.read(256)
            if not chunk:
                continue
            for b in chunk:
                if b == 0:
                    if buf:
                        dec = cobs_decode(bytes(buf))
                        buf.clear()
                        if dec is None:
                            bad += 1
                            continue
                        parsed = parse_frame(dec)
                        if parsed is None:
                            bad += 1
                            continue
                        name, mtype, payload = parsed
                        counts[name] += 1
                        if name == "BADSUM":
                            bad += 1
                        elif mtype == MSG_DEBUG:
                            print(f"  [DEBUG] {payload.decode('ascii', 'replace')}", flush=True)
                        elif mtype == MSG_HEARTBEAT and len(payload) == 4:
                            up = struct.unpack("<I", payload)[0]
                            print(f"  [HEARTBEAT] uptime={up/1000:.1f}s", flush=True)
                        elif mtype == MSG_SENSOR_DATA and len(payload) == 40:
                            f = struct.unpack(SENSOR_FMT, payload)
                            if first_sensor is None:
                                first_sensor = f
                            last_sensor = f
                            ang = f[7]
                            angle_min = ang if angle_min is None else min(angle_min, ang)
                            angle_max = ang if angle_max is None else max(angle_max, ang)
                    continue
                buf.append(b)

    print("\n=== FRAME COUNTS ===")
    for k, v in counts.most_common():
        print(f"  {k:<14} {v}")
    print(f"  malformed      {bad}")

    if last_sensor is None:
        print("\n!! No SENSOR_DATA frames decoded — firmware is not streaming.")
        return 1

    (ts, ax, ay, az, gx, gy, gz, kang, encl, encr, ultra, batt, mm, fm, lir, rir) = last_sensor
    print("\n=== LAST SENSOR_DATA ===")
    print(f"  timestamp_ms   {ts}")
    print(f"  accel raw      ax={ax} ay={ay} az={az}")
    print(f"  gyro  raw      gx={gx} gy={gy} gz={gz}")
    print(f"  kalman_angle   {kang:+.2f} deg   (range seen {angle_min:+.2f}..{angle_max:+.2f})")
    print(f"  encoders       L={encl} R={encr}")
    print(f"  ultrasonic     {ultra:.1f} cm")
    print(f"  battery        {batt:.2f} V")
    print(f"  motion_mode={mm} function_mode={fm} ir_L={lir} ir_R={rir}")

    print("\n=== HEALTH CHECKS ===")
    ok = True

    if ax == 0 and ay == 0 and az == 0:
        print("  FAIL imu: all accel axes zero — MPU6050 not responding (I2C dead)")
        ok = False
    else:
        mag = (ax * ax + ay * ay + az * az) ** 0.5 / 16384.0
        verdict = "OK" if 0.7 <= mag <= 1.3 else "FAIL"
        ok &= verdict == "OK"
        print(f"  {verdict} imu: accel magnitude {mag:.2f} g (expect ~1.0 at rest)")

    if abs(kang) > FALL_LIMIT:
        print(
            f"  FAIL angle: |{kang:.1f}| > {FALL_LIMIT} deg fall window — motors will be cut. "
            "Hold the robot UPRIGHT during reset so carCalibrate() captures a valid angle_zero."
        )
        ok = False
    else:
        print(f"  OK   angle: {kang:+.2f} deg is inside the +/-{FALL_LIMIT} deg fall window")

    if batt < 6.5:
        print(f"  FAIL battery: {batt:.2f} V is low — motors will behave erratically (charge it)")
        ok = False
    else:
        print(f"  OK   battery: {batt:.2f} V")

    if encl == 0 and encr == 0:
        print("  WARN encoders: no counts — expected if wheels never moved; spin them and re-run")
    else:
        print(f"  OK   encoders: counting (L={encl} R={encr})")

    if counts.get("SENSOR_DATA", 0) < duration * 10:
        print(
            f"  WARN rate: {counts.get('SENSOR_DATA', 0)} frames in {duration:.0f}s "
            f"(~{counts.get('SENSOR_DATA', 0)/duration:.1f} Hz, expected ~20 Hz)"
        )
    else:
        print(f"  OK   rate: ~{counts.get('SENSOR_DATA', 0)/duration:.1f} Hz SENSOR_DATA")

    print("\nRESULT:", "PASS — firmware healthy" if ok else "PROBLEMS FOUND (see FAIL lines)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
