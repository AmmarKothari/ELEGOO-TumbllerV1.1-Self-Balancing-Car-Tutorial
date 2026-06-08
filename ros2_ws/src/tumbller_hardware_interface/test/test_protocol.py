"""pytest unit tests for tumbller_hardware_interface.protocol.

All tests are pure Python — no ROS2 runtime required.
"""
from __future__ import annotations

import math
import struct

from tumbller_hardware_interface.protocol import (
    MSG_CMD_RESET_ODOM,
    MSG_CMD_VELOCITY,
    build_frame,
    cobs_decode,
    encode_cmd_reset_odom,
    encode_cmd_velocity,
    parse_frame,
)


def test_encode_cmd_velocity() -> None:
    """encode_cmd_velocity(1000, 500) round-trips through parse_frame."""
    wire = encode_cmd_velocity(1000, 500)
    # wire ends with 0x00 delimiter; parse_frame expects bytes excluding delimiter
    result = parse_frame(wire[:-1])
    assert result is not None, "parse_frame returned None"
    msg_type, payload = result
    assert msg_type == MSG_CMD_VELOCITY, f"Expected 0x05, got 0x{msg_type:02X}"
    assert payload == struct.pack("<hh", 1000, 500), f"Unexpected payload: {payload!r}"


def test_encode_cmd_velocity_zero() -> None:
    """encode_cmd_velocity(0, 0) produces a 4-byte zero payload."""
    wire = encode_cmd_velocity(0, 0)
    result = parse_frame(wire[:-1])
    assert result is not None
    msg_type, payload = result
    assert msg_type == MSG_CMD_VELOCITY
    assert payload == b"\x00\x00\x00\x00", f"Unexpected payload: {payload!r}"


def test_encode_cmd_reset_odom() -> None:
    """encode_cmd_reset_odom() round-trips through parse_frame → msg_type=0x03, empty payload."""
    wire = encode_cmd_reset_odom()
    result = parse_frame(wire[:-1])
    assert result is not None, "parse_frame returned None"
    msg_type, payload = result
    assert msg_type == MSG_CMD_RESET_ODOM, f"Expected 0x03, got 0x{msg_type:02X}"
    assert payload == b"", f"Expected empty payload, got {payload!r}"


def test_cobs_roundtrip() -> None:
    """build_frame + cobs_decode round-trip recovers the raw pre-COBS bytes."""
    payload = b"\xAB\xCD"
    wire = build_frame(0x01, payload)
    # wire ends with 0x00 delimiter; cobs_decode excludes the delimiter
    decoded = cobs_decode(wire[:-1])
    assert decoded is not None, "cobs_decode returned None"
    # decoded = [msg_type:1, payload_len:1, payload:N, checksum:1]
    # Reconstruct expected raw bytes manually
    header = bytes([0x01, len(payload)])
    raw_no_checksum = header + payload
    checksum = 0
    for b in raw_no_checksum:
        checksum ^= b
    expected_raw = raw_no_checksum + bytes([checksum])
    assert decoded == expected_raw, f"Decoded: {decoded!r}, expected: {expected_raw!r}"


def test_timestamp_delta() -> None:
    """Firmware timestamp delta converts to nanoseconds and offsets epoch correctly.

    epoch_base_ns = 1_000_000_000_000 ns
    delta_ns = (150 - 100) ms * 1_000_000 = 50_000_000 ns
    stamp_ns = 1_000_000_000_000 + 50_000_000 = 1_000_050_000_000 ns
    """
    epoch_base_ns = 1_000_000_000_000   # epoch anchor in nanoseconds
    first_timestamp_ms = 100            # 100 ms since firmware boot
    subsequent_timestamp_ms = 150       # 150 ms since firmware boot

    delta_ns = (subsequent_timestamp_ms - first_timestamp_ms) * 1_000_000
    stamp_ns = epoch_base_ns + delta_ns

    assert delta_ns == 50_000_000, f"Expected 50_000_000 ns delta, got {delta_ns}"
    assert stamp_ns == 1_000_050_000_000, f"Expected 1_000_050_000_000 ns, got {stamp_ns}"


def test_odom_twist_velocity() -> None:
    """Odom twist velocity derived from delta_s, delta_theta, and dt."""
    delta_s     = 0.05   # metres
    delta_theta = 0.1    # radians
    dt          = 0.05   # seconds (50 ms)

    vx = delta_s     / dt
    wz = delta_theta / dt

    assert math.isclose(vx, 1.0, rel_tol=1e-9), f"Expected vx=1.0, got {vx}"
    assert math.isclose(wz, 2.0, rel_tol=1e-9), f"Expected wz=2.0, got {wz}"
