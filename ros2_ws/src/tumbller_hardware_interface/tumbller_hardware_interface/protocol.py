"""Binary serial protocol for ELEGOO Tumbller V1.1 firmware.

Frame structure (pre-COBS):
    [MSG_TYPE:1] [PAYLOAD_LEN:1] [PAYLOAD:N] [CHECKSUM:1]
where CHECKSUM = XOR of all preceding bytes.

Wire encoding: COBS with 0x00 as frame delimiter.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass

# ---------------------------------------------------------------------------
# Message type constants
# ---------------------------------------------------------------------------
MSG_SENSOR_DATA    = 0x01
MSG_CMD_MOTION     = 0x02
MSG_CMD_RESET_ODOM = 0x03
MSG_HEARTBEAT      = 0x04
MSG_CMD_VELOCITY   = 0x05
MSG_DEBUG          = 0x06

# ---------------------------------------------------------------------------
# Sensor data struct
# ---------------------------------------------------------------------------
SENSOR_DATA_FMT  = "<Ihhhhhh f ii ff BBBB"
SENSOR_DATA_SIZE = struct.calcsize(SENSOR_DATA_FMT)
assert SENSOR_DATA_SIZE == 40, f"Expected 40, got {SENSOR_DATA_SIZE}"


@dataclass
class SensorData:
    timestamp_ms: int
    ax: int
    ay: int
    az: int
    gx: int
    gy: int
    gz: int
    kalman_angle: float
    encoder_left_cumulative: int
    encoder_right_cumulative: int
    ultrasonic_cm: float
    battery_voltage: float
    motion_mode: int
    function_mode: int
    left_ir_obstacle: bool
    right_ir_obstacle: bool


# ---------------------------------------------------------------------------
# COBS encode / decode
# ---------------------------------------------------------------------------

def cobs_encode(data: bytes) -> bytes:
    """Standard COBS encoding.  Appends a 0x00 frame delimiter.

    Algorithm:
      - Walk through *data*, maintaining a running group:
        * code_idx points to where the overhead byte for the current group lives
          in *output*.
        * code counts how many bytes since the last zero (1-based: 1 means the
          overhead byte itself, nothing following).
        * When we encounter a 0x00 in data, write the current code into
          output[code_idx], start a new group (new overhead placeholder), and
          reset code to 1.
        * When code reaches 0xFF (254 data bytes in a group, none of which were
          zero), emit the code 0xFF, start a new group WITHOUT inserting an
          implicit zero, and reset code to 1.  This is the "run overflow" case.
        * At the end, write the final code into output[code_idx].
      - Append 0x00 frame delimiter.

    Maximum overhead: 1 byte per 254 data bytes + 1 delimiter.
    """
    output = bytearray()
    output.append(0x00)          # placeholder for first overhead byte
    code_idx = 0                 # index of current overhead byte in output
    code = 1                     # number of bytes in current group (incl. overhead)

    for byte in data:
        if byte == 0x00:
            # Finish current group: write code, start new group
            output[code_idx] = code
            code_idx = len(output)
            output.append(0x00)  # placeholder for next overhead byte
            code = 1
        else:
            output.append(byte)
            code += 1
            if code == 0xFF:
                # Group overflow: 254 non-zero bytes.  Emit code, start new
                # group but do NOT insert an implicit zero between groups.
                output[code_idx] = code
                code_idx = len(output)
                output.append(0x00)  # placeholder
                code = 1

    # Finalise last group
    output[code_idx] = code

    # Append frame delimiter
    output.append(0x00)
    return bytes(output)


def cobs_decode(data: bytes) -> bytes | None:
    """Decode a COBS frame (the 0x00 delimiter must be excluded from *data*).

    Returns the decoded bytes, or None if the frame is malformed.

    Algorithm:
      - Read code byte N from the current position.
      - Copy the next N-1 bytes verbatim.
      - Unless this is the last group (i.e. we are exactly at the end of the
        buffer after those N-1 bytes), append a 0x00.
      - Advance by N and repeat.
    """
    if not data:
        return None

    output = bytearray()
    idx = 0
    n = len(data)

    while idx < n:
        code = data[idx]
        if code == 0x00:
            # A 0x00 code byte inside a COBS frame is invalid
            return None

        idx += 1
        # Read (code - 1) data bytes
        end = idx + code - 1
        if end > n:
            return None  # Frame is truncated

        output.extend(data[idx:end])
        idx = end

        # Append an implicit 0x00 between groups — UNLESS this is the last
        # group (code != 0xFF handles the run-overflow case: no implicit zero)
        if idx < n:
            # Not the last group
            if code != 0xFF:
                output.append(0x00)
            # If code == 0xFF it was a full run; no implicit zero between groups

    return bytes(output)


# ---------------------------------------------------------------------------
# Frame construction / parsing
# ---------------------------------------------------------------------------

def _xor_checksum(data: bytes) -> int:
    """XOR of all bytes."""
    result = 0
    for b in data:
        result ^= b
    return result


def build_frame(msg_type: int, payload: bytes) -> bytes:
    """Build a COBS-framed wire message.

    Raw frame: [msg_type:1] [payload_len:1] [payload:N] [checksum:1]
    Checksum = XOR of msg_type, payload_len, and all payload bytes.
    The raw frame is then COBS-encoded (including appended 0x00 delimiter).
    """
    header = bytes([msg_type, len(payload)])
    raw = header + payload
    checksum = _xor_checksum(raw)
    raw = raw + bytes([checksum])
    return cobs_encode(raw)


def parse_frame(raw: bytes) -> tuple[int, bytes] | None:
    """Decode a COBS frame and verify the checksum.

    *raw* is the COBS-encoded bytes **excluding** the 0x00 delimiter.

    Returns (msg_type, payload) on success, or None on any error.
    """
    decoded = cobs_decode(raw)
    if decoded is None or len(decoded) < 3:
        return None

    msg_type   = decoded[0]
    payload_len = decoded[1]
    expected_total = 2 + payload_len + 1  # header(2) + payload + checksum

    if len(decoded) != expected_total:
        return None

    payload   = decoded[2:2 + payload_len]
    checksum  = decoded[-1]
    computed  = _xor_checksum(decoded[:-1])

    if checksum != computed:
        return None

    return (msg_type, payload)


# ---------------------------------------------------------------------------
# Sensor data decode
# ---------------------------------------------------------------------------

def decode_sensor_data(payload: bytes) -> SensorData:
    """Unpack a SENSOR_DATA payload into a SensorData dataclass."""
    if len(payload) != SENSOR_DATA_SIZE:
        raise ValueError(f"Expected {SENSOR_DATA_SIZE} bytes, got {len(payload)}")

    (timestamp_ms,
     ax, ay, az,
     gx, gy, gz,
     kalman_angle,
     encoder_left_cumulative,
     encoder_right_cumulative,
     ultrasonic_cm,
     battery_voltage,
     motion_mode,
     function_mode,
     left_ir_obstacle,
     right_ir_obstacle) = struct.unpack(SENSOR_DATA_FMT, payload)

    return SensorData(
        timestamp_ms=timestamp_ms,
        ax=ax, ay=ay, az=az,
        gx=gx, gy=gy, gz=gz,
        kalman_angle=kalman_angle,
        encoder_left_cumulative=encoder_left_cumulative,
        encoder_right_cumulative=encoder_right_cumulative,
        ultrasonic_cm=ultrasonic_cm,
        battery_voltage=battery_voltage,
        motion_mode=motion_mode,
        function_mode=function_mode,
        left_ir_obstacle=bool(left_ir_obstacle),
        right_ir_obstacle=bool(right_ir_obstacle),
    )


# ---------------------------------------------------------------------------
# Command encoders
# ---------------------------------------------------------------------------

def encode_cmd_motion(motion_mode: int, function_mode: int) -> bytes:
    """Build the wire frame for CMD_MOTION (msg type 0x02)."""
    payload = bytes([motion_mode & 0xFF, function_mode & 0xFF])
    return build_frame(MSG_CMD_MOTION, payload)


def encode_cmd_reset_odom() -> bytes:
    """Build the wire frame for CMD_RESET_ODOM (msg type 0x03, no payload)."""
    return build_frame(MSG_CMD_RESET_ODOM, b"")


def encode_cmd_velocity(linear_mm_s: int, angular_mrad_s: int) -> bytes:
    """Build the wire frame for CMD_VELOCITY (msg type 0x05, 4-byte payload).

    Both arguments must be pre-clamped to int16 range [-32768, 32767] by the caller.
    payload = int16 linear_mm_s (little-endian) + int16 angular_mrad_s (little-endian)
    """
    payload = struct.pack("<hh", linear_mm_s, angular_mrad_s)
    return build_frame(MSG_CMD_VELOCITY, payload)
