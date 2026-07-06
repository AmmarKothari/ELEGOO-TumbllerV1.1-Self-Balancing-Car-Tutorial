#include <Arduino.h>
#include <string.h>
#include "protocol.h"

// ---------------------------------------------------------------------------
// compute_checksum – XOR of all bytes
// ---------------------------------------------------------------------------
static uint8_t compute_checksum(const uint8_t *data, uint8_t len)
{
    uint8_t cs = 0;
    for (uint8_t i = 0; i < len; i++) {
        cs ^= data[i];
    }
    return cs;
}

// ---------------------------------------------------------------------------
// cobs_encode
//
// Standard COBS algorithm.  src must not contain 0x00 (COBS works on
// arbitrary data including 0x00, encoding them as offsets).
//
// Returns total bytes written to dst, including the trailing 0x00 delimiter.
// dst must be at least src_len + 2 bytes.
// ---------------------------------------------------------------------------
uint8_t cobs_encode(const uint8_t *src, uint8_t src_len, uint8_t *dst)
{
    uint8_t  write_idx  = 0;          // current write position in dst
    uint8_t  code_idx   = 0;          // position of the last code byte in dst
    uint8_t  code       = 1;          // distance to the next 0x00 (or end)

    dst[write_idx++] = 0x01;          // placeholder code byte
    code_idx = 0;

    for (uint8_t i = 0; i < src_len; i++) {
        if (src[i] == 0x00) {
            // Finalise previous block
            dst[code_idx] = code;
            code_idx      = write_idx;
            dst[write_idx++] = 0x01; // next placeholder
            code = 1;
        } else {
            dst[write_idx++] = src[i];
            code++;
            if (code == 0xFF) {
                // Maximum block length reached; flush
                dst[code_idx] = code;
                code_idx      = write_idx;
                dst[write_idx++] = 0x01;
                code = 1;
            }
        }
    }
    dst[code_idx] = code;             // finalise last block
    dst[write_idx++] = 0x00;          // trailing delimiter

    return write_idx;
}

// ---------------------------------------------------------------------------
// cobs_decode
//
// src should be the COBS-encoded data WITHOUT the trailing 0x00 delimiter.
// Returns decoded length, or 0 on error.
// ---------------------------------------------------------------------------
uint8_t cobs_decode(const uint8_t *src, uint8_t src_len, uint8_t *dst)
{
    if (src_len == 0) return 0;

    uint8_t read_idx  = 0;
    uint8_t write_idx = 0;

    while (read_idx < src_len) {
        uint8_t code = src[read_idx++];
        if (code == 0x00) return 0; // invalid: 0x00 inside COBS stream

        // Copy (code-1) non-zero bytes
        for (uint8_t i = 1; i < code; i++) {
            if (read_idx >= src_len) return 0; // truncated
            dst[write_idx++] = src[read_idx++];
        }

        // Insert 0x00 unless this is the final block
        if (code < 0xFF && read_idx < src_len) {
            dst[write_idx++] = 0x00;
        }
    }

    return write_idx;
}

// ---------------------------------------------------------------------------
// proto_build_sensor_data
// ---------------------------------------------------------------------------
uint8_t proto_build_sensor_data(const SensorDataPayload *p, uint8_t *out_buf)
{
    // Raw frame: [msg_type, payload_len, <payload 40 bytes>, checksum]
    // Total raw: 1 + 1 + 40 + 1 = 43 bytes
    uint8_t raw[PROTO_MAX_RAW_FRAME];
    uint8_t idx = 0;

    raw[idx++] = MSG_SENSOR_DATA;
    raw[idx++] = SENSOR_DATA_PAYLOAD_LEN;
    memcpy(&raw[idx], p, SENSOR_DATA_PAYLOAD_LEN);
    idx += SENSOR_DATA_PAYLOAD_LEN;
    raw[idx] = compute_checksum(raw, idx); // checksum over all preceding bytes
    idx++;

    return cobs_encode(raw, idx, out_buf);
}

// ---------------------------------------------------------------------------
// proto_build_heartbeat
// ---------------------------------------------------------------------------
uint8_t proto_build_heartbeat(uint32_t uptime_ms, uint8_t *out_buf)
{
    // Raw frame: [MSG_HEARTBEAT, 4, <uptime_ms LE 4 bytes>, checksum]
    // Total raw: 1 + 1 + 4 + 1 = 7 bytes
    uint8_t raw[8];
    uint8_t idx = 0;

    raw[idx++] = MSG_HEARTBEAT;
    raw[idx++] = HEARTBEAT_PAYLOAD_LEN;
    // Little-endian uint32
    raw[idx++] = (uint8_t)(uptime_ms);
    raw[idx++] = (uint8_t)(uptime_ms >> 8);
    raw[idx++] = (uint8_t)(uptime_ms >> 16);
    raw[idx++] = (uint8_t)(uptime_ms >> 24);
    raw[idx] = compute_checksum(raw, idx);
    idx++;

    return cobs_encode(raw, idx, out_buf);
}

// ---------------------------------------------------------------------------
// proto_send_debug
//
// Encodes msg as a MSG_DEBUG COBS frame and writes it directly to Serial.
// Strings longer than DEBUG_MAX_PAYLOAD_LEN are silently truncated.
// Safe to call from loop() only — do NOT call from inside the ISR.
// ---------------------------------------------------------------------------
void proto_send_debug(const char *msg)
{
    uint8_t payload_len = (uint8_t)strnlen(msg, DEBUG_MAX_PAYLOAD_LEN);

    // Raw frame: [MSG_DEBUG, payload_len, <string bytes>, checksum]
    // Maximum raw size: 1 + 1 + DEBUG_MAX_PAYLOAD_LEN + 1 = 35 bytes
    uint8_t raw[2 + DEBUG_MAX_PAYLOAD_LEN + 1];
    uint8_t idx = 0;

    raw[idx++] = MSG_DEBUG;
    raw[idx++] = payload_len;
    memcpy(&raw[idx], msg, payload_len);
    idx += payload_len;
    raw[idx] = compute_checksum(raw, idx);
    idx++;

    // Wire frame: COBS overhead ≤ 2 bytes → maximum 37 bytes
    uint8_t wire[2 + DEBUG_MAX_PAYLOAD_LEN + 3];
    uint8_t wire_len = cobs_encode(raw, idx, wire);
    Serial.write(wire, wire_len);
}

// ---------------------------------------------------------------------------
// proto_parse_frame
//
// raw     – decoded (COBS-removed) frame bytes
// raw_len – number of bytes in raw
// Returns the msg_type byte on success, 0x00 for unknown type,
//         0xFF on checksum mismatch.
// ---------------------------------------------------------------------------
uint8_t proto_parse_frame(const uint8_t *raw, uint8_t raw_len,
                           CmdMotionPayload *cmd_motion, uint8_t *reset_odom,
                           CmdVelocityPayload *cmd_vel)
{
    if (raw_len < 3) return 0x00; // minimum: type + len + checksum

    // Verify checksum: XOR of all bytes except the last should equal the last
    uint8_t expected = compute_checksum(raw, raw_len - 1);
    if (expected != raw[raw_len - 1]) return 0xFF;

    uint8_t msg_type    = raw[0];
    uint8_t payload_len = raw[1];

    // Guard: make sure payload fits within the frame
    if ((uint8_t)(2u + payload_len + 1u) != raw_len) return 0x00;

    const uint8_t *payload = &raw[2];

    switch (msg_type) {
    case MSG_CMD_MOTION:
        if (payload_len < CMD_MOTION_PAYLOAD_LEN) return 0x00;
        cmd_motion->motion_mode   = payload[0];
        cmd_motion->function_mode = payload[1];
        return MSG_CMD_MOTION;

    case MSG_CMD_RESET_ODOM:
        *reset_odom = 1;
        return MSG_CMD_RESET_ODOM;

    case MSG_CMD_VELOCITY:
        if (payload_len < CMD_VELOCITY_PAYLOAD_LEN) return 0x00;
        memcpy(cmd_vel, payload, sizeof(CmdVelocityPayload));
        return MSG_CMD_VELOCITY;

    default:
        return 0x00;
    }
}
