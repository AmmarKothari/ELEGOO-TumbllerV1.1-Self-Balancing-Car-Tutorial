#pragma once

#include <stdint.h>
#include <string.h>

#define MSG_SENSOR_DATA      0x01
#define MSG_CMD_MOTION       0x02
#define MSG_CMD_RESET_ODOM   0x03
#define MSG_HEARTBEAT        0x04
#define MSG_CMD_VELOCITY     0x05
#define MSG_DEBUG            0x06

#define SENSOR_DATA_PAYLOAD_LEN  40
#define CMD_MOTION_PAYLOAD_LEN   2
#define HEARTBEAT_PAYLOAD_LEN    4
#define CMD_VELOCITY_PAYLOAD_LEN 4
#define DEBUG_MAX_PAYLOAD_LEN    32

#define PROTO_MAX_RAW_FRAME      43
#define PROTO_MAX_WIRE_FRAME     45

struct SensorDataPayload {
    uint32_t timestamp_ms;              // offset 0
    int16_t ax, ay, az;                 // offsets 4, 6, 8
    int16_t gx, gy, gz;                 // offsets 10, 12, 14
    float kalman_angle;                 // offset 16
    int32_t encoder_left_cumulative;    // offset 20
    int32_t encoder_right_cumulative;   // offset 24
    float ultrasonic_cm;                // offset 28
    float battery_voltage;              // offset 32
    uint8_t motion_mode;                // offset 36
    uint8_t function_mode;              // offset 37
    uint8_t left_ir_obstacle;           // offset 38
    uint8_t right_ir_obstacle;          // offset 39
} __attribute__((packed));

static_assert(sizeof(SensorDataPayload) == 40, "SensorDataPayload must be exactly 40 bytes");

struct CmdMotionPayload {
    uint8_t motion_mode;
    uint8_t function_mode;
};

struct HeartbeatPayload {
    uint32_t uptime_ms;
};

struct CmdVelocityPayload {
    int16_t linear_mm_s;      // signed mm/s; bridge converts from m/s
    int16_t angular_mrad_s;   // signed mrad/s; bridge converts from rad/s
} __attribute__((packed));

// Conversion from firmware velocity units to PID setpoint units.
// setting_car_speed is in encoder counts per 40 ms speed-loop period.
// setting_turn_speed is in raw PWM-scale turn units.
// TUNE these in Phase 5 once the physical robot is available.
#ifndef CMD_VEL_SPEED_SCALE
#define CMD_VEL_SPEED_SCALE  10   // mm/s  → encoder counts/period
#endif
#ifndef CMD_VEL_TURN_SCALE
#define CMD_VEL_TURN_SCALE   10   // mrad/s → PWM turn units
#endif

uint8_t cobs_encode(const uint8_t* src, uint8_t src_len, uint8_t* dst);

uint8_t cobs_decode(const uint8_t* src, uint8_t src_len, uint8_t* dst);

uint8_t proto_build_sensor_data(const SensorDataPayload* p, uint8_t* out_buf);

uint8_t proto_build_heartbeat(uint32_t uptime_ms, uint8_t* out_buf);

void proto_send_debug(const char* msg);

uint8_t proto_parse_frame(const uint8_t* raw, uint8_t raw_len,
                          CmdMotionPayload* cmd_motion, uint8_t* reset_odom,
                          CmdVelocityPayload* cmd_vel);
