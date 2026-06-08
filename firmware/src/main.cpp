#include <Arduino.h>
#define LIBCALL_PINCHANGEINT
#include <PinChangeInt.h>
#include <Adafruit_NeoPixel.h>
#include "pins.h"
#include "modes.h"
#include "balance.h"
#include "sensors.h"
#include "protocol.h"

// ---------------------------------------------------------------------------
// RGB LED strip
// ---------------------------------------------------------------------------
static Adafruit_NeoPixel rgb(NUMPIXELS, RGB_PIN, NEO_GRB + NEO_KHZ800);

// ---------------------------------------------------------------------------
// Serial framing state
// ---------------------------------------------------------------------------
static uint8_t rx_buf[PROTO_MAX_WIRE_FRAME + 2];
static uint8_t rx_idx = 0;

// ---------------------------------------------------------------------------
// Telemetry timing
// ---------------------------------------------------------------------------
static uint32_t last_sensor_tx_ms  = 0;
static uint32_t last_heartbeat_ms  = 0;

// ---------------------------------------------------------------------------
// Physical mode button (KEY_MODE)
// Cycles through: 0=STANDBY/IDLE, 1=FOLLOW, 2=OBSTACLE, 3=FOLLOW2
// ---------------------------------------------------------------------------
static volatile uint8_t  key_mode      = 0;
static          uint8_t  prev_key_mode = 0xFF; // force first-run handling
static          unsigned long key_mode_time = 0;

// ---------------------------------------------------------------------------
// keyModeISR – PCINT on KEY_MODE, FALLING edge
// Debounced with 500 ms guard.
// ---------------------------------------------------------------------------
static void keyModeISR()
{
    if (millis() - key_mode_time > 500) {
        key_mode++;
        if (key_mode >= 4) key_mode = 0;  // 4 modes: 0=stop,1=follow,2=obstacle,3=follow2
        key_mode_time = millis();
    }
}

// ---------------------------------------------------------------------------
// getKeyValue
// Called from loop(); applies the current key_mode to motion/function globals.
// Returns true when the mode changed.
// ---------------------------------------------------------------------------
static bool getKeyValue()
{
    uint8_t km = key_mode; // single read (volatile)
    if (km == prev_key_mode) return false;
    prev_key_mode = km;

    noInterrupts();
    switch (km) {
    case 0:
        motion_mode   = STANDBY;
        function_mode = IDLE;
        break;
    case 1:
        function_mode = FOLLOW;
        motion_mode   = STANDBY;
        break;
    case 2:
        function_mode = OBSTACLE;
        motion_mode   = STANDBY;
        break;
    case 3:
        function_mode = FOLLOW2;
        motion_mode   = STANDBY;
        break;
    default:
        motion_mode   = STANDBY;
        function_mode = IDLE;
        break;
    }
    interrupts();
    return true;
}

// ---------------------------------------------------------------------------
// obstacleAvoidanceMode – updates motion_mode based on IR sensors
// ---------------------------------------------------------------------------
static void obstacleAvoidanceMode()
{
    if (right_is_obstacle) {
        motion_mode = TURNLEFT;
    } else if (left_is_obstacle) {
        motion_mode = TURNRIGHT;
    } else {
        motion_mode = FORWARD;
    }
}

// ---------------------------------------------------------------------------
// followMode – approach object detected by IR sensors
// Both sides = object straight ahead → drive forward
// One side only → turn toward it
// Neither → standby
// ---------------------------------------------------------------------------
static void followMode()
{
    if (left_is_obstacle && right_is_obstacle) {
        motion_mode = FORWARD;
    } else if (left_is_obstacle) {
        motion_mode = TURNLEFT;
    } else if (right_is_obstacle) {
        motion_mode = TURNRIGHT;
    } else {
        motion_mode = STANDBY;
    }
}

// ---------------------------------------------------------------------------
// buildAndSendSensorData
// Snapshots all sensor globals atomically and transmits via Serial.
// ---------------------------------------------------------------------------
static void buildAndSendSensorData()
{
    SensorDataPayload p;

    noInterrupts();
    p.timestamp_ms             = (uint32_t)millis();
    p.ax                       = g_ax;
    p.ay                       = g_ay;
    p.az                       = g_az;
    p.gx                       = g_gx;
    p.gy                       = g_gy;
    p.gz                       = g_gz;
    p.kalman_angle             = g_kalman_angle;
    p.encoder_left_cumulative  = encoder_left_cumulative;
    p.encoder_right_cumulative = encoder_right_cumulative;
    interrupts();

    // Sensor values are updated from loop (non-ISR) so no guard needed
    p.ultrasonic_cm    = distance_cm;
    p.battery_voltage  = g_battery_voltage;
    p.motion_mode      = (uint8_t)motion_mode;
    p.function_mode    = (uint8_t)function_mode;
    p.left_ir_obstacle = (uint8_t)left_is_obstacle;
    p.right_ir_obstacle= (uint8_t)right_is_obstacle;

    uint8_t out_buf[PROTO_MAX_WIRE_FRAME + 2];
    uint8_t len = proto_build_sensor_data(&p, out_buf);
    Serial.write(out_buf, len);
}

// ---------------------------------------------------------------------------
// processSerialByte
// Accumulates bytes until the COBS 0x00 delimiter (or buffer overflow),
// then decodes and dispatches the frame.
// Returns true if a valid frame was processed.
// ---------------------------------------------------------------------------
static bool processSerialByte(uint8_t b)
{
    if (rx_idx < sizeof(rx_buf)) {
        rx_buf[rx_idx++] = b;
    } else {
        // Overflow: discard buffer and restart
        rx_idx = 0;
        return false;
    }

    bool frame_processed = false;

    if (rx_idx >= (uint8_t)(PROTO_MAX_WIRE_FRAME + 2)) {
        // Buffer full without a frame delimiter — discard garbage and resync
        rx_idx = 0;
        return false;
    }

    if (b == 0x00) {
        if (rx_idx > 1) {
            // COBS-encoded data is rx_buf[0 .. rx_idx-2] (everything before the 0x00)
            uint8_t enc_len = rx_idx - 1; // bytes before the trailing 0x00
            uint8_t decoded[PROTO_MAX_RAW_FRAME + 2];
            uint8_t dec_len = cobs_decode(rx_buf, enc_len, decoded);

            if (dec_len > 0) {
                CmdMotionPayload  cmd_motion = {};
                CmdVelocityPayload cmd_vel   = {};
                uint8_t            reset_odom = 0;
                uint8_t result = proto_parse_frame(decoded, dec_len,
                                                   &cmd_motion, &reset_odom, &cmd_vel);

                if (result == MSG_CMD_MOTION) {
                    noInterrupts();
                    motion_mode   = (MOTION_MODE)cmd_motion.motion_mode;
                    function_mode = (FUNCTION_MODE)cmd_motion.function_mode;
                    interrupts();
                    frame_processed = true;
                } else if (result == MSG_CMD_RESET_ODOM) {
                    noInterrupts();
                    encoder_left_cumulative  = 0;
                    encoder_right_cumulative = 0;
                    interrupts();
                    frame_processed = true;
                } else if (result == MSG_CMD_VELOCITY) {
                    noInterrupts();
                    setting_car_speed  = (int)(cmd_vel.linear_mm_s  / CMD_VEL_SPEED_SCALE);
                    setting_turn_speed = (int)(cmd_vel.angular_mrad_s / CMD_VEL_TURN_SCALE);
                    // Use STANDBY (not STOP) for zero velocity so the ISR does not
                    // zero setting_car_speed on the next tick.  STOP is reserved for
                    // fall detection and low-battery shutdown.
                    motion_mode   = (cmd_vel.linear_mm_s == 0 && cmd_vel.angular_mrad_s == 0)
                                    ? STANDBY : FORWARD;
                    function_mode = IDLE;
                    interrupts();
                    frame_processed = true;
                }
            }
        }
        rx_idx = 0;
    }

    return frame_processed;
}

// ---------------------------------------------------------------------------
// setup
// ---------------------------------------------------------------------------
void setup()
{
    Serial.begin(115200);
    Serial.println("DBG:start");

    sensorsInit();
    Serial.println("DBG:sensors");

    pinMode(KEY_MODE, INPUT_PULLUP);
    attachPinChangeInterrupt(KEY_MODE, keyModeISR, FALLING);

    rgb.begin();
    rgb.setBrightness(50);
    rgb.show();
    Serial.println("DBG:rgb");

    carInitialize(); // starts the 5 ms MsTimer2 ISR, runs gyro bias calibration
    Serial.println("DBG:carinit");

    last_sensor_tx_ms = millis();
    last_heartbeat_ms = millis();

    delay(2000); // let IMU and Kalman filter settle before measuring angle zero
    carCalibrate(); // set angle_zero to the robot's measured mechanical balance point
    Serial.println("DBG:ready");
}

// ---------------------------------------------------------------------------
// loop
// ---------------------------------------------------------------------------
void loop()
{
    // 1. Process incoming serial bytes
    while (Serial.available()) {
        processSerialByte((uint8_t)Serial.read());
    }

    // 2. Physical button handling
    getKeyValue();

    // 3. Sensor updates (all non-blocking)
    ultrasonicUpdate();
    irObstacleUpdate();
    voltageMeasure();

    // 4. Low battery protection
    if (g_battery_voltage > 0.0f && g_battery_voltage < 7.0f) {
        noInterrupts();
        if (motion_mode != STOP) {
            motion_mode = STOP;
        }
        interrupts();
    }

    // 5. Autonomous function dispatch
    if (function_mode == OBSTACLE) {
        obstacleAvoidanceMode();
    } else if (function_mode == FOLLOW) {
        followMode();
    }

    // 6. Sensor data telemetry – 50 ms interval
    uint32_t now = millis();
    if (now - last_sensor_tx_ms >= 50) {
        last_sensor_tx_ms = now;
        buildAndSendSensorData();
    }

    // 7. Heartbeat – 1000 ms interval
    now = millis();
    if (now - last_heartbeat_ms >= 1000) {
        last_heartbeat_ms = now;
        uint8_t hb_buf[PROTO_MAX_WIRE_FRAME + 2];
        uint8_t hb_len = proto_build_heartbeat(now, hb_buf);
        Serial.write(hb_buf, hb_len);
    }
}
