#include <Arduino.h>
#define LIBCALL_PINCHANGEINT
#include <PinChangeInt.h>
#include "pins.h"
#include "sensors.h"

// ---------------------------------------------------------------------------
// Exported globals (matching sensors.h externs)
// ---------------------------------------------------------------------------
float distance_cm       = 0.0f;
bool  left_is_obstacle  = false;
bool  right_is_obstacle = false;
float g_battery_voltage = 0.0f;

// ---------------------------------------------------------------------------
// IR obstacle – 10-sample sliding window per sensor
// ---------------------------------------------------------------------------
static bool    left_flag[10]       = {};
static bool    right_flag[10]      = {};
static uint8_t left_count_flag     = 0;
static uint8_t right_count_flag    = 0;
static uint8_t left_index          = 0;
static uint8_t right_index         = 0;

// ---------------------------------------------------------------------------
// Ultrasonic state machine
// ---------------------------------------------------------------------------
static volatile unsigned long echo_start    = 0;
static volatile unsigned long echo_end      = 0;
static volatile bool          echo_received = false;
static unsigned long          trig_time     = 0;
static bool                   trig_sent     = false;

// ---------------------------------------------------------------------------
// IR timing / receive-edge counting state
// ---------------------------------------------------------------------------
static unsigned long  ir_send_time        = 0;
static volatile uint8_t left_receive_flag  = 0;
static volatile uint8_t right_receive_flag = 0;
static unsigned long  left_count_time      = 0;
static unsigned long  right_count_time     = 0;

// ---------------------------------------------------------------------------
// Voltage timing
// ---------------------------------------------------------------------------
static unsigned long vol_measure_time = 0;

// ---------------------------------------------------------------------------
// Forward declarations for ISRs used in sensorsInit
// ---------------------------------------------------------------------------
void measureDistance(void);
void leftReceive(void);
void rightReceive(void);

// ---------------------------------------------------------------------------
// sensorsInit
// ---------------------------------------------------------------------------
void sensorsInit()
{
    analogReference(INTERNAL); // 1.1 V internal reference for voltage divider

    // Ultrasonic
    pinMode(TRIG_PIN, OUTPUT);
    pinMode(ECHO_PIN, INPUT);
    attachPinChangeInterrupt(ECHO_PIN, measureDistance, CHANGE);

    // IR obstacle
    pinMode(IR_SEND_PIN, OUTPUT);
    pinMode(LEFT_RECEIVE_PIN,  INPUT);
    pinMode(RIGHT_RECEIVE_PIN, INPUT);
    attachPinChangeInterrupt(LEFT_RECEIVE_PIN,  leftReceive,  CHANGE);
    attachPinChangeInterrupt(RIGHT_RECEIVE_PIN, rightReceive, CHANGE);
}

// ---------------------------------------------------------------------------
// measureDistance ISR (PCINT on ECHO_PIN, CHANGE)
// ---------------------------------------------------------------------------
void measureDistance()
{
    if (digitalRead(ECHO_PIN) == HIGH) {
        echo_start = micros();
    } else {
        echo_end      = micros();
        echo_received = true;
    }
}

// ---------------------------------------------------------------------------
// ultrasonicUpdate – non-blocking, call from loop()
// ---------------------------------------------------------------------------
void ultrasonicUpdate()
{
    unsigned long now = millis();

    // Trigger a new pulse every 50 ms
    if (now - trig_time >= 50) {
        trig_time = now;
        // Short trigger pulse
        digitalWrite(TRIG_PIN, LOW);
        delayMicroseconds(2);
        digitalWrite(TRIG_PIN, HIGH);
        delayMicroseconds(10);
        digitalWrite(TRIG_PIN, LOW);
        trig_sent = true;
    }

    // Process echo when received
    if (echo_received && trig_sent) {
        unsigned long pulse_us = echo_end - echo_start;
        // 0.017 cm/µs = speed_of_sound / 2 conversion
        float d = (float)pulse_us * 0.017f;
        if (d >= 2.0f && d <= 400.0f) {
            distance_cm = d;
        } else {
            distance_cm = 0.0f;
        }
        echo_received = false;
        trig_sent     = false;
    }
}

// ---------------------------------------------------------------------------
// send38K – emit 39 cycles of ~38 kHz IR carrier on pin
// ---------------------------------------------------------------------------
static void send38K(int pin)
{
    for (int i = 0; i < 39; i++) {
        digitalWrite(pin, LOW);
        delayMicroseconds(9);
        digitalWrite(pin, HIGH);
        delayMicroseconds(9);
    }
}

// ---------------------------------------------------------------------------
// leftFilter / rightFilter – 10-sample sliding window vote
// ---------------------------------------------------------------------------
static void leftFilter(bool value)
{
    if (left_flag[left_index]) left_count_flag--;
    if (value)                 left_count_flag++;
    left_flag[left_index] = value;
    left_index++;
    if (left_index >= 10) left_index = 0;
}

static void rightFilter(bool value)
{
    if (right_flag[right_index]) right_count_flag--;
    if (value)                   right_count_flag++;
    right_flag[right_index] = value;
    right_index++;
    if (right_index >= 10) right_index = 0;
}

// ---------------------------------------------------------------------------
// leftReceive / rightReceive ISRs
// Called on any CHANGE on the receive pin.  Each edge increments the flag
// so that irObstacleUpdate() can detect whether any signal arrived during
// the 15ms IR send window.
// ---------------------------------------------------------------------------
void leftReceive()
{
    left_receive_flag++;
}

void rightReceive()
{
    right_receive_flag++;
}

// ---------------------------------------------------------------------------
// irObstacleUpdate – non-blocking, call from loop()
// ---------------------------------------------------------------------------
void irObstacleUpdate()
{
    unsigned long now = millis();

    // Send IR burst every 15 ms, then reset receive counters
    if (now - ir_send_time >= 15) {
        ir_send_time = now;
        send38K(IR_SEND_PIN);
        left_receive_flag  = 0;
        right_receive_flag = 0;
    }

    // Evaluate IR receive flags every 50 ms
    if (now - left_count_time >= 50) {
        left_count_time = now;
        leftFilter(left_receive_flag > 0);
        left_is_obstacle = (left_count_flag >= 6);
    }

    if (now - right_count_time >= 50) {
        right_count_time = now;
        rightFilter(right_receive_flag > 0);
        right_is_obstacle = (right_count_flag >= 6);
    }
}

// ---------------------------------------------------------------------------
// voltageMeasure – non-blocking, call from loop()
// Reads the battery voltage via a voltage divider (10k + 1.5k) referenced
// against the 1.1 V internal reference.
// ---------------------------------------------------------------------------
void voltageMeasure()
{
    unsigned long now = millis();
    if (now - vol_measure_time >= 1000) {
        vol_measure_time = now;
        // Vbat = Vadc * (1.1 / 1024) * ((10 + 1.5) / 1.5)
        g_battery_voltage = (float)(analogRead(VOL_MEASURE_PIN)) * (1.1f / 1024.0f) * (11.5f / 1.5f);
    }
}
