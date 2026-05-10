#include <Arduino.h>
#include <Wire.h>
#include <MPU6050.h>
#include <KalmanFilter.h>
#include <MsTimer2.h>
#include <PinChangeInt.h>
#include "pins.h"
#include "modes.h"
#include "balance.h"

// ---------------------------------------------------------------------------
// File-scope objects
// ---------------------------------------------------------------------------
static MPU6050      mpu;
static KalmanFilter kalmanfilter;

// ---------------------------------------------------------------------------
// PID tuning constants
// ---------------------------------------------------------------------------
static double kp_balance = KP_BALANCE;
static double kd_balance = KD_BALANCE;
static double kp_speed   = KP_SPEED;
static double ki_speed   = KI_SPEED;
static double kp_turn    = KP_TURN;
static double kd_turn    = KD_TURN;

static double angle_zero            = 0.0;
static double angular_velocity_zero = 0.0;

// ---------------------------------------------------------------------------
// Global variable definitions (matching balance.h externs)
// ---------------------------------------------------------------------------
volatile uint32_t encoder_count_left_a  = 0;
volatile uint32_t encoder_count_right_a = 0;
volatile int32_t  encoder_left_cumulative  = 0;
volatile int32_t  encoder_right_cumulative = 0;

int16_t g_ax = 0, g_ay = 0, g_az = 0;
int16_t g_gx = 0, g_gy = 0, g_gz = 0;
float   g_kalman_angle = 0.0f;

volatile int          setting_car_speed = 0;
volatile int          setting_turn_speed = 0;
volatile MOTION_MODE  motion_mode  = START;
volatile FUNCTION_MODE function_mode = IDLE;

// ---------------------------------------------------------------------------
// Speed-loop persistent state (file-scope)
// ---------------------------------------------------------------------------
static int    encoder_left_pulse_num_speed  = 0;
static int    encoder_right_pulse_num_speed = 0;
static int    speed_control_period_count    = 0;
static double car_speed_integeral           = 0.0;
static double speed_filter                  = 0.0;
static double speed_filter_old              = 0.0;
static double speed_control_output          = 0.0;
static double rotation_control_output       = 0.0;
static double pwm_left                      = 0.0;
static double pwm_right                     = 0.0;

// ---------------------------------------------------------------------------
// Encoder ISRs
// ---------------------------------------------------------------------------
void encoderCountLeftA()
{
    encoder_count_left_a++;
}

void encoderCountRightA()
{
    encoder_count_right_a++;
}

// ---------------------------------------------------------------------------
// Motor helpers
// ---------------------------------------------------------------------------
void carStop()
{
    digitalWrite(AIN1,     HIGH);
    digitalWrite(BIN1,     LOW);
    digitalWrite(STBY_PIN, HIGH);
    analogWrite(PWMA_LEFT,  0);
    analogWrite(PWMB_RIGHT, 0);
}

void carForward(uint8_t speed)
{
    digitalWrite(AIN1, 0);
    digitalWrite(BIN1, 0);
    analogWrite(PWMA_LEFT,  speed);
    analogWrite(PWMB_RIGHT, speed);
}

void carBack(uint8_t speed)
{
    digitalWrite(AIN1, 1);
    digitalWrite(BIN1, 1);
    analogWrite(PWMA_LEFT,  speed);
    analogWrite(PWMB_RIGHT, speed);
}

// ---------------------------------------------------------------------------
// balanceCar – 5 ms periodic ISR via MsTimer2
// ---------------------------------------------------------------------------
void balanceCar()
{
    // Interrupts are already disabled when an AVR ISR runs.
    // Do NOT call sei() here — that would allow MsTimer2 to re-enter balanceCar,
    // corrupting all PID state (speed_filter, integrators, pwm_left/right).

    // --- Encoder accumulation --------------------------------------------------
    // Snapshot and zero encoder counts atomically (interrupts already off).
    uint32_t l = encoder_count_left_a;
    uint32_t r = encoder_count_right_a;
    encoder_count_left_a  = 0;
    encoder_count_right_a = 0;

    // Update cumulative odometry based on the direction the motor was spinning
    if (pwm_left < 0) {
        encoder_left_cumulative -= (int32_t)l;
    } else {
        encoder_left_cumulative += (int32_t)l;
    }
    if (pwm_right < 0) {
        encoder_right_cumulative -= (int32_t)r;
    } else {
        encoder_right_cumulative += (int32_t)r;
    }

    // Speed-loop accumulators (directional)
    encoder_left_pulse_num_speed  += (pwm_left  < 0) ? -(int)l : (int)l;
    encoder_right_pulse_num_speed += (pwm_right < 0) ? -(int)r : (int)r;

    // --- IMU read --------------------------------------------------------------
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    // Kalman filter
    kalmanfilter.Angle(ax, ay, az, gx, gy, gz,
                       0.005f,  // dt
                       0.001f,  // Q_angle
                       0.005f,  // Q_gyro
                       0.5f,    // R_angle
                       1.0f,    // C_0
                       0.05f);  // K1

    // Copy to globals for telemetry
    g_ax = ax; g_ay = ay; g_az = az;
    g_gx = gx; g_gy = gy; g_gz = gz;
    g_kalman_angle = kalmanfilter.angle;

    // --- Balance (tilt) PID ---------------------------------------------------
    double balance_control_output =
        kp_balance * (kalmanfilter.angle - angle_zero) +
        kd_balance * (kalmanfilter.Gyro_x - angular_velocity_zero);

    // --- Speed loop (every 8th call = every 40 ms) ----------------------------
    speed_control_period_count++;
    if (speed_control_period_count >= 8) {
        speed_control_period_count = 0;

        double car_speed = (encoder_left_pulse_num_speed + encoder_right_pulse_num_speed) * 0.5;
        encoder_left_pulse_num_speed  = 0;
        encoder_right_pulse_num_speed = 0;

        speed_filter     = speed_filter_old * 0.7 + car_speed * 0.3;
        speed_filter_old = speed_filter;

        car_speed_integeral += speed_filter;
        car_speed_integeral += -setting_car_speed;
        if (car_speed_integeral >  3000.0) car_speed_integeral =  3000.0;
        if (car_speed_integeral < -3000.0) car_speed_integeral = -3000.0;

        speed_control_output    = -kp_speed * speed_filter - ki_speed * car_speed_integeral;
        rotation_control_output = setting_turn_speed + kd_turn * kalmanfilter.Gyro_z;
    }

    // --- PWM mix --------------------------------------------------------------
    pwm_left  = balance_control_output - speed_control_output - rotation_control_output;
    pwm_right = balance_control_output - speed_control_output + rotation_control_output;

    if (pwm_left  >  255.0) pwm_left  =  255.0;
    if (pwm_left  < -255.0) pwm_left  = -255.0;
    if (pwm_right >  255.0) pwm_right =  255.0;
    if (pwm_right < -255.0) pwm_right = -255.0;

    // --- Fall detection -------------------------------------------------------
    if (motion_mode != START && motion_mode != STOP &&
        (kalmanfilter.angle < BALANCE_ANGLE_MIN || kalmanfilter.angle > BALANCE_ANGLE_MAX))
    {
        motion_mode = STOP;
        carStop();
    }

    // --- Motor output ---------------------------------------------------------
    if (motion_mode == STOP) {
        car_speed_integeral = 0.0;
        setting_car_speed   = 0;
        pwm_left            = 0.0;
        pwm_right           = 0.0;
        carStop();
    } else {
        // Left motor
        if (pwm_left < 0.0) {
            digitalWrite(AIN1, 1);
            analogWrite(PWMA_LEFT, (uint8_t)(-pwm_left));
        } else {
            digitalWrite(AIN1, 0);
            analogWrite(PWMA_LEFT, (uint8_t)(pwm_left));
        }
        // Right motor
        if (pwm_right < 0.0) {
            digitalWrite(BIN1, 1);
            analogWrite(PWMB_RIGHT, (uint8_t)(-pwm_right));
        } else {
            digitalWrite(BIN1, 0);
            analogWrite(PWMB_RIGHT, (uint8_t)(pwm_right));
        }
        digitalWrite(STBY_PIN, HIGH); // motors enabled
    }
}

// ---------------------------------------------------------------------------
// carInitialize
// ---------------------------------------------------------------------------
void carInitialize()
{
    pinMode(AIN1,      OUTPUT);
    pinMode(BIN1,      OUTPUT);
    pinMode(PWMA_LEFT,  OUTPUT);
    pinMode(PWMB_RIGHT, OUTPUT);
    pinMode(STBY_PIN,  OUTPUT);
    carStop();

    Wire.begin();
    mpu.initialize();

    attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A_PIN), encoderCountLeftA, CHANGE);
    attachPinChangeInterrupt(ENCODER_RIGHT_A_PIN, encoderCountRightA, CHANGE);

    MsTimer2::set(5, balanceCar);
    MsTimer2::start();
}
