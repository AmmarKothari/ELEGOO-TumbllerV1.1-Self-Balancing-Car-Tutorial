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
// PID tuning constants — use float not double (avr-gcc double == float
// already, but float is explicit and avoids any toolchain surprises)
// ---------------------------------------------------------------------------
static float kp_balance = KP_BALANCE;
static float kd_balance = KD_BALANCE;
static float kp_speed   = KP_SPEED;
static float ki_speed   = KI_SPEED;
static float kp_turn    = KP_TURN;
static float kd_turn    = KD_TURN;

// Mechanical balance point in degrees; updated by carCalibrate().
static float angle_zero = 0.0f;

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
// Speed-loop persistent state (file-scope, all float)
// ---------------------------------------------------------------------------
static int   encoder_left_pulse_num_speed  = 0;
static int   encoder_right_pulse_num_speed = 0;
static int   speed_control_period_count    = 0;
static float car_speed_integeral           = 0.0f;
static float speed_filter                  = 0.0f;
static float speed_filter_old              = 0.0f;
static float speed_control_output          = 0.0f;
static float rotation_control_output       = 0.0f;
static float pwm_left                      = 0.0f;
static float pwm_right                     = 0.0f;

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
// Helper: apply motor dead-band compensation.
// If the commanded value is non-zero but below the stiction threshold,
// raise it to MIN_PWM_DEADBAND so the motor actually moves.
// ---------------------------------------------------------------------------
static inline float applyDeadband(float v)
{
    if (v > 0.0f && v < (float)MIN_PWM_DEADBAND) return (float)MIN_PWM_DEADBAND;
    if (v < 0.0f && v > -(float)MIN_PWM_DEADBAND) return -(float)MIN_PWM_DEADBAND;
    return v;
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

    // Update cumulative odometry based on the direction the motor was spinning.
    if (pwm_left < 0.0f) {
        encoder_left_cumulative -= (int32_t)l;
    } else {
        encoder_left_cumulative += (int32_t)l;
    }
    if (pwm_right < 0.0f) {
        encoder_right_cumulative -= (int32_t)r;
    } else {
        encoder_right_cumulative += (int32_t)r;
    }

    // Speed-loop accumulators (directional).
    encoder_left_pulse_num_speed  += (pwm_left  < 0.0f) ? -(int)l : (int)l;
    encoder_right_pulse_num_speed += (pwm_right < 0.0f) ? -(int)r : (int)r;

    // --- IMU read --------------------------------------------------------------
    int16_t ax, ay, az, gx, gy, gz;
    mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);

    // Kalman filter — uses calibrated gyro_x_bias / gyro_z_bias set in carInitialize().
    kalmanfilter.Angle(ax, ay, az, gx, gy, gz,
                       0.005f,  // dt  = 5 ms
                       0.001f,  // Q_angle
                       0.005f,  // Q_gyro
                       0.5f,    // R_angle
                       1.0f,    // C_0
                       0.05f);  // K1

    // Copy to globals for telemetry (read by main loop under noInterrupts guard).
    g_ax = ax; g_ay = ay; g_az = az;
    g_gx = gx; g_gy = gy; g_gz = gz;
    g_kalman_angle = kalmanfilter.angle;

    // --- Balance (tilt) PID ---------------------------------------------------
    float balance_control_output =
        kp_balance * (kalmanfilter.angle - angle_zero) +
        kd_balance *  kalmanfilter.Gyro_x;

    // --- Speed loop (every 8th call = every 40 ms) ----------------------------
    speed_control_period_count++;
    if (speed_control_period_count >= 8) {
        speed_control_period_count = 0;

        float car_speed = (encoder_left_pulse_num_speed + encoder_right_pulse_num_speed) * 0.5f;
        encoder_left_pulse_num_speed  = 0;
        encoder_right_pulse_num_speed = 0;

        // Low-pass filter on measured speed (IIR, α = 0.3).
        speed_filter     = speed_filter_old * 0.7f + car_speed * 0.3f;
        speed_filter_old = speed_filter;

        // Anti-windup: only integrate when the PWM output is not saturated.
        // If either motor is against the rail, accumulating more integrator
        // error only increases the overshoot after saturation clears.
        bool saturated = (pwm_left >= 255.0f || pwm_left <= -255.0f ||
                          pwm_right >= 255.0f || pwm_right <= -255.0f);
        if (!saturated) {
            car_speed_integeral += speed_filter - (float)setting_car_speed;
            if (car_speed_integeral >  3000.0f) car_speed_integeral =  3000.0f;
            if (car_speed_integeral < -3000.0f) car_speed_integeral = -3000.0f;
        }

        speed_control_output    = -kp_speed * speed_filter - ki_speed * car_speed_integeral;
        rotation_control_output = (float)setting_turn_speed + kd_turn * kalmanfilter.Gyro_z;
    }

    // --- PWM mix --------------------------------------------------------------
    pwm_left  = balance_control_output - speed_control_output - rotation_control_output;
    pwm_right = balance_control_output - speed_control_output + rotation_control_output;

    if (pwm_left  >  255.0f) pwm_left  =  255.0f;
    if (pwm_left  < -255.0f) pwm_left  = -255.0f;
    if (pwm_right >  255.0f) pwm_right =  255.0f;
    if (pwm_right < -255.0f) pwm_right = -255.0f;

    // --- Fall detection -------------------------------------------------------
    if (motion_mode != START && motion_mode != STOP &&
        (kalmanfilter.angle < BALANCE_ANGLE_MIN || kalmanfilter.angle > BALANCE_ANGLE_MAX))
    {
        motion_mode = STOP;
        carStop();
        return;
    }

    // --- Motor output ---------------------------------------------------------
    if (motion_mode == STOP) {
        car_speed_integeral = 0.0f;
        setting_car_speed   = 0;
        pwm_left            = 0.0f;
        pwm_right           = 0.0f;
        carStop();
    } else {
        // Dead-band compensation: raise sub-threshold commands to MIN_PWM_DEADBAND
        // so the motor actually turns instead of stalling with heat-dissipating current.
        float out_left  = applyDeadband(pwm_left);
        float out_right = applyDeadband(pwm_right);

        // Left motor
        if (out_left < 0.0f) {
            digitalWrite(AIN1, 1);
            analogWrite(PWMA_LEFT, (uint8_t)(-out_left));
        } else {
            digitalWrite(AIN1, 0);
            analogWrite(PWMA_LEFT, (uint8_t)(out_left));
        }
        // Right motor
        if (out_right < 0.0f) {
            digitalWrite(BIN1, 1);
            analogWrite(PWMB_RIGHT, (uint8_t)(-out_right));
        } else {
            digitalWrite(BIN1, 0);
            analogWrite(PWMB_RIGHT, (uint8_t)(out_right));
        }
        digitalWrite(STBY_PIN, HIGH); // motors enabled
    }
}

// ---------------------------------------------------------------------------
// carCalibrate – called once from setup() after the IMU settle delay.
// Averages ANGLE_CALIB_SAMPLES Kalman angle readings to find the true
// mechanical balance point (angle_zero) for this specific robot.
// ---------------------------------------------------------------------------
void carCalibrate()
{
    float sum = 0.0f;
    for (int i = 0; i < ANGLE_CALIB_SAMPLES; i++) {
        noInterrupts();
        float a = g_kalman_angle;
        interrupts();
        sum += a;
        delay(10); // 10 ms between samples → 600 ms total at 60 samples
    }
    noInterrupts();
    angle_zero = sum / (float)ANGLE_CALIB_SAMPLES;
    interrupts();
}

// ---------------------------------------------------------------------------
// carInitialize
// ---------------------------------------------------------------------------
void carInitialize()
{
    pinMode(AIN1,       OUTPUT);
    pinMode(BIN1,       OUTPUT);
    pinMode(PWMA_LEFT,  OUTPUT);
    pinMode(PWMB_RIGHT, OUTPUT);
    pinMode(STBY_PIN,   OUTPUT);
    carStop();

    // 400 kHz I2C — halves the getMotion6() read time vs. 100 kHz default,
    // keeping the 5 ms ISR budget well within reach.
    Wire.begin();
    Wire.setClock(400000UL);

    mpu.initialize();

    // Hardware DLPF at 20 Hz cuts IMU noise before the Kalman filter sees it.
    // At 200 Hz control loop rate, 20 Hz is a conservative anti-alias setting
    // that attenuates vibration while preserving balance-relevant dynamics.
    mpu.setDLPFMode(MPU6050_DLPF_BW_20);

    // Gyro zero-rate calibration: average GYRO_CALIB_SAMPLES readings while
    // the robot is stationary to find the per-unit offset.  The sensor must
    // be held still during carInitialize() for this to be accurate.
    {
        int32_t gx_sum = 0;
        int32_t gz_sum = 0;
        int16_t ax, ay, az, gx, gy, gz;
        for (int i = 0; i < GYRO_CALIB_SAMPLES; i++) {
            mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
            gx_sum += gx;
            gz_sum += gz;
            delay(5); // match ISR period so thermal/mechanical noise averages out
        }
        kalmanfilter.gyro_x_bias = (float)gx_sum / (float)GYRO_CALIB_SAMPLES;
        kalmanfilter.gyro_z_bias = (float)gz_sum / (float)GYRO_CALIB_SAMPLES;
    }

    attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A_PIN), encoderCountLeftA, CHANGE);
    attachPinChangeInterrupt(ENCODER_RIGHT_A_PIN, encoderCountRightA, CHANGE);

    MsTimer2::set(5, balanceCar);
    MsTimer2::start();
}
