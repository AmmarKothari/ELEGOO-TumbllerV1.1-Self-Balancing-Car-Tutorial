#pragma once

#include <stdint.h>
#include "modes.h"

#ifndef KP_BALANCE
#define KP_BALANCE 55.0
#endif

#ifndef KD_BALANCE
#define KD_BALANCE 0.75
#endif

#ifndef KP_SPEED
#define KP_SPEED 10.0
#endif

#ifndef KI_SPEED
#define KI_SPEED 0.26
#endif

#ifndef KP_TURN
#define KP_TURN 2.5
#endif

#ifndef KD_TURN
#define KD_TURN 0.5
#endif

#define BALANCE_ANGLE_MIN -22.0f
#define BALANCE_ANGLE_MAX  22.0f

// Minimum PWM that overcomes motor stiction on the TB6612FNG + stock motors.
// Commands smaller than this (but non-zero) are raised to this threshold to
// eliminate the dead zone where the controller outputs power but wheels stall.
// Tune per-robot: lower = smoother near balance, higher = less dead zone.
#ifndef MIN_PWM_DEADBAND
#define MIN_PWM_DEADBAND 30
#endif

// Number of gyro samples averaged at startup to determine zero-rate offset.
#ifndef GYRO_CALIB_SAMPLES
#define GYRO_CALIB_SAMPLES 100
#endif

// Number of angle samples averaged by carCalibrate() to find mechanical zero.
#ifndef ANGLE_CALIB_SAMPLES
#define ANGLE_CALIB_SAMPLES 60
#endif

extern volatile uint32_t encoder_count_left_a;
extern volatile uint32_t encoder_count_right_a;
extern volatile int32_t encoder_left_cumulative;
extern volatile int32_t encoder_right_cumulative;

extern int16_t g_ax, g_ay, g_az;
extern int16_t g_gx, g_gy, g_gz;
extern float g_kalman_angle;

extern volatile int setting_car_speed;
extern volatile int setting_turn_speed;

extern volatile MOTION_MODE motion_mode;
extern volatile FUNCTION_MODE function_mode;

void carInitialize(void);

/** Average ANGLE_CALIB_SAMPLES readings of g_kalman_angle and store the
 *  result as angle_zero.  Call once from setup() after carInitialize()
 *  and a sufficient IMU settle delay (≥ 2 s). */
void carCalibrate(void);

void balanceCar(void);

void encoderCountLeftA(void);

void encoderCountRightA(void);

void carStop(void);

void carForward(uint8_t speed);

void carBack(uint8_t speed);
