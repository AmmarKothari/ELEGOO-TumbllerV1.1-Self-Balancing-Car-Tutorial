#ifndef KalmanFilter_h
#define KalmanFilter_h

#if defined(ARDUINO) && (ARDUINO >= 100)
#include <Arduino.h>
#else
#include <WProgram.h>
#endif

class KalmanFilter
{
public:
  void Yiorderfilter(float angle_m, float gyro_m,float dt,float K1);
  void Kalman_Filter(float angle_m, float gyro_m,float dt,float Q_angle,float Q_gyro,float R_angle,float C_0);
  void Angle(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz, float dt, float Q_angle, float Q_gyro, float R_angle, float C_0, float K1);

  // Gyro zero-rate offsets in raw LSB; set by carInitialize() calibration.
  // Defaults reproduce the original hardcoded values so the filter works
  // before calibration data is available.
  float gyro_x_bias = 128.1f;
  float gyro_z_bias = 0.0f;

  float Gyro_x, Gyro_y, Gyro_z;
  float accelz = 0;
  float angle;
  float angle6;
private:
  float angle_err, q_bias;
  float Pdot[4] = { 0, 0, 0, 0};
  float P[2][2] = {{ 1, 0 }, { 0, 1 }};
  float PCt_0, PCt_1, E, K_0, K_1, t_0, t_1;
  float angle_dot;
};

#endif