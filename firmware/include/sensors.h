#pragma once

#include <stdbool.h>

extern float distance_cm;
extern bool left_is_obstacle;
extern bool right_is_obstacle;
extern float g_battery_voltage;

void sensorsInit(void);

void ultrasonicUpdate(void);

void irObstacleUpdate(void);

void voltageMeasure(void);

void leftReceive(void);

void rightReceive(void);

void measureDistance(void);
