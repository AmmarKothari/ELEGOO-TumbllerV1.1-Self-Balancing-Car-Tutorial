#pragma once
#include <stdint.h>

enum MOTION_MODE : uint8_t {
    STANDBY   = 0,
    FORWARD   = 1,
    BACKWARD  = 2,
    TURNLEFT  = 3,
    TURNRIGHT = 4,
    STOP      = 5,
    START     = 6,
};

enum FUNCTION_MODE : uint8_t {
    IDLE      = 0,
    IRREMOTE  = 1,
    OBSTACLE  = 2,
    FOLLOW    = 3,
    BLUETOOTH = 4,
    FOLLOW2   = 5,
};
