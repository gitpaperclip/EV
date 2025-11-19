#ifndef LOCALIZER_H
#define LOCALIZER_H

#include "main.h"

const float CM_PER_RAD =
    (5.31) / 2.0f;  // Wheel radius in cm, given 52.71mm dia wheels
const float GYRO_OFFSET = -0.03588f;

void printGyroCalibration();

extern float posX;     // cm
extern float posY;     // cm
extern float heading;  // rad

// Low-level values for predictive current limiting and derivative control
extern float vel1;    // rad/s (wheel)
extern float vel2;    // rad/s (wheel)
extern float angvel;  // rad/s (robot)
extern float dt;      // sec

void resetLocalizer();
void updateLocalizer();

#endif  // LOCALIZER_H