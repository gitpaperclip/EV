#ifndef CONTROL_H
#define CONTROL_H

#include "localizer.h"
#include "main.h"
#include "motor.h"

#define CURVE_DIA 70.0f         // cm
#define TRACK_LENGTH 694.0f     // cm
#define TARGET_TIME 10.0f       // seconds
#define VEL_MARGIN 1.5f         // accounts for accel, decel, friction
#define ENDSCRIPT_LENGTH 50.0f  // cm

void resetControl();
void updateControl();

const float kP_h = 2.8f;
const float kD_h = 0.05f;
const float kP_x = 0.4f;
const float kP_y_end = 0.1f;
const float kP_y = 0.02f;
const float kP_v = 1.0f;
const float kP_x_end = 1.0f;

// Distance for trapezoidal profile with curve angle 45deg
const float targVel =
    (TRACK_LENGTH - CURVE_DIA * 2.0f + CURVE_DIA * M_SQRT2 * 2.0f) /
    TARGET_TIME;                                  // cm/s
const float voltPerCmPerSec = (kE / CM_PER_RAD);  // volts per (cm/s)
const float targVelVolt = (targVel * voltPerCmPerSec) * VEL_MARGIN;  // volts

#endif  // CONTROL_H