#ifndef MOTOR_H
#define MOTOR_H

#include "main.h"

#define MAX_CURR 0.3f
#define RPM_6V 590.0f
#define CURR_6V 0.1f
#define RESISTANCE 6.0f / 1.6f

#define MOTOR1_DIR -1
#define MOTOR2_DIR 1

const float kE = (6.0f - RESISTANCE * CURR_6V) /
                 (RPM_6V * (2 * M_PI / 60.0f));  // volts per rad/s
const float maxVoltIncr = MAX_CURR * RESISTANCE;

void motorWrite(float linVolt, float angVolt);

#endif  // MOTOR_H