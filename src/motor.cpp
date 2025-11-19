#include "motor.h"

#include "localizer.h"

float limitCurrPredictive(float vel, float newVolt) {
  float currV = kE * vel;
  float diff = newVolt - currV;
  if (diff > maxVoltIncr) {
    return currV + maxVoltIncr;
  } else if (diff < -maxVoltIncr) {
    return currV - maxVoltIncr;
  }
  return newVolt;
}

void motorWrite(float linVolt, float angVolt) {
  float vbus = rotev.getVoltage();

  float volt1 = linVolt - angVolt;
  float volt2 = linVolt + angVolt;
  rotev.motorWrite1(limitCurrPredictive(vel1, volt1) / vbus * MOTOR1_DIR);
  rotev.motorWrite2(limitCurrPredictive(vel2, volt2) / vbus * MOTOR2_DIR);
}