#include "control.h"

unsigned long startTime = 0;

float targetPosY() {
  if (posX < (CURVE_DIA / 2.0f + 25.0f)) {  // Goes to 0 25cm after can
    return CURVE_DIA;
  }
  return 0.0f;
}

float velI = 0.0f;  // Integrated voltage for closed-loop vel controller

void resetControl() { startTime = millis(); }

/*
Three phases:
1. Regular does curve, stops ENDSCRIPT_LENGTH before end
2. Endscript: keeps heading/lateral control, adjusts v for closed-loop vel
control, stops 2cm before end
3. End: Targets 0 heading, drives x error to 0 aggressively
*/

void updateControl() {
  // Calculate lateral control output (goes into heading error)
  float yCoeff = kP_y;
  if ((TRACK_LENGTH - posX) <
      50.0f) {  // Within 50cm of end, more aggressive lateral control
    yCoeff = kP_y_end;
  }
  float yErr = yCoeff * (posY - targetPosY());

  // Limit heading error from lateral control to +/- 45 degrees
  if (yErr > 45 * DEG_TO_RAD) {
    yErr = 45 * DEG_TO_RAD;
  } else if (yErr < -45 * DEG_TO_RAD) {
    yErr = -45 * DEG_TO_RAD;
  }

  // Calculate control outputs
  float w = kP_h * (heading + yErr) - kD_h * angvel;
  // Trying to stop at endscript distance + 5cm
  float v = kP_x * (TRACK_LENGTH - posX - ENDSCRIPT_LENGTH + 5.0f);
  if (v > targVelVolt) {  // open-loop speed limit
    v = targVelVolt;
  }

  // Accel profile (gives heading controller some authority at start)
  if (millis() - startTime < 500) {
    v *= (float)(millis() - startTime) / 500.0f;
  }

  // Endscript vel control
  float currT = (float)(millis() - startTime) / 1000.0f;
  float targVel = (TRACK_LENGTH - posX) /
                  (TARGET_TIME - currT);  // Calculate needed velocity
  if (posX > (TRACK_LENGTH - ENDSCRIPT_LENGTH) &&
      posX < (TRACK_LENGTH - 2.0f)) {
    velI +=
        kP_v * (targVel - (vel1 + vel2) / 2.0f) * dt;  // Integrate vel error
    v = velI;  // Closed-loop vel control
  } else {
    velI = voltPerCmPerSec * targVel;  // Initialize vel integral
  }

  // End phase: aggressive x control to 0, 0 heading (ignore lateral error)
  if (posX >= (TRACK_LENGTH - 2.0f)) {
    v = kP_x_end * (TRACK_LENGTH - posX);
    w = kP_h * heading - kD_h * angvel;
  }

  // Motor write
  motorWrite(v, w);
}