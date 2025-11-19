#include "localizer.h"

float prevAngle1 = 0.0f;
float prevAngle2 = 0.0f;
uint32_t prevTime = 0;

float posX = 0.0f;
float posY = 0.0f;
float heading = 0.0f;

float vel1 = 0.0f;
float vel2 = 0.0f;
float angvel = 0.0f;
float dt = 0.0f;

void printGyroCalibration() {
  while (true) {
    float tot = 0.0f;
    for (int i = 0; i < 2000; i++) {
      tot += rotev.readYawRate();
      delay(1);
    }
    Serial.println(tot / 2000.0f, 5);
    delay(2000);
  }
}

float wrapDelta(float delta) {
  if (delta > M_PI) {
    delta -= 2 * M_PI;
  } else if (delta < -M_PI) {
    delta += 2 * M_PI;
  }
  return delta;
}

void resetLocalizer() {
  prevTime = micros();
  posX = 0.0f;
  posY = 0.0f;
  heading = 0.0f;
  for (int i = 0; i < 10; i++) {
    prevAngle1 = rotev.enc1Angle();
    prevAngle2 = rotev.enc2Angle();
    delay(1);
  }

  vel1 = 0.0f;
  vel2 = 0.0f;
  angvel = 0.0f;
}

void updateLocalizer() {
  dt = (float)(micros() - prevTime) / 1000000.0f;  // Convert to seconds
  prevTime = micros();

  // Calculate wheel position deltas
  float angle1 = rotev.enc1Angle();
  float angle2 = rotev.enc2Angle();
  float delta1 = wrapDelta(angle1 - prevAngle1) * ENC1_DIR;
  float delta2 = wrapDelta(angle2 - prevAngle2) * ENC2_DIR;
  prevAngle1 = angle1;
  prevAngle2 = angle2;

  // Update velocities (for predictive current limiting)
  float vel1_raw = delta1 / dt;
  float vel2_raw = delta2 / dt;
  vel1 = (vel1 * 0.5f) + (vel1_raw * 0.5f);  // Low-pass filter
  vel2 = (vel2 * 0.5f) + (vel2_raw * 0.5f);

  // Update heading
  float newYawRate = rotev.readYawRate() - GYRO_OFFSET;
  heading += newYawRate * dt;  // Heading in radians
  if (heading < -M_PI) {
    heading += 2 * M_PI;
  } else if (heading > M_PI) {
    heading -= 2 * M_PI;
  }
  angvel = newYawRate;

  // Integrate for position
  float averageHeading =
      heading + newYawRate * dt / 2.0f;  // Average heading for position calc
  float delPos =
      (delta1 + delta2) / 2.0f * CM_PER_RAD;  // Average distance traveled
  posX += delPos * cosf(averageHeading);
  posY += delPos * sinf(averageHeading);
}