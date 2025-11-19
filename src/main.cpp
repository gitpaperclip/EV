#include "main.h"

#include "control.h"
#include "localizer.h"
#include "motor.h"

RotEv rotev;

void setup() {
  rotev.begin();

  // printGyroCalibration(); // Uncomment to run gyro calibration printout
}

bool going = false;
unsigned long lastPrint = 0;
void loop() {
  if (rotev.goButtonPressed()) {
    while (rotev.goButtonPressed()) {  // Wait for go to be released
      rotev.ledWrite(0, 0.2, 0);       // Green
    }
    rotev.motorEnable(true);
    rotev.motorWrite1(0.0f);
    rotev.motorWrite2(0.0f);
    going = true;

    resetControl();
    resetLocalizer();
  } else if (rotev.stopButtonPressed()) {
    rotev.ledWrite(0.2, 0, 0);  // Red
    rotev.motorEnable(false);
    going = false;
  } else {
    rotev.ledWrite(0.1, 0.0, 0.1);
  }

  updateLocalizer();
  if (going) {
    updateControl();
  }

  // Logging
  if (millis() - lastPrint > 50) {
    Serial.print("posx:");
    Serial.print(posX);
    Serial.print(",posy:");
    Serial.print(posY);
    Serial.print(",head:");
    Serial.print(heading * RAD_TO_DEG);
    Serial.print(",angvel:");
    Serial.print(angvel * RAD_TO_DEG);
    Serial.print(",mot1:");
    Serial.print(rotev.motorCurr1());
    Serial.print(",mot2:");
    Serial.print(rotev.motorCurr2());
    Serial.print(",volt:");
    Serial.println(rotev.getVoltage());
    lastPrint = millis();
  }
}
