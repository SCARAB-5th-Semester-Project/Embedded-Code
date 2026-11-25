#include <Arduino.h>
#include <Wire.h>
#include "UserInterface.h"
#include "OLEDDisplay.h"
#include "PCF8574.h"

UserInterface ui;

void setup() {
  Serial.begin(115200);
  delay(500);
  ui.begin();
  Serial.println("Ready");
}

void loop() {
  ui.update();
  delay(50);
}
