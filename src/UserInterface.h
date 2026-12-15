#pragma once

#include <Arduino.h>
#include "OLEDDisplay.h"
#include "PCF8574.h"

class UserInterface {
public:
  bool begin();
  void update();
  void espNowSetup();
  bool sendEspNowMessage(const uint8_t* data, size_t length);
  void ModuleSetup();
  bool buttonPressed();
  void setRgbLed(bool red, bool green, bool blue);
  void moduleReboot();
  void restorePreviousScreen();  

private:
  OLEDDisplay oledDisplay_;
  PCF8574 expander_{
      PCF8574::DEFAULT_ADDRESS,
      OLEDDisplay::DEFAULT_I2C_ADDRESS};
};