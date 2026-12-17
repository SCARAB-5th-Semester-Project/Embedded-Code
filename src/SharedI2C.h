#pragma once

#include <stdint.h>
#include <Wire.h>

#include "I2CBus.hpp"

namespace SharedI2C {

// I2C_A: IMU, encoder (ESP-IDF driver, controller 1). Started on first use, nullptr if that failed.
drive::physical::I2CBus* busA();

// I2C_C: GPS, clock, OLED, expander (Arduino driver, controller 0). Only use it from loop() / setup().
TwoWire& busC();
bool beginC();
// Prints which of the known devices answer on bus C
void reportC(Print& out);

} // namespace SharedI2C
