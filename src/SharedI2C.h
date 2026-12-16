#pragma once

#include <stdint.h>
#include <Wire.h>

namespace SharedI2C {

constexpr uint8_t SDA_A_PIN = 8;
constexpr uint8_t SCL_A_PIN = 9;

TwoWire& busA();
TwoWire& busB();

bool beginA();
bool beginB();
bool begin();

} // namespace SharedI2C
