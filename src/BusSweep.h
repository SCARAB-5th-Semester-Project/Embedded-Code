#pragma once

#include <Arduino.h>

// Debug help: looks at every address on all three I2C buses of the board and prints what answers where.
namespace BusSweep {

// At boot, before the buses are in use. Also checks the pull-up resistors, stuck lines, and whether
// SDA and SCL are swapped. Takes about half a second.
void atBoot(Print& out);

// Again while everything is running (one line per bus). Call from loop().
// Bus A is only included while the drive is not using it.
void repeat(Print& out);

} // namespace BusSweep
