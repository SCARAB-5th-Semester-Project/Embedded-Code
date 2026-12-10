#pragma once

#pragma message("REAL DriveSensors.hpp")

// Existence of this file is purely to make rest of the codebase less ugly

#include "Sensors.hpp"

#include "LM75A.hpp"
#include "MPU6050.hpp"
#include "AS5600.hpp"

#include "I2CDevice.hpp"

namespace drive::sensors {

template <std::size_t N = 32>
using DriveThermometer = Thermometer<physical::LM75A<physical::I2CDevice>, N>;

template <std::size_t N = 64>
using DriveAccelerometer = Accelerometer<physical::MPU6050<physical::I2CDevice>, N>;

template <std::size_t N = 32>
using DriveRpmMeter = RpmMeter<physical::AS5600<physical::I2CDevice>, N>;


} // namespace drive::sensors
