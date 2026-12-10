#pragma once
#pragma message("MOCK DriveSensors.hpp")

// Existence of this file is purely to make rest of the codebase less ugly

#include "Sensors.hpp"

#include "LM75A.hpp"
#include "MPU6050.hpp"
#include "AS5600.hpp"

#include "InMemoryRd.hpp"


namespace drive::sensors {

template <std::size_t N = 8>
using DriveThermometer = Thermometer<physical::LM75A<test::InMemoryRd>, N>;

template <std::size_t N = 8>
using DriveAccelerometer = Accelerometer<physical::MPU6050<test::InMemoryRd>, N>;

template <std::size_t N = 8>
using DriveRpmMeter = RpmMeter<physical::AS5600<test::InMemoryRd>, N>;


} // namespace drive::sensors
