#pragma once

// Existence of this file is purely to make rest of the codebase less ugly

#include "Sensors.hpp"

#include "LM75A.hpp"
#include "MPU6050.hpp"
#include "AS5600.hpp"

#include "InMemoryRd.hpp"



namespace drive::test {

template <std::size_t N = 32>
using MockThermometer = Thermometer<physical::LM75A<InMemoryRd>, N>;

template <std::size_t N = 64>
using MockAccelerometer = Accelerometer<physical::MPU6050<InMemoryRd>, N>;

template <std::size_t N = 32>
using MockRpmMeter = RpmMeter<physical::AS5600<InMemoryRd>, N>;


} // namespace drive::test
