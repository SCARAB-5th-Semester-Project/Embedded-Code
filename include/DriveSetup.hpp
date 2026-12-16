#pragma once

#include <Arduino.h>

#include "esp_log.h"

#include "I2CBus.hpp"
#include "I2CDevice.hpp"
#include "MPU6050.hpp"
#include "AS5600.hpp"
#include "MD20A.hpp"

#include "Sensors.hpp"
#include "DriveSensors.hpp"

#include "MotorController.hpp"

#include "tempConfig.hpp"

#include <memory>

namespace drive {

namespace singleton {

extern std::unique_ptr<sensors::DriveRpmMeter<>> Encoder;
extern std::unique_ptr<sensors::DriveAccelerometer<>> Accelerometer;


} // namespace drive::singleton
// continues namespace drive

void driveSetup();
bool driveReady() noexcept;
void setMotorSpeed(float normalized) noexcept;
void stopMotor() noexcept;

} // namespace drive