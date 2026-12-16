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

// Stick -> motor, with a safety gate: see ARM_CENTRE_MS in tempConfig.hpp. Centring the stick also
// clears a motor fault. Call every loop() while the signal is good, from one task only.
void driveFromStick(float normalized) noexcept;
// Signal lost: eased stop, and the stick has to be centred again before driving.
void disarm() noexcept;
// Immediate cut (OTA). Also needs a centred stick afterwards.
void cutMotor() noexcept;
// Short text for the status line: "armed", "centre the stick", "fault: encoder lost", ...
const char* driveStatusText() noexcept;

} // namespace drive