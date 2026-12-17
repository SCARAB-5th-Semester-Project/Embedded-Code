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
#include <optional>

namespace drive {

namespace singleton {

extern std::unique_ptr<sensors::DriveRpmMeter<>> Encoder;
extern std::unique_ptr<sensors::DriveAccelerometer<>> Accelerometer;


} // namespace drive::singleton
// continues namespace drive

// Looks for the IMU and encoder, each starts on its own. With both, the motor control starts too. Safe to call again until driveReady().
// Problems are printed to `out`.
void driveSetup(Print& out);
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

// The numbers are sent to the radio: 2 = fine, 10 and up = the motor is cut. Don't renumber.
enum class DriveState : uint8_t {
    NotReady = 0,
    CentreStick = 1,
    Armed = 2,
    TooSteep = 10,
    Stalled = 11,
    EncoderLost = 12,
    MotorDriver = 13,
    EmergencyStop = 14,
    WrongDirection = 15,
};
DriveState driveState() noexcept;
// Short text for the status line: "armed", "centre the stick", "fault: encoder lost", ...
const char* driveStatusText() noexcept;

// Live readings. Empty = no fresh measurement, never an old or made-up one.
struct DriveReadings {
    DriveState state = DriveState::NotReady;
    std::optional<float> rpm;       // + = forward
    std::optional<float> dutyPct;   // motor power, -100..100
    std::optional<float> tiltDeg;   // from level, ~1.3 s average
    std::optional<Vector3> accelG;  // calibrated
    std::optional<Vector3> gyroDps; // degrees per second, calibrated
};
DriveReadings driveReadings();

} // namespace drive