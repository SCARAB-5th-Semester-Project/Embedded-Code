#pragma once

// Sends the Brain's sensor values to the radio over S.Port, so the Taranis shows them as sensors.
// Wraps ../SportTelemetry (the receiver polls us; a task on core 1 answers each poll).
//
//   static brain::Telemetry telemetry;
//   telemetry.begin(brain::pins::SportTx);       // starts the S.Port task on core 1
//   telemetry.setHeadingDeg(h);                   // call from the main task, whenever you have new values
//
// What shows up on the radio (Telemetry page -> "Discover new sensors"):
//   Tmp1 = compass heading, whole degrees       Tmp2 = front distance, whole centimetres
//   AccX/AccY/AccZ = compass field x/y/z, in 0.01 gauss steps (the radio calls the unit "g", ignore it)
//   Fuel = GPS satellites in view (also updated while there is no fix)     RPM = uptime in seconds
//   GPS  = position, altitude, speed, course (only updated while the GPS has a fix)

#include <cstdint>

#include <driver/gpio.h>
#include <esp_err.h>

#include "NmeaParser.hpp"
#include "SportSensor.h"

namespace brain {

class Telemetry {
public:
    Telemetry() = default;
    Telemetry(const Telemetry&) = delete;
    Telemetry& operator=(const Telemetry&) = delete;

    esp_err_t begin(gpio_num_t pin);
    bool up() const { return up_; }

    void setHeadingDeg(float deg);
    void setFrontDistanceCm(float cm);
    void setGps(const devices::GpsFix& fix);   // ignored while fix.valid is false
    void setSatellites(unsigned count);
    void setMagneticGauss(float x, float y, float z);
    void setUptimeS(uint32_t seconds);

    bool linked() const { return up_ && sensor_.linked(); }   // true once the receiver polls us
    sport::Stats stats() const { return sensor_.stats(); }
    sport::Diag diag() const { return sensor_.diag(); }   // polled IDs + our last reply bytes

private:
    static void task(void* sensor);

    sport::Sensor sensor_;
    bool up_ = false;
    int heading_ = -1, distance_ = -1, lat_ = -1, lon_ = -1, alt_ = -1, speed_ = -1, course_ = -1;
    int magX_ = -1, magY_ = -1, magZ_ = -1, sats_ = -1, uptime_ = -1;
};

} // namespace brain
