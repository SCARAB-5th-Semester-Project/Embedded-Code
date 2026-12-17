#pragma once

#include <Arduino.h>

#include "DriveSetup.hpp"
#include "NmeaParser.hpp"
#include "SportSensor.h"

// Sends real readings to the Taranis over the RX8R-Pro's Smart Port. A value without a fresh
// measurement is not sent, so the radio shows that sensor as lost.
//
//   Sensor on the radio   ID              Value
//   RPM                   0500            wheel rpm, signed
//   AccX / AccY / AccZ    0700 0710 0720  g, 2 decimals
//   5100                  custom          tilt from level, whole degrees
//   5101                  custom          motor power, whole percent, signed
//   5102                  custom          drive state, see drive::DriveState
//   GPS GAlt GSpd Hdg     0800..0840      only with GPS enabled and a valid fix
class Telemetry {
public:
    bool begin(int pin, bool withGps);

    void update(const drive::DriveReadings& readings);
    void updateGps(const brain::devices::GpsFix& fix);
    void clearGps(); // no fix, or the GPS stopped answering

    bool started() const { return started_; }
    bool linked() const { return sensor_.linked(); } // the receiver accepted us
    // One line: what the wire does and what that means. `highPercent`: how often the wire is high.
    // Call once a second. Also tries other reply timings while the receiver ignores us.
    void report(Print& out, uint32_t highPercent);
    sport::Stats stats() const { return sensor_.stats(); }

private:
    static void taskEntry(void* parameter);

    sport::Sensor sensor_;
    bool started_ = false;
    sport::Stats last_{};
    int ignoredSeconds_ = 0;

    int rpm_ = -1;
    int accX_ = -1;
    int accY_ = -1;
    int accZ_ = -1;
    int tilt_ = -1;
    int duty_ = -1;
    int state_ = -1;

    int gpsLat_ = -1;
    int gpsLon_ = -1;
    int gpsAlt_ = -1;
    int gpsSpeed_ = -1;
    int gpsCourse_ = -1;
};
