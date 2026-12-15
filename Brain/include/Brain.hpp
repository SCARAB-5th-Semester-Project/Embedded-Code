#pragma once

// The Brain board in one object: every part by name, read with one call.
//
//   brain::Brain board;
//   board.begin();                       // brings up whatever has pins assigned, logs the rest
//   auto t = board.boardTempC();         // std::expected: check it, then *t is the value
//   if (t) printf("%.1f C\n", *t); else printf("failed: %s\n", esp_err_to_name(t.error()));
//
// Every read returns either the value or an esp_err_t. A part that isn't up (pins not assigned,
// not found on the bus) returns ESP_ERR_INVALID_STATE, so the rest of the code never crashes on it.
// Not thread-safe: call it from one task, or put a mutex around it (task design comes later).

#include <array>     // LM75A.tpp uses std::array
#include <cstdint>
#include <expected>
#include <optional>

#include <esp_err.h>

#include "BoardPins.hpp"
#include "I2CBus.hpp"
#include "I2CDevice.hpp"
#include "LM75A.hpp"
#include "SbusReceiver.h"

#include "Ds3231.hpp"
#include "HcSr04.hpp"
#include "Mmc34160.hpp"
#include "Pcf8574.hpp"
#include "Portable.hpp"
#include "SamM10Q.hpp"

namespace brain {

using devices::DateTime;
using devices::GpsFix;
using devices::Vector3;

class Brain {
public:
    // Which parts came up in begin().
    struct Status {
        bool busA = false, busB = false;
        bool boardTemp = false, compass = false, rtc = false, gps = false, expander = false;
        bool usFront = false, usBack = false;
        bool rc = false;
    };

    void begin();
    const Status& status() const { return status_; }
    void logStatus() const;

    // ---- Temperature ----
    std::expected<float, esp_err_t> boardTempC();        // LM75 on bus B (poll ~1-2 Hz, max every 300 ms)

    // ---- Compass (PMOD CMPS2) ----
    std::expected<Vector3, esp_err_t> magneticGauss();
    std::expected<float, esp_err_t>   headingDeg();      // 0..360, assumes level + uncalibrated (see Portable.hpp)

    // ---- Distance (HC-SR04) ----
    std::expected<float, esp_err_t> distanceFrontCm();   // blocks the caller ~30 ms
    std::expected<float, esp_err_t> distanceBackCm();

    // ---- GPS (SAM-M10Q) ----
    // Pulls new data from the GPS, then returns the latest fix. Check fix.valid before using it.
    std::expected<GpsFix, esp_err_t> gps();

    // ---- Clock (DS3231) ----
    std::expected<DateTime, esp_err_t> time();
    esp_err_t setTime(const DateTime& t);
    std::expected<bool, esp_err_t> clockLostPower();

    // ---- DIP switches + status LEDs (PCF8574) ----
    std::expected<bool, esp_err_t> dip(uint8_t n);       // n = 0..3, true = switch ON
    std::expected<uint8_t, esp_err_t> dipValue();        // all 4 as a number 0..15 (DIP 0 = bit 0)
    esp_err_t setLed(uint8_t n, bool on);                // n = 0..3

    // ---- RC receiver (SBUS) ----
    // nullptr if not up. Call rc()->update() every few ms, then rc()->decoder.axis(1) etc.
    sbus::Receiver* rc() { return rc_ ? &*rc_ : nullptr; }

private:
    using Dev = drive::physical::I2CDevice;

    void startBusA();
    void startBusB();
    void startUltrasonic();
    void startRc();

    Status status_;

    // Buses first: members are destroyed in reverse order, and devices must go before their bus.
    std::optional<drive::physical::I2CBus> busA_;
    std::optional<drive::physical::I2CBus> busB_;

    std::optional<drive::physical::LM75A<Dev>> boardTemp_;
    std::optional<devices::Mmc34160<Dev>>      compass_;
    std::optional<devices::Ds3231<Dev>>        rtc_;
    std::optional<devices::SamM10Q<Dev>>       gps_;
    std::optional<devices::Pcf8574<Dev>>       expander_;
    std::optional<devices::HcSr04>             usFront_;
    std::optional<devices::HcSr04>             usBack_;
    std::optional<sbus::Receiver>              rc_;
};

} // namespace brain
