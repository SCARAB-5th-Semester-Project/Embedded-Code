#pragma once

#include <cstdint>
#include <expected>
#include <utility>

#include <esp_err.h>

#include "Portable.hpp"
#include "RegisterDevice.hpp"

namespace brain::devices {

struct DateTime {
    uint16_t year = 2000;   // 2000..2099
    uint8_t  month = 1;     // 1..12
    uint8_t  day = 1;       // 1..31
    uint8_t  hour = 0;      // 0..23
    uint8_t  minute = 0;
    uint8_t  second = 0;
};

// DS3231 real-time clock, I2C address 0x68 (fixed). Keeps time on its coin cell while the board is off.
// Used for log timestamps and the start-up time sync.
template <drive::physical::RegisterDevice Dev>
class Ds3231 {
public:
    static constexpr uint8_t defaultAddress = 0x68;

    static std::expected<Ds3231<Dev>, esp_err_t> create(Dev dev);

    std::expected<DateTime, esp_err_t> read();
    esp_err_t set(const DateTime& t);   // also clears the "lost power" flag

    // True if the oscillator stopped at some point (e.g. coin cell flat): the time can't be trusted
    // until set() is called. GPS time is the obvious source for set().
    std::expected<bool, esp_err_t> lostPower();

    // The chip's own temperature sensor (used to correct its crystal), 0.25 C steps.
    std::expected<float, esp_err_t> temperatureC();

private:
    explicit Ds3231(Dev dev) : dev_(std::move(dev)) {}

    Dev dev_;

    static constexpr uint8_t regSeconds = 0x00;  // 7 bytes: s, min, h, weekday, day, month, year (BCD)
    static constexpr uint8_t regStatus  = 0x0F;  // bit7 = OSF (oscillator stopped)
    static constexpr uint8_t regTempMsb = 0x11;  // signed whole degrees, then 0x12 bits 7:6 = quarters
    static constexpr uint8_t statusOsf  = 0x80;
    static constexpr uint8_t hour12Mode = 0x40;  // bit6 of the hours register
};
// DATASHEET: https://www.analog.com/media/en/technical-documentation/data-sheets/DS3231.pdf

} // namespace brain::devices

#include "Ds3231.tpp"
