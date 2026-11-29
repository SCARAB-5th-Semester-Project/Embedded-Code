#pragma once

#include <cstdint>
#include <expected>
#include <utility>

#include <esp_err.h>

#include "RegisterDevice.hpp"

namespace brain::devices {

// PCF8574(A) 8-bit I/O expander: 8 extra pins over I2C (here: DIP switches + status LEDs).
// PCF8574AN addresses: 0x38..0x3F. Max 100 kHz.
//
// The chip has no registers: one written byte = the 8 pin states, one read byte = the 8 pin levels.
// To read an input, its bit must have been written as 1 (the pin then floats high and a switch
// can pull it low). That's what inputMask is for.
//
// Reusing the register-style transport (RegisterDevice):
//   write:  writeRegisters(value, {})        sends exactly one byte = value
//   read:   readRegisters(outputs_, 1 byte)  re-sends the CURRENT pin states (no change), then reads
template <drive::physical::RegisterDevice Dev>
class Pcf8574 {
public:
    static constexpr uint8_t defaultAddress = 0x38;  // A variant, A2..A0 = 0

    // Starts with every pin high: inputs released, active-low LEDs off.
    static std::expected<Pcf8574<Dev>, esp_err_t> create(Dev dev, uint8_t inputMask);

    std::expected<uint8_t, esp_err_t> readPort();                // all 8 pin levels
    std::expected<bool, esp_err_t>    readPin(uint8_t pin);      // pin 0..7
    esp_err_t writePin(uint8_t pin, bool high);                  // ignored for input pins
    esp_err_t writePort(uint8_t value);                          // input bits are forced to 1

private:
    Pcf8574(Dev dev, uint8_t inputMask) : dev_(std::move(dev)), inputMask_(inputMask) {}

    Dev     dev_;
    uint8_t inputMask_;
    uint8_t outputs_ = 0xFF;   // what was last written
};
// DATASHEET: https://www.ti.com/lit/ds/symlink/pcf8574a.pdf

} // namespace brain::devices

#include "Pcf8574.tpp"
