#pragma once

#include <cstddef>
#include <cstdint>
#include <expected>
#include <span>
#include <utility>

#include <esp_err.h>

#include "Concepts.hpp"

namespace drive::physical {

// Templated on the register transport so it can run against the real
// I2CDevice on target and an in-memory fake on the host.
template <RegisterDevice Dev>
class LM75A {
public:

    static constexpr uint8_t defaultAddress = 0x48; // 1001 A2 A1 A0, up to 0x4F

    // Checks the product ID register.
    static std::expected<LM75A<Dev>, esp_err_t> create(Dev dev);

    LM75A(const LM75A&) = delete;
    LM75A& operator=(const LM75A&) = delete;
    LM75A(LM75A&&) = default;
    LM75A& operator=(LM75A&&) = default;

    // Reads the temperature register, returns degrees Celsius.
    // Don't poll faster than ~300 ms, otherwise the conversion keeps
    // getting restarted and the register never updates.
    std::expected<float, esp_err_t> read();

private:
    explicit LM75A(Dev dev) : dev_(std::move(dev)) {}

    Dev dev_;

    static constexpr uint8_t regTemperature = 0x00; // RO, 2 bytes, 9-bit two's complement in D15:D7
    static constexpr uint8_t regProductId   = 0x07; // RO, 1 byte

    static constexpr uint8_t productIdNibble = 0xA0; // high nibble, die revision (low nibble) is 1 per datasheet
    static constexpr float   degPerLsb       = 0.5f; // D7 is the LSB
    static constexpr int     tempShift       = 7;    // D6:D0 undefined
};
// DATASHEET: https://www.ti.com/lit/ds/snos808p/snos808p.pdf

// TODO Move tests
// static_assert(ThermometerDevice<LM75A<I2CDevice>>, "LM75A on I2C bus is not worthy of being called RPMMeterDevice");

} // namespace drive::physical

#include "LM75A.tpp"