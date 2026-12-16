#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <expected>
#include <span>
#include <utility>

#include <esp_err.h>

#include "config.hpp"
#include "Concepts.hpp"

namespace drive::physical {

// Templated on the register transport so it can run against the real
// I2CDevice on target and an in-memory fake on the host.
// Window: number of sample steps the RPM is differenced over.
template <RegisterDevice Dev, std::size_t Window = 8>
class AS5600 {
public:
    //static_assert(config::timeouts::Clock::is_steady, "RPM clock needs to be steady");
    static_assert(Window >= 1, "Window must be at least 1");

    static constexpr uint8_t defaultAddress = 0x36; // fixed, not configurable

    // Checks that a magnet is detected (STATUS.MD).
    static std::expected<AS5600<Dev, Window>, esp_err_t> create(Dev&& dev);

    // Reads the raw angle, returns revolutions in [0, 1).
    std::expected<float, esp_err_t> readTurns();

    // Differences the unwrapped angle against the sample Window steps back
    // and returns RPM. Positive = angle increasing (flip with the DIR pin).
    // The first call only primes the state and returns 0.
    // Must be called often enough that the shaft turns < half a revolution
    // between consecutive calls, otherwise the result aliases.
    // Resolution is 1 LSB / (Window * dt): at 1 ms and Window = 1 that is
    // ~14.6 RPM, so increase Window for finer low-speed resolution.
    std::expected<float, esp_err_t> readRpm(config::timeouts::Clock::time_point now);

    // Forget all samples (e.g. after a long pause).
    void reset();

private:
    explicit AS5600(Dev dev) : dev_(std::move(dev)) {}
    using Clock = config::timeouts::Clock;

    std::expected<uint16_t, esp_err_t> readRawAngle();

    struct Sample { int64_t counts; Clock::time_point t; };

    Dev dev_;

    std::array<Sample, Window + 1> ring_{}; // Window steps need Window + 1 samples
    std::size_t head_    = 0;               // next write slot
    std::size_t count_   = 0;               // valid samples, saturates at Window + 1
    int64_t     pos_     = 0;               // unwrapped counts
    uint16_t    lastRaw_ = 0;
    float       rpm_     = 0.0f;

    static constexpr uint8_t regStatus   = 0x0B; // RO, 1 byte: MH[3] ML[4] MD[5]
    static constexpr uint8_t regRawAngle = 0x0C; // RO, 2 bytes, 12-bit, big-endian, unscaled/unfiltered

    static constexpr uint8_t statusMagnetDetected = 1u << 5;

    static constexpr uint16_t countsPerRev = 4096;
    static constexpr uint16_t angleMask    = 0x0FFF;
};
// DATASHEET: https://ams-osram.com/products/sensors/position-sensors/ams-as5600-position-sensor

// TODO Move tests
// static_assert(RPMMeterDevice<AS5600<I2CDevice>>, "AS5600 on I2C bus is not worthy of being called RPMMeterDevice");

} // namespace drive::physical


#include "AS5600.tpp"