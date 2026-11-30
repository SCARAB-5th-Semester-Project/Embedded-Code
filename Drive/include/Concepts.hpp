#pragma once

#include <concepts>
#include <cstdint>
#include <span>
#include <expected>

#include <esp_err.h>

#include "config.hpp"

namespace drive {

struct Vector3 {
    float x;
    float y;
    float z;
};

struct ImuSample {
    Vector3 accel_g;   // acceleration in g
    Vector3 gyro_dps;  // angular rate in degrees/second
};

// Anything that can read/write a register block: real I2C device,
// in-memory fake for host tests, UART bridge, ...
// Used as a concept to constrain template parameters
template <typename T>
concept RegisterDevice = requires(T d,
                                  uint8_t reg,
                                  std::span<const uint8_t> in,
                                  std::span<uint8_t> out) {
    { d.writeRegisters(reg, in) } -> std::same_as<esp_err_t>;
    { d.readRegisters(reg, out) } -> std::same_as<esp_err_t>;
};

template <typename T>
concept ThermometerDevice = requires(T d) {
                {d.read()} ->  std::same_as<std::expected<float, esp_err_t>>;
};

template <typename T>
concept AccelerometerDevice = requires(T d) {
                {d.read()} -> std::same_as<std::expected<ImuSample, esp_err_t>>;
};

template <typename T>
concept RPMMeterDevice = requires(T d,
                                config::timeouts::Clock::time_point now) {
                {d.readRpm(now)} -> std::same_as<std::expected<float, esp_err_t>>;
};




} // namespace drive::physical