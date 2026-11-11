#pragma once

#include <concepts>
#include <cstdint>
#include <span>

#include <esp_err.h>

namespace drive::physical {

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

} // namespace drive::physical