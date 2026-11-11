#pragma once

#include <algorithm>
#include <cstdint>
#include <span>
#include <utility>

#include <driver/i2c_master.h>
#include <esp_err.h>

#include "RegisterDevice.hpp"

namespace drive::physical {

class I2CBus;

// Owns one device handle on an I2C bus. Created via I2CBus::addDevice().
// Must be destroyed before the bus it came from.
class I2CDevice {
public:
    I2CDevice(const I2CDevice&) = delete;
    I2CDevice& operator=(const I2CDevice&) = delete;

    I2CDevice(I2CDevice&& other) noexcept
        : dev_(std::exchange(other.dev_, nullptr)) {}

    I2CDevice& operator=(I2CDevice&& other) noexcept;

    ~I2CDevice(); // calls release(), but not sure if realease doesn't return ESP_OK, TODO

    esp_err_t writeRegisters(uint8_t reg, std::span<const uint8_t> data);
    esp_err_t readRegisters(uint8_t reg, std::span<uint8_t> out);

private:
    friend class I2CBus;

    explicit I2CDevice(i2c_master_dev_handle_t dev) : dev_(dev) {}

    esp_err_t release(); // can i2c_master_bus_rm_device() fail even, if so then what TODO

    static constexpr size_t maxWriteBytes = 16;
    static constexpr int timeoutMs = 100;

    i2c_master_dev_handle_t dev_;
};

static_assert(RegisterDevice<I2CDevice>);

} // namespace drive::physical