#pragma once

#include <cstdint>
#include <expected>
#include <utility>

#include <driver/gpio.h>
#include <driver/i2c_master.h>
#include <esp_err.h>

#include "I2CDevice.hpp"

namespace drive::physical {
// Basically just a wrapper around the ESP-IDF I2C master bus API, but has RAII and error handling
// RAII owner of an I2C master bus. Cannot exist in a failed state:
// use I2CBus::create(), which returns the bus or an error.
class I2CBus {
public:
    static std::expected<I2CBus, esp_err_t> create(gpio_num_t sda, gpio_num_t scl, i2c_port_num_t port = I2C_NUM_0);

    I2CBus(const I2CBus&) = delete;
    I2CBus& operator=(const I2CBus&) = delete;
    I2CBus& operator=(I2CBus&&) = delete;

    I2CBus(I2CBus&& other) noexcept
        : bus_(std::exchange(other.bus_, nullptr)) {}

    ~I2CBus();

    std::expected<I2CDevice, esp_err_t>
    addDevice(uint8_t address, uint32_t sclSpeedHz);

private:
    explicit I2CBus(i2c_master_bus_handle_t bus) : bus_(bus) {}

    i2c_master_bus_handle_t bus_;
};

} // namespace drive::physical