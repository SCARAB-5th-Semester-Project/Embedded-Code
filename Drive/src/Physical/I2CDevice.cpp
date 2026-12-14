#include "I2CDevice.hpp"

namespace drive::physical {


I2CDevice& I2CDevice::operator=(I2CDevice&& other) noexcept {
    if (this != &other) {
        release();
        dev_ = std::exchange(other.dev_, nullptr);
    }
    return *this;
}

esp_err_t I2CDevice::writeRegisters(uint8_t reg, std::span<const uint8_t> data) {
    if (data.size() > maxWriteBytes) {
        return ESP_ERR_INVALID_SIZE;
    }
    uint8_t buf[maxWriteBytes + 1];
    buf[0] = reg;
    std::copy(data.begin(), data.end(), buf + 1);
    return i2c_master_transmit(dev_, buf, data.size() + 1, timeoutMs);
}

esp_err_t I2CDevice::readRegisters(uint8_t reg, std::span<uint8_t> out) {
    return i2c_master_transmit_receive(dev_, &reg, 1,
                                        out.data(), out.size(), timeoutMs);
}

I2CDevice::~I2CDevice() { 
    release(); 
}


esp_err_t I2CDevice::release() {
    esp_err_t err = ESP_OK;
    if (dev_) {
        err = i2c_master_bus_rm_device(dev_);
        dev_ = nullptr;
    }
    return err;
}
} // namespace drive::physical