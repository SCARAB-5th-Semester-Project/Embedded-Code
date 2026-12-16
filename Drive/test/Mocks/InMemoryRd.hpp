#pragma once

#include <array>


#include "esp_err.h"

#include "Concepts.hpp"

#include "MPU6050.hpp"



namespace drive::test {
    

class InMemoryRd {
public:
    InMemoryRd() {
        registers_.fill(0);
        registers_[0x75] = 0x68; // MPU6050 WHO_AM_I
        registers_[0x07] = 0xA1; // LM75A product ID
        registers_[0x0B] = 0x20; // AS5600 magnet detected
        

    };

    esp_err_t writeRegisters(uint8_t reg, std::span<const uint8_t> in) {
        if (reg + in.size() > sizeof(registers_)) {
            return ESP_ERR_INVALID_ARG;
        }
        std::copy(in.begin(), in.end(), registers_.begin() + reg);
        return ESP_OK;
    }

    esp_err_t readRegisters(uint8_t reg, std::span<uint8_t> out) {
        if (reg + out.size() > sizeof(registers_)) {
            return ESP_ERR_INVALID_ARG;
        }
        std::copy(registers_.begin() + reg, registers_.begin() + reg + out.size(), out.begin());
        return ESP_OK;
    }
private:
    std::array<uint8_t, 256> registers_{};
};




} // namespace drive::test

