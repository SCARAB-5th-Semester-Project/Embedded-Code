#pragma once

#include <cstdint>
#include <mutex>
#include <span>

#include <driver/gpio.h>
#include <esp_err.h>

// I2C done by switching two GPIOs in software ("bit-banging"), for when both hardware controllers
// are taken. ~80 kHz, and the calling task is busy during a transfer (~0.1 ms per byte), so only use
// it for slow devices. Other tasks may interrupt it at any time, that only stretches the clock.
// Safe to use from several tasks. Needs pull-up resistors, like any I2C bus.
class SoftI2C {
public:
    SoftI2C(gpio_num_t sda, gpio_num_t scl) : sda_(sda), scl_(scl) {}

    esp_err_t begin();
    void end(); // lets go of both pins

    esp_err_t probe(uint8_t address); // ESP_OK = a device answers

    // ESP_ERR_NOT_FOUND = no device answered, ESP_ERR_TIMEOUT = a line is stuck low
    esp_err_t readRegisters(uint8_t address, uint8_t reg, std::span<uint8_t> out);
    esp_err_t writeRegisters(uint8_t address, uint8_t reg, std::span<const uint8_t> data);

private:
    bool releaseClock(); // false if a device holds it low for too long
    bool start();
    void stop();
    bool writeByte(uint8_t value, bool& acknowledged);
    bool readByte(uint8_t& value, bool acknowledge);
    esp_err_t send(uint8_t value);
    void freeBus();

    gpio_num_t sda_;
    gpio_num_t scl_;
    bool started_ = false;
    std::mutex mutex_;
};
