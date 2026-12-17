#include "SoftI2C.h"

#include <esp_rom_sys.h>
#include <esp_timer.h>

namespace {
constexpr uint32_t HALF_BIT_US = 5;
constexpr int64_t CLOCK_STRETCH_US = 10000; // a slow device may hold the clock low this long

void wait() { esp_rom_delay_us(HALF_BIT_US); }
} // namespace

esp_err_t SoftI2C::begin() {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (started_) {
        return ESP_OK;
    }

    // Released before they become outputs, so neither line is pulled low by accident
    gpio_set_level(sda_, 1);
    gpio_set_level(scl_, 1);

    gpio_config_t config = {};
    config.pin_bit_mask = (1ULL << sda_) | (1ULL << scl_);
    config.mode = GPIO_MODE_INPUT_OUTPUT_OD; // open drain: 0 pulls the line low, 1 lets go of it
    config.pull_up_en = GPIO_PULLUP_ENABLE;  // weak, only helps the real resistors
    const esp_err_t err = gpio_config(&config);
    started_ = err == ESP_OK;
    return err;
}

bool SoftI2C::releaseClock() {
    gpio_set_level(scl_, 1);
    const int64_t since = esp_timer_get_time();
    while (gpio_get_level(scl_) == 0) {
        if (esp_timer_get_time() - since > CLOCK_STRETCH_US) {
            return false;
        }
    }
    return true;
}

// A device that was interrupted halfway through a read can keep SDA low. Clocking it out frees it.
void SoftI2C::freeBus() {
    gpio_set_level(sda_, 1);
    for (int i = 0; i < 9 && gpio_get_level(sda_) == 0; ++i) {
        gpio_set_level(scl_, 0);
        wait();
        if (!releaseClock()) {
            return;
        }
        wait();
    }
    stop();
}

// Also works as a repeated start, with the clock low
bool SoftI2C::start() {
    gpio_set_level(sda_, 1);
    wait();
    if (!releaseClock()) {
        return false;
    }
    wait();
    if (gpio_get_level(sda_) == 0) {
        return false;
    }
    gpio_set_level(sda_, 0);
    wait();
    gpio_set_level(scl_, 0);
    return true;
}

void SoftI2C::stop() {
    gpio_set_level(scl_, 0);
    gpio_set_level(sda_, 0);
    wait();
    releaseClock();
    wait();
    gpio_set_level(sda_, 1);
    wait();
}

bool SoftI2C::writeByte(uint8_t value, bool& acknowledged) {
    for (int bit = 7; bit >= 0; --bit) {
        gpio_set_level(sda_, (value >> bit) & 1);
        wait();
        if (!releaseClock()) {
            return false;
        }
        wait();
        gpio_set_level(scl_, 0);
    }
    gpio_set_level(sda_, 1); // the device answers with a low bit
    wait();
    if (!releaseClock()) {
        return false;
    }
    wait();
    acknowledged = gpio_get_level(sda_) == 0;
    gpio_set_level(scl_, 0);
    return true;
}

bool SoftI2C::readByte(uint8_t& value, bool acknowledge) {
    value = 0;
    gpio_set_level(sda_, 1);
    for (int bit = 7; bit >= 0; --bit) {
        wait();
        if (!releaseClock()) {
            return false;
        }
        wait();
        value = static_cast<uint8_t>((value << 1) | gpio_get_level(sda_));
        gpio_set_level(scl_, 0);
    }
    gpio_set_level(sda_, acknowledge ? 0 : 1);
    wait();
    if (!releaseClock()) {
        return false;
    }
    wait();
    gpio_set_level(scl_, 0);
    gpio_set_level(sda_, 1);
    return true;
}

esp_err_t SoftI2C::send(uint8_t value) {
    bool acknowledged = false;
    if (!writeByte(value, acknowledged)) {
        return ESP_ERR_TIMEOUT;
    }
    return acknowledged ? ESP_OK : ESP_ERR_NOT_FOUND;
}

void SoftI2C::end() {
    const std::lock_guard<std::mutex> lock(mutex_);
    started_ = false;
    gpio_reset_pin(sda_);
    gpio_reset_pin(scl_);
}

esp_err_t SoftI2C::probe(uint8_t address) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!started_) {
        return ESP_ERR_INVALID_STATE;
    }
    if (gpio_get_level(sda_) == 0) {
        freeBus();
    }
    esp_err_t err = start() ? ESP_OK : ESP_ERR_TIMEOUT;
    if (err == ESP_OK) err = send(static_cast<uint8_t>(address << 1));
    stop();
    return err;
}

esp_err_t SoftI2C::readRegisters(uint8_t address, uint8_t reg, std::span<uint8_t> out) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!started_) {
        return ESP_ERR_INVALID_STATE;
    }
    if (gpio_get_level(sda_) == 0) {
        freeBus();
    }

    esp_err_t err = start() ? ESP_OK : ESP_ERR_TIMEOUT;
    if (err == ESP_OK) err = send(static_cast<uint8_t>(address << 1));
    if (err == ESP_OK) err = send(reg);
    if (err == ESP_OK && !start()) err = ESP_ERR_TIMEOUT;
    if (err == ESP_OK) err = send(static_cast<uint8_t>((address << 1) | 1));
    for (size_t i = 0; err == ESP_OK && i < out.size(); ++i) {
        if (!readByte(out[i], i + 1 < out.size())) err = ESP_ERR_TIMEOUT;
    }
    stop();
    return err;
}

esp_err_t SoftI2C::writeRegisters(uint8_t address, uint8_t reg, std::span<const uint8_t> data) {
    const std::lock_guard<std::mutex> lock(mutex_);
    if (!started_) {
        return ESP_ERR_INVALID_STATE;
    }
    if (gpio_get_level(sda_) == 0) {
        freeBus();
    }

    esp_err_t err = start() ? ESP_OK : ESP_ERR_TIMEOUT;
    if (err == ESP_OK) err = send(static_cast<uint8_t>(address << 1));
    if (err == ESP_OK) err = send(reg);
    for (size_t i = 0; err == ESP_OK && i < data.size(); ++i) {
        err = send(data[i]);
    }
    stop();
    return err;
}
