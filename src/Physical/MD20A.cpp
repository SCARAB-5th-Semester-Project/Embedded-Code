#include "MD20A.hpp"

#include <algorithm>
#include <utility>

namespace drive::physical {

std::expected<MD20A, esp_err_t> 
MD20A::create(
    gpio_num_t pwmPin, gpio_num_t dirPin, bool invertDirection,
    ledc_channel_t channel, ledc_timer_t timer, uint32_t frequencyHz) {

    gpio_config_t dirCfg = {};
    dirCfg.pin_bit_mask = 1ULL << dirPin;
    dirCfg.mode = GPIO_MODE_OUTPUT;
    if (esp_err_t err = gpio_config(&dirCfg); err != ESP_OK) {
        return std::unexpected(err);
    }

    ledc_timer_config_t timerCfg = {};
    timerCfg.speed_mode = LEDC_LOW_SPEED_MODE; // ESP32-S3 has low-speed mode only // TODO move to config
    timerCfg.duty_resolution = resolution;
    timerCfg.timer_num = timer;
    timerCfg.freq_hz = frequencyHz;
    timerCfg.clk_cfg = LEDC_AUTO_CLK;
    if (esp_err_t err = ledc_timer_config(&timerCfg); err != ESP_OK) {
        return std::unexpected(err);
    }

    ledc_channel_config_t chCfg = {};
    chCfg.gpio_num = pwmPin;
    chCfg.speed_mode = LEDC_LOW_SPEED_MODE; // TODO, move to config
    chCfg.channel = channel;
    chCfg.timer_sel = timer;
    chCfg.duty = 0; // speed 0 from the start
    chCfg.hpoint = 0;
    if (esp_err_t err = ledc_channel_config(&chCfg); err != ESP_OK) {
        return std::unexpected(err);
    }

    MD20A motor(dirPin, invertDirection, channel);
    if (auto r = motor.setSpeed(0.0f); r != ESP_OK) {
        motor.owner_ = false; // nothing to clean up
        return std::unexpected(r);
    }
    return motor;
}

esp_err_t MD20A::setSpeed(float speed) {
    speed = std::clamp(speed, -1.0f, 1.0f);

    const bool forward = (speed >= 0.0f) != invert_;
    if (esp_err_t err = gpio_set_level(dirPin_, forward ? 1 : 0); err != ESP_OK) {
        return err;
    }

    const uint32_t duty = static_cast<uint32_t>(std::abs(speed) * maxDuty + 0.5f);
    if (esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, channel_, duty); err != ESP_OK) {
        return err;
    }
    if (esp_err_t err = ledc_update_duty(LEDC_LOW_SPEED_MODE, channel_); err != ESP_OK) {
        return err;
    }

    speed_ = speed;
    return ESP_OK;
}

MD20A::MD20A(MD20A&& other) noexcept
    : dirPin_(other.dirPin_),
      invert_(other.invert_),
      channel_(other.channel_),
      speed_(other.speed_),
      owner_(std::exchange(other.owner_, false)) {}

MD20A::~MD20A() {
    if (owner_) {
        // Stop PWM and hold the pin low (idle level 0) so the driver input
        // never floats; the motor is left braked.
        ledc_stop(LEDC_LOW_SPEED_MODE, channel_, 0);
    }
}

} // namespace drive::physical